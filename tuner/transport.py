# transport.py — owns the serial port.
#
# Responsibilities (and nothing else):
#   - find the ESP32's COM port
#   - keep a background reader thread running that frames incoming bytes
#     into lines and timestamps each one
#   - survive USB dropouts: detect the failure, keep retrying with backoff,
#     and report connect/disconnect as records in the same stream so the
#     logger has a complete history
#   - enforce read-only mode: in Phase 0 the program must send NOTHING,
#     so the transport itself refuses to write when read_only=True.
#
# What it deliberately does NOT do: parse lines (protocol.py), decide what
# reconnection means for a trial (later phases), or send heartbeats (later).
#
# The reader thread communicates with the main thread through a queue of
# small dicts:
#   {"type": "line",   "t": <unix time>, "mono": <monotonic s>, "line": "..."}
#   {"type": "status", "t": ..., "mono": ..., "status": "connected" /
#                      "disconnected" / "reconnect_failed", "detail": "..."}
#
# Timestamps: "t" (wall clock) is for humans reading the log; "mono"
# (monotonic) is for measuring gaps/durations — it never jumps if Windows
# adjusts the clock.

import queue
import threading
import time

import serial
import serial.tools.list_ports

ESPRESSIF_VID = 0x303A   # USB vendor ID of the ESP32-S3's native USB


class ReadOnlyViolation(Exception):
    """Raised if anything tries to transmit while the transport is read-only."""


def find_port(configured_port):
    """Return the COM port to use, or raise with a helpful message.

    If config specifies a port, trust it. Otherwise auto-detect: exactly one
    Espressif USB device must be present.
    """
    if configured_port:
        return configured_port

    ports = list(serial.tools.list_ports.comports())
    espressif = [p for p in ports if p.vid == ESPRESSIF_VID]

    if len(espressif) == 1:
        return espressif[0].device

    # Auto-detect failed — explain what we can see so the user can set
    # "port" in tuner/config.py explicitly.
    lines = ["Could not auto-detect the ESP32's COM port."]
    if ports:
        lines.append("Ports found:")
        for p in ports:
            vid = f"{p.vid:04X}" if p.vid is not None else "----"
            lines.append(f"  {p.device}  (VID {vid})  {p.description}")
    else:
        lines.append("No serial ports found at all. Is the USB cable plugged in?")
    lines.append('Set "port" in tuner/config.py, e.g. "port": "COM3",')
    raise RuntimeError("\n".join(lines))


class SerialTransport:
    def __init__(self, port, config, read_only=True):
        self.port_name = port
        self.cfg = config
        self.read_only = read_only
        self.records = queue.Queue()
        self._ser = None
        self._stop = threading.Event()
        self._thread = None
        self._drop_next_line = False
        self._write_lock = threading.Lock()

    # ---------------- lifecycle ----------------

    def start(self):
        """Open the port and start the reader thread. Raises if the first
        open fails (a port that never worked is a setup problem, not a
        dropout to retry silently)."""
        self._open_port()
        self._thread = threading.Thread(target=self._reader_loop,
                                        name="serial-reader", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        self._close_port()

    def reset_pulse(self):
        """Reboot the ESP32 by pulsing the reset line through the CH343
        bridge — electrically identical to pressing the board's RST button.

        Allowed even in read-only mode: it transmits no serial data. Used to
        recover a board that is connected but silent (stuck in bootloader
        mode — a state a port-open's control-line transitions can cause).
        DTR is held low throughout so the boot-mode pin stays high and the
        chip reboots into the normal application, not the bootloader.
        """
        s = self._ser
        if s is None:
            return False
        try:
            s.dtr = False
            s.rts = True          # EN pulled low -> chip held in reset
            time.sleep(0.1)
            s.rts = False         # EN released -> normal boot
            self._emit_status("reset_pulse",
                              "board rebooted via control lines")
            return True
        except (serial.SerialException, OSError) as e:
            self._emit_status("reset_pulse_failed", str(e))
            return False

    def send_line(self, text):
        """Transmit one command line (newline appended).

        Refused entirely in read-only mode — the Phase 0 'sends nothing'
        guarantee, enforced in code.

        ALL writes go through one lock, shared with the heartbeat thread.
        Bench lesson (2026-07-26): two threads writing to the same pyserial
        port concurrently collide and raise write timeouts on Windows.

        Returns True if the bytes were handed to the driver, False if the
        port is currently down (a dropped heartbeat during a reconnect is
        expected; the caller decides whether a failed command send matters).
        """
        if self.read_only:
            raise ReadOnlyViolation(
                f"Attempted to send {text!r} on a read-only transport")
        with self._write_lock:
            s = self._ser
            if s is None:
                return False
            try:
                s.write((text + "\n").encode("ascii"))
                return True
            except (serial.SerialException, OSError):
                # The reader thread will notice the dropout and reconnect;
                # don't double-report from here.
                return False

    # ---------------- internals ----------------

    def _open_port(self):
        s = serial.Serial()
        s.port = self.port_name
        s.baudrate = self.cfg["baud"]
        s.timeout = 0.2          # reader thread wakes 5x/s to check for stop
        # Control-line behavior is configurable because asserting DTR/RTS can
        # reset some ESP32 boards. Default matches the browser UI (which
        # asserts them and does not reset this board). Must be set BEFORE
        # open() so the lines are correct at the moment the port opens.
        assert_lines = self.cfg["assert_dtr_rts"]
        s.dtr = assert_lines
        s.rts = assert_lines
        s.open()
        s.reset_input_buffer()   # discard any half-line from before we opened
        # The flush can land mid-line (the ESP32 transmits continuously), so
        # the first line we frame after connecting may be a fragment. Drop it
        # unconditionally — losing one 100 ms telemetry frame is harmless,
        # and a fragment logged as text/parse_error is misleading.
        self._drop_next_line = True
        self._ser = s
        self._emit_status("connected", self.port_name)

    def _close_port(self):
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _emit_status(self, status, detail=""):
        self.records.put({"type": "status", "t": time.time(),
                          "mono": time.monotonic(),
                          "status": status, "detail": detail})

    def _emit_line(self, line):
        self.records.put({"type": "line", "t": time.time(),
                          "mono": time.monotonic(), "line": line})

    def _reader_loop(self):
        buf = b""
        while not self._stop.is_set():
            try:
                # Read whatever is available (at least 1 byte, or time out).
                chunk = self._ser.read(self._ser.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                # USB dropout. Report it, then keep trying to reconnect
                # until told to stop.
                self._emit_status("disconnected", str(e))
                self._close_port()
                buf = b""
                self._reconnect_loop()
                continue

            if not chunk:
                continue
            buf += chunk

            # Frame into lines ourselves. (Serial.readline() can return a
            # partial line on timeout, which would corrupt framing.)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").strip("\r")
                if not line:
                    continue
                if self._drop_next_line:
                    self._drop_next_line = False
                    continue
                self._emit_line(line)

            # If garbage with no newlines is flooding in (e.g. wrong baud),
            # don't grow the buffer forever — flush it as a line so the
            # problem is visible in the log.
            if len(buf) > 4096:
                self._emit_line(buf.decode("utf-8", errors="replace"))
                buf = b""

    def _reconnect_loop(self):
        delay = self.cfg["reconnect_initial_s"]
        while not self._stop.is_set():
            if self._stop.wait(timeout=delay):
                return
            try:
                self._open_port()   # emits "connected" on success
                return
            except (serial.SerialException, OSError) as e:
                self._emit_status("reconnect_failed", str(e))
                delay = min(delay * 2, self.cfg["reconnect_max_s"])
