# safety.py — the heartbeat thread.
#
# Once the rig is armed (`c arm`), the firmware stops itself if it doesn't
# hear `c hb` at least every second (Phase 1c, hardware-verified). This
# thread's ONLY job is to keep that heartbeat ticking on a fixed timer,
# independent of whatever the trial logic is doing — the whole point is
# that it keeps ticking when the trial logic is wedged, and that it dies
# WITH the process so a crashed program stops the rig.
#
# It must never block: transport.send_line() is non-blocking (returns False
# when the port is down) and all writes share the transport's single lock
# (concurrent writes from two threads collide on Windows — bench-proven).

import threading


class Heartbeat:
    def __init__(self, transport, period_s=0.2):
        self.transport = transport
        self.period_s = period_s
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._loop, name="heartbeat",
                                        daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)

    def _loop(self):
        while not self._stop.wait(timeout=self.period_s):
            # A False return (port down mid-reconnect) is fine: if the rig
            # is unreachable it is also not hearing anything else, and the
            # firmware watchdog will have idled it — which is the safe state.
            self.transport.send_line("c hb")
