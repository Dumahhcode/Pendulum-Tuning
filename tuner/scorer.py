# scorer.py — turns one trial's episode data into a single number.
#
# This determines what the optimizer converges to (spec section 5): get it
# wrong and it will faithfully optimize the wrong thing. Design points:
#
#   - upright time is CAPPED: without a cap the optimizer only ever cares
#     about survival, and a 10-minute balance blocks the whole campaign.
#   - "never caught" and "caught then fell" are scored on different scales:
#     they are different failures with different causes (swing-up/handoff
#     vs balance gains). Never-caught trials sit far below every caught
#     trial, with a small progress gradient so swing-up tuning has signal.
#   - cart excursion is penalized, else the optimizer finds gains that
#     balance beautifully while riding the soft limit.
#
# All weights live in config; the reasoning for each is here.

def score_trial(outcome, caught, balance_ep, min_abs_theta, usable_half, cfg):
    """Returns (score, breakdown_dict).

    outcome        trial outcome string (see trial.py)
    caught         did swing-up hand off to balance
    balance_ep     the balance episode summary dict (None if never caught)
    min_abs_theta  closest |theta| to upright seen during swing-up, deg
                   (from 10 Hz telemetry — progress signal only)
    usable_half    half the soft-limit window, steps (normalizes cart dev)
    """
    w = cfg["scoring"]

    if not caught or balance_ep is None:
        # Never reached balance. Base penalty plus a 0..100 progress bonus
        # for how close the swing got to upright — gives swing-up tuning a
        # gradient without ever competing with a real catch.
        progress = max(0.0, (180.0 - min_abs_theta) / 180.0) * 100.0
        score = w["never_caught_base"] + progress
        return score, {"progress": round(progress, 1)}

    cap_ms = w["upright_cap_ms"]
    upright = min(balance_ep.get("upright_ms", 0), cap_ms)
    n = max(1, balance_ep.get("n", 1))
    mean_abs_theta = balance_ep.get("sum_abs_theta", 0.0) / n
    peak_dev = balance_ep.get("peak_cart_dev", 0)

    time_term = w["w_time"] * (upright / cap_ms)
    angle_term = w["w_angle"] * (mean_abs_theta / 45.0)
    cart_term = w["w_cart"] * (peak_dev / max(1, usable_half))
    abort_term = w["abort_penalty"].get(outcome, 0.0)

    score = time_term - angle_term - cart_term - abort_term
    return score, {
        "time_term": round(time_term, 1),
        "angle_term": round(-angle_term, 1),
        "cart_term": round(-cart_term, 1),
        "abort_term": round(-abort_term, 1),
        "mean_abs_theta": round(mean_abs_theta, 2),
    }
