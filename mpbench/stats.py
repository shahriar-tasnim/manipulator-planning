"""Small statistics helpers for reporting benchmark results."""
import math


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """Wilson score interval for a success rate of k out of n (95% by default).

    Unlike the textbook p ± z·sqrt(p(1-p)/n), it stays inside [0, 1] and does
    not collapse to zero width at 0/n or n/n, which matters for small n.
    """
    if n <= 0:
        return 0.0, 1.0
    p = k / n
    d = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / d
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    # exact at the ends (the float arithmetic can leave 1e-17 off)
    return (0.0 if k == 0 else max(0.0, centre - half)), (1.0 if k == n else min(1.0, centre + half))


def fmt_ci(k: int, n: int) -> str:
    """'67–89%' style 95% interval for k out of n."""
    lo, hi = wilson(k, n)
    return f"{100 * lo:.0f}–{100 * hi:.0f}%"
