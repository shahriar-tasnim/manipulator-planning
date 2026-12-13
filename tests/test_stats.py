from mpbench.stats import fmt_ci, wilson


def test_wilson_known_values():
    # reference values from the closed-form Wilson interval, z = 1.96
    lo, hi = wilson(7, 50)
    assert abs(lo - 0.0695) < 1e-3 and abs(hi - 0.2619) < 1e-3
    lo, hi = wilson(5, 10)
    assert abs(lo - 0.2366) < 1e-3 and abs(hi - 0.7634) < 1e-3


def test_wilson_edges():
    assert wilson(0, 10)[0] == 0.0 and 0.25 < wilson(0, 10)[1] < 0.35
    assert wilson(10, 10)[1] == 1.0 and 0.65 < wilson(10, 10)[0] < 0.75
    assert wilson(0, 0) == (0.0, 1.0)


def test_fmt_ci():
    assert fmt_ci(7, 50) == "7–26%"
    assert fmt_ci(50, 50) == "93–100%"
