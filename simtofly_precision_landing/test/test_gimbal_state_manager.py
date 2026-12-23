from simtofly_precision_landing.gimbal_state_manager import GimbalStateManager

def test_gimbal_interpolation():
    names = ["yaw", "roll", "pitch"]
    m = GimbalStateManager(names, max_bracket_sec=.08)
    m.add_sample(1_000_000_000, names, [0, 0, 0])
    m.add_sample(1_040_000_000, names, [1, .5, -.5])
    r = m.interpolate(1_020_000_000)
    assert r.valid and abs(r.positions["yaw"] - .5) < 1e-8

def test_no_gimbal_extrapolation():
    names = ["yaw", "roll", "pitch"]
    m = GimbalStateManager(names)
    m.add_sample(1_000_000_000, names, [0, 0, 0])
    m.add_sample(1_040_000_000, names, [.1, .1, .1])
    assert not m.interpolate(900_000_000).valid
