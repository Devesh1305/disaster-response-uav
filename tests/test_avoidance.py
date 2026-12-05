from uav.avoidance import BACK_OFF, SAFE, AvoidanceConfig, ObstacleAvoider


def feed(av, areas):
    d = None
    for a in areas:
        d = av.update(a)
    return d


def test_nothing_seen_is_safe():
    assert feed(ObstacleAvoider(), [None] * 20).action == SAFE


def test_static_small_object_is_safe():
    assert feed(ObstacleAvoider(), [0.10] * 20).action == SAFE


def test_large_object_backs_off():
    d = feed(ObstacleAvoider(), [0.10] * 5 + [0.60])
    assert d.action == BACK_OFF and "fills" in d.reason


def test_fast_growth_backs_off_before_it_is_large():
    cfg = AvoidanceConfig(window=8, growth_ratio=1.6)
    areas = [0.05 * (1.08 ** i) for i in range(12)]  # ~8% growth per frame
    d = feed(ObstacleAvoider(cfg), areas)
    assert d.action == BACK_OFF and "grew" in d.reason
    assert d.area_frac < cfg.max_area_frac


def test_hysteresis_releases_after_clear_frames():
    cfg = AvoidanceConfig(clear_frames=5)
    av = ObstacleAvoider(cfg)
    feed(av, [0.7])
    assert feed(av, [0.1] * 4).action == BACK_OFF
    assert feed(av, [0.1]).action == SAFE
