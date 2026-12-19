from vr_safe_supervisor.config import load_config
from vr_safe_supervisor.node import _refresh_due


def test_configured_refresh_interval_is_100ms():
    cfg = load_config("config/vr_safe.yaml")
    period = 1.0 / float(cfg["safety"]["publish_rate_hz"])
    assert period == 0.1
    assert not _refresh_due(0.099, 0.0, period)
    assert _refresh_due(0.100, 0.0, period)
