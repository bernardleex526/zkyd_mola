from dataclasses import replace

from system_supervisor.gate import GateConfig, GateInputs, SafetyGate, TransformWatchdog


def test_static_map_remains_valid_without_republication():
    now = 60_000_000_000
    inputs = GateInputs(now, now, now, now, 1, 3, 0, 1)
    assert SafetyGate(GateConfig(100, 100, 100)).evaluate(inputs).motion_allowed
    assert not SafetyGate(GateConfig(100, 100, 100)).evaluate(
        replace(inputs, map_received_ns=None)).motion_allowed


def test_cached_transform_does_not_renew_steady_deadline():
    watch = TransformWatchdog(timeout_ns=500)
    assert watch.observe(1000, 1000, 2000) == 2000
    assert watch.observe(1000, 1000, 2400) == 2000
    assert watch.observe(1000, 1000, 2600) is None


def test_new_transform_recovers_but_old_initial_cache_is_rejected():
    watch = TransformWatchdog(timeout_ns=500)
    assert watch.observe(5000, 1000, 2000) is None
    assert watch.observe(5000, 5000, 2100) == 2100
    assert watch.observe(5100, 5100, 2200) == 2200


def test_clock_reset_requires_fresh_transform_and_zero_clock_blocks():
    watch = TransformWatchdog(timeout_ns=500)
    assert watch.observe(5000, 5000, 1000) == 1000
    assert watch.observe(0, 5000, 1100) is None
    assert watch.observe(1000, 1000, 1200) == 1200
    assert watch.observe(900, 1000, 1300) is None
    assert watch.observe(1000, 1000, 1400) == 1400


def test_large_future_transform_and_regressing_stamps_block():
    watch = TransformWatchdog(timeout_ns=500)
    assert watch.observe(1000, 5000, 1000) is None
    assert watch.observe(1000, 1000, 1100) == 1100
    assert watch.observe(1100, 900, 1200) is None
