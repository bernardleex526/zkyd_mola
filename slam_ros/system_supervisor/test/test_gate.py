from system_supervisor.gate import GateConfig, GateInputs, SafetyGate

CFG = GateConfig(750_000_000, 500_000_000, 500_000_000, 5_000_000_000)

def ready(now=10_000_000_000):
    return GateInputs(now, now, now, now, now, 3, 0, 1)

def test_ready_allows_motion():
    assert SafetyGate(CFG).evaluate(ready()).motion_allowed

def test_every_missing_dependency_fails_closed():
    gate = SafetyGate(CFG)
    value = ready()
    fields = ["status_received_ns", "localization_received_ns", "tf_stamp_ns", "map_received_ns"]
    for field in fields:
        broken = GateInputs(**{**value.__dict__, field: None})
        assert not gate.evaluate(broken).motion_allowed

def test_unhealthy_and_mapping_mode_block():
    gate = SafetyGate(CFG)
    value = ready()
    assert gate.evaluate(GateInputs(**{**value.__dict__, "health": 1})).reason == "localization_unhealthy"
    assert gate.evaluate(GateInputs(**{**value.__dict__, "mode": 0})).reason == "not_in_localization_mode"

def test_stale_pose_blocks():
    gate = SafetyGate(CFG)
    value = ready()
    stale = GateInputs(**{**value.__dict__, "localization_received_ns": value.now_ns - CFG.localization_timeout_ns - 1})
    assert gate.evaluate(stale).reason == "localization_pose_missing_or_stale"
