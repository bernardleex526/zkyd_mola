import unittest
from system_supervisor.gate import GateConfig, GateInputs, SafetyGate

class SupervisorColconTest(unittest.TestCase):
    def test_default_state_is_fail_closed(self):
        gate = SafetyGate(GateConfig(1, 1, 1, 1))
        decision = gate.evaluate(GateInputs(now_ns=0))
        self.assertFalse(decision.motion_allowed)
