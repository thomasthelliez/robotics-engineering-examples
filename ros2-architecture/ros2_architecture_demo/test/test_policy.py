import math
import unittest
from dataclasses import replace
from ros2_architecture_demo.policy import Proposal, ProposalGate, Decision


class PolicyChecks(unittest.TestCase):
    def setUp(self):
        self.gate = ProposalGate()
        self.now = 10_000_000_000
        self.fresh = Proposal(self.now, "base_link", 0.2, 0.1)

    def accept(self):
        self.assertEqual(self.gate.receive(self.fresh, self.now, 0.0), "accepted")

    def test_startup_has_no_nonzero_output(self):
        self.assertEqual(self.gate.output(self.now, 0.0), Decision(0.0, 0.0, "waiting_for_input"))

    def test_fresh_input_passes_unchanged(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now + 50_000_000, 0.05), Decision(0.2, 0.1, "accepted"))

    def test_silence_expires_and_does_not_restore_itself(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now + 300_000_000, 0.3).reason, "accepted")
        self.assertEqual(self.gate.output(self.now + 310_000_000, 0.31), Decision(0.0, 0.0, "input_timeout"))
        self.assertEqual(self.gate.output(self.now + 320_000_000, 0.32).linear_x, 0.0)

    def test_stale_packet_revokes_previous_nonzero_output(self):
        self.accept()
        stale = replace(self.fresh, stamp_ns=self.now - 1_000_000_000)
        self.assertEqual(self.gate.receive(stale, self.now + 100_000_000, 0.1), "stale_input")
        self.assertEqual(self.gate.output(self.now + 150_000_000, 0.15), Decision(0.0, 0.0, "stale_input"))

    def test_age_boundary_is_inclusive(self):
        p = replace(self.fresh, stamp_ns=self.now - 500_000_000)
        self.assertEqual(self.gate.receive(p, self.now, 0.0), "accepted")
        self.assertEqual(self.gate.output(self.now + 1, 0.0).reason, "stale_input")

    def test_future_timestamp_limit(self):
        p = replace(self.fresh, stamp_ns=self.now + 50_000_000)
        self.assertEqual(self.gate.receive(p, self.now, 0.0), "accepted")
        p = replace(self.fresh, stamp_ns=self.now + 50_000_001)
        self.assertEqual(self.gate.receive(p, self.now, 0.0), "future_stamp")
        self.assertEqual(self.gate.output(self.now, 0.0).linear_x, 0.0)

    def test_duplicate_and_reordered_input_cannot_keep_output_active(self):
        for offset in (0, -1):
            with self.subTest(offset=offset):
                gate = ProposalGate()
                gate.receive(self.fresh, self.now, 0.0)
                p = replace(self.fresh, stamp_ns=self.now + offset)
                self.assertEqual(gate.receive(p, self.now + 100_000_000, 0.1), "out_of_order")
                self.assertEqual(gate.output(self.now + 100_000_000, 0.1).linear_x, 0.0)

    def test_fresh_valid_input_recovers_after_timeout(self):
        self.accept()
        self.gate.output(self.now + 310_000_000, 0.31)
        p = replace(self.fresh, stamp_ns=self.now + 400_000_000)
        self.assertEqual(self.gate.receive(p, self.now + 400_000_000, 0.4), "accepted")
        self.assertEqual(self.gate.output(self.now + 400_000_000, 0.4).linear_x, 0.2)

    def test_frame_and_unsupported_axes_are_rejected(self):
        for p, reason in [(replace(self.fresh, frame_id="map"), "wrong_frame"),
                          (replace(self.fresh, other_axes=(0.1, 0, 0, 0)), "unsupported_axis")]:
            self.assertEqual(self.gate.receive(p, self.now, 0.0), reason)
            self.assertEqual(self.gate.output(self.now, 0.0).linear_x, 0.0)

    def test_nonfinite_values_are_rejected(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                self.assertEqual(self.gate.receive(replace(self.fresh, linear_x=value), self.now, 0.0), "invalid_number")

    def test_limits_reject_rather_than_clip(self):
        for x, z in [(0.50001, 0), (-0.50001, 0), (0, 1.00001), (0, -1.00001)]:
            self.assertEqual(self.gate.receive(replace(self.fresh, linear_x=x, angular_z=z), self.now, 0.0), "outside_limits")
        for x, z in [(0.5, 1.0), (-0.5, -1.0)]:
            gate = ProposalGate()
            self.assertEqual(gate.receive(replace(self.fresh, linear_x=x, angular_z=z), self.now, 0.0), "accepted")

    def test_backward_ros_clock_revokes_until_new_valid_input(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now - 100_000_000, 0.1).reason, "clock_backwards")
        self.assertEqual(self.gate.output(self.now - 50_000_000, 0.2).linear_x, 0.0)
        p = replace(self.fresh, stamp_ns=self.now - 40_000_000)
        self.assertEqual(self.gate.receive(p, p.stamp_ns, 0.21), "accepted")

    def test_forward_clock_jump_expires_input(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now + 2_000_000_000, 0.1).reason, "stale_input")

    def test_receipt_timeout_works_even_with_frozen_ros_clock(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now, 0.31).reason, "input_timeout")

    def test_bad_clock_and_zero_stamp_fail_closed(self):
        self.accept()
        self.assertEqual(self.gate.output(self.now, -1).reason, "clock_backwards")
        self.assertEqual(self.gate.receive(replace(self.fresh, stamp_ns=0), self.now, 0.0), "invalid_stamp")
        self.assertEqual(self.gate.output(self.now, math.nan), Decision(0.0, 0.0, "invalid_clock"))


if __name__ == "__main__":
    unittest.main()
