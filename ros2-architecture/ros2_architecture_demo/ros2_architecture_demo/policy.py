"""ROS-independent proposal validation. Python standard library only.

This is a teaching policy, not a controller or a safety-rated stop function.
ROS adapters must call output() periodically; a dead process cannot do so.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Proposal:
    stamp_ns: int
    frame_id: str
    linear_x: float
    angular_z: float
    other_axes: tuple = (0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Decision:
    linear_x: float
    angular_z: float
    reason: str


class ProposalGate:
    """One trusted publisher, one clock domain, fixed illustrative limits.

    Invalid input revokes the previous proposal. Receipt silence uses a local
    monotonic clock; input age uses the producer's stamped ROS clock. A repeated
    or older accepted timestamp is rejected, so old packets cannot refresh the
    lease. Recovery requires a fresh valid proposal. These checks do not prove
    that a publisher is authorized or that its timestamp is truthful.
    """
    MAX_INPUT_AGE_NS = 500_000_000
    MAX_FUTURE_NS = 50_000_000
    RECEIPT_TIMEOUT_S = 0.3
    MAX_LINEAR_X = 0.5
    MAX_ANGULAR_Z = 1.0

    def __init__(self):
        self.proposal = None
        self.reason = "waiting_for_input"
        self.last_receipt = None
        self.last_accepted_stamp = None
        self.last_ros_ns = None
        self.last_monotonic = None

    def _clock_ok(self, now_ns, monotonic_s):
        if not isinstance(now_ns, int) or now_ns <= 0 or not math.isfinite(monotonic_s):
            self.proposal = None
            self.reason = "invalid_clock"
            return False
        backwards = ((self.last_ros_ns is not None and now_ns < self.last_ros_ns)
                     or (self.last_monotonic is not None and monotonic_s < self.last_monotonic))
        self.last_ros_ns, self.last_monotonic = now_ns, monotonic_s
        if backwards:
            self.proposal = None
            self.last_accepted_stamp = None
            self.last_receipt = None
            self.reason = "clock_backwards"
            return False
        return True

    def receive(self, proposal, now_ns, monotonic_s):
        if not self._clock_ok(now_ns, monotonic_s):
            return self.reason
        self.last_receipt = monotonic_s
        values = (proposal.linear_x, proposal.angular_z) + tuple(proposal.other_axes)
        age_ns = now_ns - proposal.stamp_ns
        if (len(proposal.other_axes) != 4
                or not all(math.isfinite(v) for v in values)):
            reason = "invalid_number"
        elif proposal.frame_id != "base_link":
            reason = "wrong_frame"
        elif proposal.stamp_ns <= 0:
            reason = "invalid_stamp"
        elif age_ns < -self.MAX_FUTURE_NS:
            reason = "future_stamp"
        elif age_ns > self.MAX_INPUT_AGE_NS:
            reason = "stale_input"
        elif self.last_accepted_stamp is not None and proposal.stamp_ns <= self.last_accepted_stamp:
            reason = "out_of_order"
        elif any(v != 0.0 for v in proposal.other_axes):
            reason = "unsupported_axis"
        elif abs(proposal.linear_x) > self.MAX_LINEAR_X or abs(proposal.angular_z) > self.MAX_ANGULAR_Z:
            reason = "outside_limits"
        else:
            self.proposal = proposal
            self.last_accepted_stamp = proposal.stamp_ns
            self.reason = "accepted"
            return self.reason
        self.proposal = None  # Do not silently retain the last nonzero proposal.
        self.reason = reason
        return reason

    def output(self, now_ns, monotonic_s):
        if not self._clock_ok(now_ns, monotonic_s):
            return Decision(0.0, 0.0, self.reason)
        if self.last_receipt is not None and monotonic_s - self.last_receipt > self.RECEIPT_TIMEOUT_S:
            self.proposal = None
            self.reason = "input_timeout"
        if self.proposal is not None:
            age_ns = now_ns - self.proposal.stamp_ns
            if age_ns > self.MAX_INPUT_AGE_NS:
                self.proposal = None
                self.reason = "stale_input"
            elif age_ns < -self.MAX_FUTURE_NS:
                self.proposal = None
                self.reason = "future_stamp"
        if self.proposal is None:
            return Decision(0.0, 0.0, self.reason)
        return Decision(self.proposal.linear_x, self.proposal.angular_z, "accepted")
