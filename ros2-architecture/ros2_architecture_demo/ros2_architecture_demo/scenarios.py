"""Deterministic policy observations without ROS or elapsed-time sleeping."""
from dataclasses import asdict
import json
from .policy import Proposal, ProposalGate


def main():
    gate = ProposalGate()
    origin = 10_000_000_000
    rows = []
    def observe(label, elapsed, stamp_elapsed=None):
        now = origin + round(elapsed * 1_000_000_000)
        if stamp_elapsed is not None:
            gate.receive(Proposal(origin + round(stamp_elapsed * 1_000_000_000),
                                  "base_link", 0.2, 0.1), now, elapsed)
        rows.append(dict(scenario=label, elapsed_s=elapsed, **asdict(gate.output(now, elapsed))))
    observe("before first input", 0.0)
    observe("fresh input", 0.1, 0.1)
    observe("old stamped input", 0.2, -0.8)
    observe("fresh input recovers", 0.3, 0.3)
    observe("silence for 0.31 seconds", 0.61)
    observe("fresh input after silence", 0.7, 0.7)
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
