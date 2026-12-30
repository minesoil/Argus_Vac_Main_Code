"""Run paired offline Phase 1 schedules and build their local replay."""

from argparse import ArgumentParser
import json
from pathlib import Path

from . import straight_stop_candidate as candidate
from . import straight_stop_cases as cases
from . import straight_stop_replay as replay


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path,
                        help="new directory under an existing parent")
    args = parser.parse_args()
    args.out.mkdir()
    schedules = [*cases.matrix(), *cases.arbitration_edges(), *cases.commitment_deadlines()]
    saved = []
    with (args.out / "events.jsonl").open("x", encoding="utf-8", newline="\n") as output:
        for variant in ("unchanged", "candidate"):
            for case in schedules:
                link = candidate.link_for(case) if variant == "candidate" else None
                rows = [dict(row, variant=variant) for row in cases.run_case(case, link)]
                for row in rows:
                    output.write(json.dumps(row, allow_nan=False) + "\n")
                output.flush()
                saved.extend(rows)
    with (args.out / "REPLAY.html").open("x", encoding="utf-8", newline="\n") as output:
        output.write(replay.render(saved))


if __name__ == "__main__":
    main()
