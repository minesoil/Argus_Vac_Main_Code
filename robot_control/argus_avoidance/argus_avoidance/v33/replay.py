"""Audit a private V3.2 capture with V3.3. No live controller or serial access."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from ..v3.sweep_data import FORMAT, Measurement, unpack
from .navigation import (
    MAX_SWEEP_COUNT, Navigation, finite_number, stationary_measurement, valid_measurement,
)


def observation_data(rows, observations):
    if type(observations) not in (list, tuple) or len(observations) != len(rows):
        raise ValueError("One independent observation per recorded row is required")
    measurements = []
    previous_sequence = 0
    for index, (item, record) in enumerate(zip(rows, observations), start=1):
        raw = item.get("sweep") if type(item) is dict else None
        seq = raw.get("sequence") if type(raw) is dict else None
        observed = record.get("sequence") if type(record) is dict else None
        if (type(seq) is not int or type(observed) is not int
                or not 0 < seq <= MAX_SWEEP_COUNT or observed != seq):
            raise ValueError(f"Observation sequence differs from recording at row {index}")
        if seq <= previous_sequence:
            raise ValueError(f"Observation sequence must increase at row {index}")
        measurement = Measurement(record.get("metres"), record.get("radians"), record.get("stopped"))
        if (not valid_measurement(measurement)
                or (measurement.stopped and not stationary_measurement(measurement))):
            raise ValueError(f"Invalid independent observation at row {index}")
        measurements.append(measurement)
        previous_sequence = seq
    return measurements


def read_sweep(raw, index):
    if raw is None:
        return None
    ranges = raw.get("ranges") if type(raw) is dict else None
    if type(ranges) not in (tuple, list) or any(
            value is not None and not finite_number(value) for value in ranges):
        raise ValueError(f"Invalid sweep ranges at row {index}")
    if not {"sequence", "started", "finished", "nodes"} <= raw.keys():
        raise ValueError(f"Invalid sweep metadata at row {index}")
    return unpack(raw)


def replay(data, observations=None, reference_mm=None, coverage=None):
    if reference_mm is not None and not finite_number(reference_mm):
        raise ValueError("Reference distance in millimetres must be a finite number")
    rows = data.get("rows") if type(data) is dict else None
    if (type(rows) not in (list, tuple) or not rows or data.get("format") != FORMAT
            or type(data.get("samples")) is not int or len(rows) != data["samples"]):
        raise ValueError("Expected a complete stopped capture")
    measurements = observation_data(rows, observations) if observations is not None else None
    nav = Navigation(data.get("pose"))
    accepted, last, first_issue, gaps, reasons = 0, None, None, Counter(), Counter()
    for i, item in enumerate(rows):
        if type(item) is not dict:
            raise ValueError(f"Invalid sweep row {i+1}")
        sweep = read_sweep(item.get("sweep"), i+1)
        if sweep is not None:
            gaps.update(j for j,r in enumerate(sweep.ranges) if not math.isfinite(r))
        if nav.state in ("FAULT_STOP", "CANCELLED"):
            continue
        measurement = measurements[i] if measurements is not None else None
        result = nav.tick(item.get("now"), sweep, measurement=measurement,
                          cancel=item.get("cancel", False), error=item.get("error"))
        reasons[result["reason"]] += 1
        if result["accepted"]:
            accepted += 1
            last = i+1
        elif first_issue is None:
            first_issue = dict(row=i+1, reason=result["reason"])
    end = None
    if last == len(rows) and nav.state == "ASSESS":
        end = [round(nav.pose[0]*1000, 2), round(nav.pose[1]*1000, 2),
               round(math.degrees(nav.pose[2]), 2)]
    if coverage:
        # An audit artifact only. A new localization frame cannot import these cells.
        import numpy as np
        from ..v3.mapping import CELL
        with Path(coverage).open("xb") as output:
            np.savez_compressed(output, verified=nav.grid.covered, cell_metres=CELL)
    return dict(state=nav.state, drive_enabled=False, accepted=accepted, recorded=len(rows),
                last_accepted_row=last, first_issue=first_issue, reasons=dict(reasons),
                missing_by_sector=dict(gaps), verified_cells=result["covered_cells"],
                endpoint_mm_left_mm_ccw_deg=end,
                forward_error_mm=None if end is None or reference_mm is None
                else round(end[0]-reference_mm, 2))


def unique_json_fields(pairs):
    fields = {}
    for key, value in pairs:
        if key in fields:
            raise ValueError("Duplicate JSON field")
        fields[key] = value
    return fields


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--observations", type=Path)
    parser.add_argument("--reference-mm", type=float)
    parser.add_argument("--coverage", type=Path)
    args = parser.parse_args()
    try:
        observations = (json.loads(args.observations.read_text(), object_pairs_hook=unique_json_fields)
                        if args.observations else None)
        if args.observations and observations is None:
            raise ValueError("Expected an array of independent observations")
        data = json.loads(args.capture.read_text(), object_pairs_hook=unique_json_fields)
        report = replay(data, observations, args.reference_mm, args.coverage)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(report, allow_nan=False, indent=2))
    return 0 if report["state"] == "ASSESS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
