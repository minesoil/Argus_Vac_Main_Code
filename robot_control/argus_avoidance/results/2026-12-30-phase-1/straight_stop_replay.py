"""Make a standalone read-only replay from saved Phase 1 JSONL events."""

from argparse import ArgumentParser
from collections import defaultdict
from html import escape
import json
from pathlib import Path


ORDINARY = "arrival_before_stop"
BEFORE = "renewal_before_commit_both_stops_lost"
AFTER = "renewal_after_commit_both_stops_lost"
FLAG = '<div class="flag">SIMULATED · HOLD</div>'
TITLES = {
    "normal": "A clear path ends on its own",
    ORDINARY: "Receiver accepts Stop",
    BEFORE: "Renewal awaiting commitment",
    AFTER: "Earlier commitment arrives late",
}
ACTORS = {
    "input": "Scan source",
    "host": "Host controller",
    "operator": "Operator",
    "link": "Fake link",
    "receiver": "Fake receiver",
    "watchdog": "Host watchdog",
    "simulation": "Original simulator",
    "fixture": "Test scheduler",
    "clock": "Test clock",
}
EVENTS = {
    "stop_invoked": "Stop invoked",
    "stop_lock_acquired": "Stop acquired host lock",
    "committed": "Request committed",
    "intent": "Request formed",
    "expiry": "Permission expired",
    "accepted": "Request accepted",
    "rejected": "Request rejected",
    "reply_missing": "Reply missing",
    "request_lost": "Request dropped",
    "offer_rejected": "Offer blocked",
}
CSS = """
:root{color-scheme:light;--ink:#142433;--muted:#536472;--paper:#f5f7fa;--line:#dce4eb;
--white:#fff;--active:#155469;--pale:#e8f3f5;--notice:#943f22;--faint:#fff1e9}
*{box-sizing:border-box}
body{margin:0;background:var(--paper);color:var(--ink);font:16px/1.55 system-ui,sans-serif}
main{width:100%;max-width:1160px;margin:auto;padding:44px 28px 64px}
header{max-width:760px;margin-bottom:30px}
h1{line-height:1.06;margin:12px 0 15px;font-size:clamp(2rem,6vw,4.5rem)}
h2{line-height:1.15;margin:0 0 12px;font-size:1.5rem}
h3{line-height:1.25;margin:6px 0 10px;font-size:1.1rem}
p{color:var(--muted);margin:8px 0 14px}
.flag{font-size:.78rem;font-weight:750;color:var(--notice);letter-spacing:.09em}
section,article,details,.scroll,.compare,.chart-row{min-width:0;max-width:100%}
.card,details{background:var(--white);border:1px solid var(--line);border-radius:10px;padding:16px}
.card,summary,p,td{overflow-wrap:anywhere}
.chart{margin:0 0 24px}
.chart-row{display:grid;gap:5px;margin:14px 0}
.chart-label{display:flex;gap:4px 12px;flex-wrap:wrap;justify-content:space-between;font-weight:650}
.chart-label strong,.when,.steps time{font-variant-numeric:tabular-nums}
.track{height:8px;background:var(--pale);border-left:2px solid var(--active);border-radius:0 4px 4px 0}
.fill{display:block;height:100%;background:var(--active);border-radius:0 4px 4px 0}
.earlier{margin-bottom:0}
.compare{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin-bottom:28px}
.steps{padding-inline-start:1.35rem;margin:10px 0 0}
.steps li{padding:4px 0}
.steps time{font-weight:700;margin-inline-end:6px}
details{margin:8px 0}
summary{font-weight:650;cursor:pointer}
.scroll{display:block;width:100%;overflow-x:auto}
table{width:100%;min-width:39rem;table-layout:fixed;border-collapse:collapse;font-size:.84rem;text-align:left}
th,td{padding:6px 7px;border-bottom:1px solid var(--line);vertical-align:top}
th{color:var(--muted);font-weight:650}
th:nth-child(1){width:7%}
th:nth-child(2){width:16%}
th:nth-child(3){width:16%}
th:nth-child(4){width:20%}
.when{white-space:nowrap}
.hostmark{background:var(--faint)}
.linkmark{background:var(--pale)}
.small{font-size:.83rem}
@media(max-width:670px){main{padding:24px 12px 42px}.compare{grid-template-columns:minmax(0,1fr)}}
@media print{main{padding:0}.card,details{border-radius:0}.compare{display:block}.card{margin-bottom:10px}}
"""


def display(value):
    return escape(str(value))


def wheel_pair(value):
    return "(" + ", ".join(map(str, value)) + ")"


def event_details(row):
    fields = []
    frame = row.get("frame")
    if frame:
        fields.append(f"#{frame['number']} {frame['kind'].replace('_', ' ')} "
                      f"epoch {frame['epoch']} · {wheel_pair(frame['wheels'])}")
    for key, label in (
        ("phase", "host"), ("reason", "reason"), ("fault", "fault"),
        ("wheels", "receiver targets"), ("host_wheels", "host targets"),
        ("authority", "receiver epoch"), ("expiry_ms", "expiry (ms)"),
        ("sequence", "scan"), ("truth", "synthetic source"), ("error", "error"),
        ("label", "sample"), ("host_limit", "host deadline (s)"),
        ("host_seconds", "host clock (s)"),
        ("clock_seconds", "host clock at probe (s)"), ("limit_seconds", "source limit (s)"),
        ("clock_label", "comparison"), ("receiver_clock_label", "receiver clock"),
        ("edge", "source edge (-1 below / 0 equal / +1 above)"),
        ("block_reason", "withheld because"),
    ):
        value = row.get(key)
        if value is not None:
            if key in ("wheels", "host_wheels"):
                value = wheel_pair(value)
            fields.append(f"{label} {value}")
    return display(" · ".join(fields))


def stop_notice(rows):
    return next((row for row in rows if row["event"] == "stop_invoked"), None)


def relative_ms(row, notice):
    return row["ms"] - notice["ms"]


def time_label(ms):
    return f"{ms:+g} ms" if ms else "0 ms"


def is_frame(row, event, kind):
    return row["event"] == event and (row.get("frame") or {}).get("kind") == kind


def receiver_zero_after(rows, notice):
    return next((row for row in rows if row["order"] > notice["order"]
                 and row["actor"] == "receiver"
                 and tuple(row.get("wheels", ())) == (0, 0)), None)


def event_table(rows):
    notice = stop_notice(rows)
    rendered = []
    for row in rows:
        event = row["event"]
        style = "hostmark" if event in ("stop_invoked", "stop_lock_acquired") else ""
        if event in ("committed", "accepted", "expiry", "offer_rejected"):
            style = "linkmark"
        if row.get("frame") and event == "committed" and notice is not None:
            if row["order"] > notice["order"] and row["frame"]["kind"] != "stop":
                style = "hostmark"
        offset = "" if notice is None else f" <small>({relative_ms(row, notice):+g})</small>"
        actor = ACTORS.get(row["actor"], row["actor"])
        description = EVENTS.get(event, event.replace("_", " ").capitalize())
        rendered.append(
            f'<tr class="{style}"><td class="when">{row["order"]}</td>'
            f'<td class="when">{row["ms"]:g}{offset}</td>'
            f'<td>{display(actor)}</td><td>{display(description)}</td>'
            f'<td>{event_details(row)}</td></tr>'
        )
    time_header = "Run ms (from Stop)" if notice is not None else "Run ms"
    return (f'<div class="scroll"><table><thead><tr><th>#</th><th>{time_header}</th>'
            '<th>Actor</th><th>Event</th><th>Details</th></tr></thead>'
            f'<tbody>{"".join(rendered)}</tbody></table></div>')


def earlier_commit_note(rows):
    notice = stop_notice(rows)
    if notice is None:
        return ""
    committed = next((row for row in rows if is_frame(row, "committed", "renewal")
                      and row["order"] < notice["order"]), None)
    if committed is None:
        return ""
    accepted = next((row for row in rows if is_frame(row, "accepted", "renewal")
                     and row["frame"] == committed["frame"]
                     and row["order"] > notice["order"]), None)
    zero = receiver_zero_after(rows, notice)
    if accepted is None or zero is None:
        return ""
    return (f'<p class="earlier">In the separate candidate run with a renewal already committed, '
            f'the receiver still accepted it at {time_label(relative_ms(accepted, notice))}. '
            f'Its targets first reached zero at {time_label(relative_ms(zero, notice))}.</p>')


def compare_summary(groups):
    comparisons = (
        (("unchanged", ORDINARY), "Ordinary Stop"),
        (("unchanged", BEFORE), "Both Stop messages lost · unchanged"),
        (("candidate", BEFORE), "Both Stop messages lost · candidate"),
    )
    samples = []
    for key, heading in comparisons:
        rows = groups.get(key, ())
        notice = stop_notice(rows)
        if notice is not None:
            zero = receiver_zero_after(rows, notice)
            samples.append((heading, relative_ms(zero, notice) if zero is not None else None))
    if not samples:
        return ""
    maximum = max((delay for _, delay in samples if delay is not None), default=0) or 1
    bars = []
    for heading, delay in samples:
        value = time_label(delay) if delay is not None else "No zero observed"
        width = 100 * delay / maximum if delay is not None else 0
        track = (f'<div class="track" aria-hidden="true"><span class="fill" '
                 f'style="width:{width:.3f}%"></span></div>' if delay is not None else "")
        bars.append(f'<div class="chart-row"><div class="chart-label">'
                    f'<span>{display(heading)}</span><strong>{value}</strong></div>{track}</div>')
    return (f'<section class="card chart" aria-label="First zero targets after Stop">{FLAG}'
            '<h2>First zero targets after Stop</h2>'
            '<p>Elapsed time from invoking Stop to the first zero reported by the simulated receiver.</p>'
            f'{"".join(bars)}{earlier_commit_note(groups.get(("candidate", AFTER), ()))}</section>')


def compact_sequence(rows, heading):
    notice = stop_notice(rows)
    if notice is None:
        return ""
    descriptions = []
    for row in rows:
        if row["order"] < notice["order"]:
            continue
        if row is notice:
            description = "Stop invoked on the host."
        elif row["event"] == "stop_lock_acquired":
            description = "The host Stop handler gets the lock."
        elif is_frame(row, "committed", "renewal"):
            description = "The fake link takes the renewal. The host can no longer withdraw it."
        elif is_frame(row, "accepted", "renewal"):
            description = "The fake receiver accepts the renewal and extends its permission."
        elif is_frame(row, "reply_missing", "renewal"):
            description = "The host does not get the renewal reply."
        elif is_frame(row, "offer_rejected", "renewal"):
            description = "The candidate withdraws the renewal before commitment."
        elif is_frame(row, "request_lost", "stop"):
            description = "One Stop message is lost."
        elif is_frame(row, "accepted", "stop"):
            description = "The fake receiver accepts Stop and sets its targets to zero."
        elif is_frame(row, "reply", "stop"):
            description = "The host receives the receiver's Stop reply."
        elif row["event"] == "expiry":
            description = "Receiver permission expires and its targets go to zero."
        else:
            continue
        descriptions.append(f'<li><time>{time_label(relative_ms(row, notice))}</time>'
                            f'{description} <small>(event {row["order"]})</small></li>')
    return (f'<article class="card">{FLAG}<h3>{display(heading)}</h3>'
            f'<ol class="steps">{"".join(descriptions)}</ol></article>')


def render(rows):
    groups = defaultdict(list)
    for row in rows:
        variant = row.get("variant", row.get("implementation", "unchanged"))
        groups[variant, row["case"]].append(row)
    if not groups:
        raise ValueError("no timeline events")
    steps = "".join((
        compact_sequence(groups.get(("unchanged", ORDINARY), ()), "Ordinary Stop"),
        compact_sequence(groups.get(("unchanged", BEFORE), ()), "Both Stop messages lost"),
    ))
    tables = []
    for (variant, name), events in groups.items():
        title = display(TITLES.get(name, name.replace("_", " ").capitalize()))
        expectation = display(events[0].get("expected", ""))
        tables.append(f'<details><summary>{title} · {display(variant)}</summary>{FLAG}'
                      f'<p class="small"><strong>Expected</strong> {expectation}</p>'
                      f'{event_table(events)}</details>')
    return f"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; form-action 'none'; base-uri 'none'">
<title>Argus Phase 1 Stop replay</title><style>{CSS}</style>
<main>
<header>{FLAG}
<h1>When Stop arrives mid-run</h1>
<p>A request commits when it enters the fake link and can no longer be withdrawn by the host.
A renewal asks the receiver to let the current movement continue.</p>
<p>Zero means the receiver reported zero targets. The study did not measure when real wheels stop.</p>
</header>
{compare_summary(groups)}
<section aria-label="Observed Stop sequences"><h2>What happened</h2><div class="compare">{steps}</div></section>
<section aria-label="Full event records"><h2>Full event records</h2>
<p>Each schedule shows its expected behavior above the observed events. The event number
breaks ties. A zero difference between two timestamps means that the clock did not advance
between those two ordered events. Times in parentheses count from invoking Stop.</p>
{"".join(tables)}</section>
</main></html>
"""


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("events", nargs="+", type=Path, help="saved JSONL event streams")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for path in args.events
            for line in path.read_text(encoding="utf-8-sig").splitlines() if line.strip()]
    with args.output.open("x", encoding="utf-8", newline="\n") as output:
        output.write(render(rows))


if __name__ == "__main__":
    main()
