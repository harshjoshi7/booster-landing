"""Run every validation case and write results/validation.md: python validate.py

The groups are independent, so they run side by side. About two minutes on four cores."""
import json
import os
import sys
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from boosterlanding.validation import GROUPS  # noqa: E402

ROOT = Path(__file__).parent


def run(name):
    return name, GROUPS[name]()


def shown(c):
    e = f"{100 * c['error']:.2g}%" if c["relative"] else f"{c['error']:.2g} {c['unit']}"
    lim = f"{100 * c['limit']:.2g}%" if c["relative"] else f"{c['limit']:g} {c['unit']}"
    return e, lim


def report(cases):
    out = ["# Validation", "", "Written by `python validate.py`. The limits were fixed in the design before the code was written, except the row marked "
           "\"coarser grid used in flight\", which was added later to show what the faster grid costs, "
           "and the limit on the stored drag curve, raised later from 0.002 to 0.005 because the fit itself varies by 0.0023 with the step rule.", ""]
    group, order = None, list(dict.fromkeys(c["group"] for c in cases))
    for c in sorted(cases, key=lambda c: order.index(c["group"])):
        if c["group"] != group:
            group = c["group"]
            out += ["", f"## {group}", "", "| Check | This code | Reference | Difference | Limit | |", "|---|---|---|---|---|---|"]
        e, lim = shown(c)
        note = f" ({c['note']})" if c["note"] else ""
        out.append(f"| {c['name'].replace('|', '&#124;')}{note} | {c['value']:.6g} {c['unit']} | {c['target']:.6g} {c['unit']} | {e} | {lim} | {'pass' if c['ok'] else 'FAIL'} |")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    with Pool() as pool:
        done = dict(pool.imap_unordered(run, sorted(GROUPS, key=lambda g: g not in ("mars", "drag_calm", "drag_wind")), chunksize=1))
    cases = [c for g in GROUPS for c in done[g]]
    (ROOT / "results").mkdir(exist_ok=True)
    (ROOT / "results" / "validation.md").write_text(report(cases))
    (ROOT / "results" / "validation.json").write_text(json.dumps(cases, indent=1))
    bad = [c for c in cases if not c["ok"]]
    print(f"{len(cases) - len(bad)} of {len(cases)} checks pass")
    for c in bad:
        print("FAIL", c["group"], c["name"], c["value"], c["target"])
    sys.exit(bool(bad))
