"""Set verdict for a test: one verdict per result over the full declared set of placements.

    python3 -m eval.sets find_car results/find_car

A result is PASS only when every declared case is present, every case's evaluator controls
behave (positive passes, negative fails) and every case passes it. Any NO VERDICT
case makes that result NO VERDICT; a partial set or failed controls give NO VERDICT too.
"""
import json
import os
import sys

from eval.find_car import PLACEMENTS

CASE_SETS = {"smoke": [PLACEMENTS[0]["id"]], "find_car": [p["id"] for p in PLACEMENTS]}
GOOD_CONTROLS = {"positive_control": "PASS", "negative_control": "FAIL"}


def summarize(test, cases):
    declared = CASE_SETS[test]
    present = {c["case"]["id"]: c for c in cases}
    lines = sorted({name for c in cases for name in c["verdicts"]})
    out = {}
    for line in lines:
        verdicts = [present[i]["verdicts"].get(line) if i in present else None for i in declared]
        if any(v is None for v in verdicts):
            out[line] = "NO VERDICT (partial case set)"
        elif not all(present[i]["controls"] == GOOD_CONTROLS for i in declared):
            out[line] = "NO VERDICT (evaluator controls failed)"
        elif any(v.startswith("NO VERDICT") for v in verdicts):
            out[line] = "NO VERDICT (a case did not complete)"
        else:
            out[line] = "PASS" if all(v == "PASS" for v in verdicts) else "FAIL"
    return {"test": test, "declared_cases": declared, "set_verdicts": out,
            "cases": {i: present[i]["verdicts"] if i in present else None for i in declared}}


def report(s, cases):
    """Plain-text summary for the terminal; summary.json holds the same verdicts."""
    by_id = {c["case"]["id"]: c for c in cases}
    out = [f"\n{s['test']}: results by placement"]
    for i in s["declared_cases"]:
        c = by_id.get(i)
        if c is None:
            out.append(f"  {i:<20} not run")
            continue
        parts = [f"{k} {v}" for k, v in c["verdicts"].items()]
        if c.get("computer_asleep_s"):
            parts.append(f"(computer asleep {c['computer_asleep_s']} s, run resumed)")
        out.append(f"  {i:<20} " + ", ".join(parts))
    out.append("Overall: " + ", ".join(f"{k} {v}" for k, v in s["set_verdicts"].items()))
    return "\n".join(out)


def main():
    test, root = sys.argv[1], sys.argv[2]
    cases = []
    for i in CASE_SETS[test]:
        path = os.path.join(root, i, "case.json")
        if os.path.exists(path):
            with open(path) as f:
                cases.append(json.load(f))
    s = summarize(test, cases)
    with open(os.path.join(root, "summary.json"), "w") as f:
        json.dump(s, f, indent=1)
    print(report(s, cases))
    return 0 if s["set_verdicts"] and all(v == "PASS" for v in s["set_verdicts"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
