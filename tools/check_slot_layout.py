"""Cross-check a slot_layout run against its raw records (read only, offline).

    .venv/Scripts/python.exe tools/check_slot_layout.py results_experiments/slot_layout_<stamp> [RUN_ID_SUBSTRING]

Prints the transfers, the camera surveys, the grasp attempts and, when a run id from logs/live/events.jsonl is given
(for example slot_layout_live_16128), the event counts, fallen poses and every event that carries a stance offset.
"""
import collections, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def find(obj, names, path=""):
    """Yield (path, value) for every key in `names`, at any depth."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k in names: yield f"{path}{k}", v
            else: yield from find(v, names, f"{path}{k}.")
    elif isinstance(obj, list):
        for i, v in enumerate(obj): yield from find(v, names, f"{path}{i}.")


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__); return 2
    folder = argv[0]
    with open(os.path.join(folder, "steps.jsonl"), encoding="utf-8") as f: steps = [json.loads(x) for x in f if x.strip()]
    print("step keys:", sorted({k for s in steps for k in s}))
    for s in steps:
        print(s.get("kind"), s.get("route"), s.get("colour"), s.get("status"), "slot_error_m", s.get("slot_error_m"),
              "yaw", s.get("yaw_off_deg"), "verified", s.get("verified"))
        for p, v in find(s, {"yaw_compensation", "used_offset_deg"}): print("   ", p, json.dumps(v)[:400])
    for name in ("surveys.json", "grasp_attempts.json"):
        path = os.path.join(folder, name)
        if not os.path.exists(path): print(name, "missing"); continue
        with open(path, encoding="utf-8") as f: data = json.load(f)
        print(name, type(data).__name__, len(data))
        for p, v in find(data, {"correct", "missed", "wrong", "extra", "held", "attempt"}): print("   ", p, json.dumps(v)[:160])
    if len(argv) > 1:
        kinds, fallen, offsets = collections.Counter(), 0, []
        with open(os.path.join(ROOT, "logs", "live", "events.jsonl"), encoding="utf-8") as f:
            for line in f:
                if argv[1] not in line: continue
                event = json.loads(line)
                kinds[event.get("kind")] += 1
                fallen += bool((event.get("pose") or {}).get("fallen"))
                if "offset_deg" in line or "yaw_compensation" in line: offsets.append(line.strip()[:600])
        print("events", dict(kinds), "fallen poses", fallen)
        for line in offsets: print("   ", line)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
