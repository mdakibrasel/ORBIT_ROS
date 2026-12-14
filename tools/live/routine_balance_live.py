"""Live diagnosis of the whole-body routines on the Webots NAO: dance -> tai_chi -> sit_down -> stand_up -> smooth turn.

After every step it records the measured foot loads (LFsr/RFsr normal force), torso height and up-axis, the measured
posture and the routine's own result, so a failure can be traced to the state the previous step left behind.

    python tools/live/routine_balance_live.py [--scene bedroom] [--sequence dance,tai_chi,sit_down,stand_up,turn]

Writes results_experiments/routine_balance_<stamp>/summary.json.
"""
import argparse, json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)


def state(nao):
    feet = nao._foot_state()
    up, fwd = nao.body_axes()
    p = nao.node.getPosition()
    return {"fsr_n": [round(f, 1) for f, _, _ in feet], "torso_z": round(p[2], 3), "up_z": round(up, 3),
            "posture": nao.measured_posture(), "x": round(p[0], 3), "y": round(p[1], 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="bedroom")
    ap.add_argument("--sequence", default="dance,tai_chi,sit_down,stand_up,turn")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"routine_balance_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    r = s.load_scene(a.scene)
    nao = s.nao
    rows = [{"step": "load_scene", "status": r.get("status") if isinstance(r, dict) else str(r), "after": state(nao)}]
    for name in a.sequence.split(","):
        before = state(nao)
        tool, args = ("smooth_motion", {"motion": "turn_left_20", "experimental": True}) if name == "turn" else (name, {})
        t0 = time.monotonic()
        res = s.robot_call(tool, args)
        rows.append({"step": name, "status": res.get("status"), "message": str(res.get("message"))[:240],
                     "data": res.get("data"), "wall_s": round(time.monotonic() - t0, 1), "before": before, "after": state(nao)})
        print(json.dumps(rows[-1])[:600], flush=True)
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(rows, fh, indent=1, default=str)
    print("->", out, flush=True)


if __name__ == "__main__":
    main()
