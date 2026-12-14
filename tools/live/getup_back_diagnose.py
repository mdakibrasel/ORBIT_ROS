"""Root-cause diagnostic for "cannot get up from the back" (fix log #20). Live Webots NAO.

Per candidate motion (fresh setup each: load_scene, setup placement on open floor, real lie_down tool), the keyframes
are played with minimum-jerk interpolation directly on the motors (no balance guard, diagnosis only) and every step
records: torso up-axis z, forward-axis z, side-axis z (rolling shows up there), torso origin height; per joint the
commanded and measured angle and the motor torque feedback against its maximum torque. Output: one JSON per candidate
with the per-keyframe tracking errors, the joints that sat at their torque limit, and the extreme torso values.

    python tools/live/getup_back_diagnose.py OUT.json
"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.motion_library import ROUTINES, min_jerk
from getup_back_search import roll_frames, situp_frames

CANDIDATES = {
    "library_sit_up": ROUTINES["sit_up"].frames,
    "roll_strongest": roll_frames({"side": "right", "l_hip": 1.3, "l_knee": 2.1, "push": 0.8, "r_hip": 0.6, "hyp": -0.6, "t_throw": 0.6}),
    "situp_momentum": situp_frames({"leg_up": 1.5, "hip_down": 1.5, "knee_down": 2.0, "arm_fwd": 1.0, "t_whip": 0.5}),
}


def run(s, frames):
    nao, sup = s.nao, s.nao.sup
    names = sorted(set().union(*(f.keys() for _, f in frames)))
    motors = {n: sup.getDevice(n) for n in names}
    motors = {n: m for n, m in motors.items() if m is not None}
    sensors = {n: m.getPositionSensor() for n, m in motors.items()}
    for n, m in motors.items():
        sensors[n].enable(nao.dt)
        try: m.enableTorqueFeedback(nao.dt)
        except Exception: pass
    nao.step(2)
    lim = {n: (m.getMinPosition(), m.getMaxPosition()) for n, m in motors.items()}
    tmax = {n: m.getMaxTorque() for n, m in motors.items()}
    times, keyed = [0.0], [{n: sensors[n].getValue() for n in motors}]
    for d, pose in frames:
        times.append(times[-1] + d)
        keyed.append({n: min(max(pose.get(n, keyed[-1][n]), lim[n][0]), lim[n][1]) for n in motors})
    dt = nao.dt / 1000.0
    ticks = int(math.ceil(times[-1] / dt)) + int(1.0 / dt)      # plus 1 s hold on the last frame
    ext = {"max_up_z": -2, "max_side_abs": 0, "min_fwd_z": 2, "max_height": 0}
    saturated, per_key = {}, []
    next_key = 1
    for k in range(1, ticks + 1):
        t = k * dt
        cmd = {n: min_jerk(times, [q[n] for q in keyed], t) for n in motors}
        for n, m in motors.items(): m.setPosition(cmd[n])
        nao.step()
        R = nao.node.getOrientation(); z = nao.node.getPosition()[2]
        ext["max_up_z"] = max(ext["max_up_z"], R[8]); ext["max_side_abs"] = max(ext["max_side_abs"], abs(R[7]))
        ext["min_fwd_z"] = min(ext["min_fwd_z"], R[6]); ext["max_height"] = max(ext["max_height"], z)
        for n, m in motors.items():
            try: tq = abs(m.getTorqueFeedback())
            except Exception: tq = None
            if tq is not None and tmax[n] > 0 and tq >= 0.95 * tmax[n]:
                saturated[n] = saturated.get(n, 0) + 1
        if next_key < len(times) and t >= times[next_key] - 1e-9:
            err = {n: round(sensors[n].getValue() - keyed[next_key][n], 3) for n in motors}
            worst = sorted(err.items(), key=lambda kv: -abs(kv[1]))[:5]
            per_key.append({"keyframe": next_key, "t_s": round(t, 2), "worst_tracking_rad": worst,
                            "torso_up_z": round(R[8], 2), "torso_side_z": round(R[7], 2), "torso_fwd_z": round(R[6], 2),
                            "origin_z": round(z, 3)})
            next_key += 1
    steps_total = ticks
    return {"extremes": {k: round(v, 3) for k, v in ext.items()}, "keyframes": per_key,
            "torque_saturated_steps": {n: f"{c}/{steps_total}" for n, c in sorted(saturated.items(), key=lambda kv: -kv[1])},
            "final_posture": nao.measured_posture(), "max_torque_Nm": {n: tmax[n] for n in sorted(saturated)}}


def main():
    out = sys.argv[1]
    s = HumanoidSession(sim="webots", log_dir=False)
    res = {}
    for name, frames in CANDIDATES.items():
        s.load_scene("living_room")
        s.nao.set_pose(2.6, 2.9, 180.0); s.nao.step(30)              # trial setup, as in getup_back_search.py
        lie = s.robot_call("lie_down", {"experimental": True})
        if s.nao.measured_posture() != "lying_back":
            res[name] = {"error": "did not start on the back", "lie": lie}; continue
        R = s.nao.node.getOrientation()
        res[name] = {"start": {"torso_up_z": round(R[8], 2), "torso_fwd_z": round(R[6], 2), "origin_z": round(s.nao.node.getPosition()[2], 3)},
                     **run(s, frames)}
        print(name, json.dumps(res[name]["extremes"]), res[name]["final_posture"], flush=True)
        with open(out, "w", encoding="utf-8") as fh: json.dump(res, fh, indent=1, default=str)


if __name__ == "__main__":
    main()
