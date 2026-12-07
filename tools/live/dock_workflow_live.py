"""Live test of the home dock: idle -> walk home -> charge -> full -> task -> walk home again, on the Webots NAO.

  1. load_scene living_room (setup); the arm joints are read: relaxed pose after the scene loads?
  2. the home dock behaviour is switched on (idle timeout --idle-s, battery starting at --start-level %); no command is sent:
     the robot must walk to the station by itself and start charging
  3. while it charges, the chest/eye/foot/ear LED values are sampled for 5 s (they must change: breathing) and the station is
     photographed; then it waits for "full" and samples again (they must be steady)
  4. a task arrives (go_to_room kitchen): the dock must switch to undocked and the command lights must show while it walks;
     arm joints are sampled during the walk (hanging and swinging, not stretched forward)
  5. no further command: the robot must walk back to the station and charge again
Throughout, a sampler reads the robot's position every 0.1 s: a jump of more than 5 cm between samples would be a reset.

    python tools/live/dock_workflow_live.py [--idle-s 8] [--start-level 70]

Writes results_experiments/dock_workflow_<stamp>/{summary.json, *.png}.
"""
import argparse, json, math, os, sys, threading, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

ARM_JOINTS = ("LShoulderPitch", "RShoulderPitch", "LElbowRoll", "RElbowRoll")
LEDS = ("ChestBoard/Led", "Face/Led/Left", "LFoot/Led", "Ears/Led/Left")
STATION_VIEW = {"station_closeup": (4.05, 3.45, 0.62, 0, 4, 0.75)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--idle-s", type=float, default=8.0)
    ap.add_argument("--start-level", type=float, default=70.0)
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"dock_workflow_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao.screenshot import capture_supervisor
    sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
    from house_views_live import shoot
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    nao = s.nao
    def arms():
        return {n: round(nao.sup.getDevice(n).getPositionSensor().getValue(), 3) for n in ARM_JOINTS}
    def leds():
        return {n: nao.get_led(n) for n in LEDS}
    R = {"arms_after_load_scene": arms()}
    capture_supervisor(nao.sup, os.path.join(out, "01_after_load_scene.png"))

    track = {"max_jump_m": 0.0, "samples": 0, "run": True, "last": None}
    def sampler():
        while track["run"]:
            p = nao.node.getPosition()
            if track["last"] is not None:
                track["max_jump_m"] = max(track["max_jump_m"], math.hypot(p[0] - track["last"][0], p[1] - track["last"][1]))
            track["last"] = p; track["samples"] += 1
            time.sleep(0.1)
    threading.Thread(target=sampler, daemon=True).start()

    dock = s.enable_home_dock(idle_return_s=a.idle_s, start_level=a.start_level)
    def wait_for(pred, timeout, label):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if pred(): return round(time.monotonic() - t0, 1)
            time.sleep(0.5)
        raise SystemExit(f"timed out waiting for {label}: {json.dumps(dock.status())}")

    # 2. idle -> walk home -> charging
    R["first_return_wall_s"] = wait_for(lambda: dock.state == "charging", 300, "the first return and charging")
    R["docked_1"] = dock.status()
    R["arms_docked"] = arms()
    # 3. charging lights breathe
    samples = []
    for _ in range(10): samples.append(leds()); time.sleep(0.5)
    R["charging_led_samples"] = samples
    R["charging_led_distinct_chest_values"] = len({x["ChestBoard/Led"] for x in samples})
    R["station_shots_charging"] = shoot(s, out, STATION_VIEW, prefix="02_charging_")
    R["full_wall_s"] = wait_for(lambda: dock.state == "full", 900, "full charge")
    time.sleep(2.0)
    samples = []
    for _ in range(6): samples.append(leds()); time.sleep(0.5)
    R["full_led_samples"] = samples
    R["full_led_distinct_chest_values"] = len({x["ChestBoard/Led"] for x in samples})
    R["station_shots_full"] = shoot(s, out, STATION_VIEW, prefix="03_full_")
    R["battery_at_full"] = dock.status()["battery_pct"]

    # 4. a task arrives
    walk = {"run": True, "arms": [], "leds": []}
    def during():
        while walk["run"]:
            walk["arms"].append(arms()); walk["leds"].append(leds()); time.sleep(0.4)
    th = threading.Thread(target=during, daemon=True); th.start()
    t0 = time.monotonic()
    r = s.robot_call("go_to_room", {"room": "kitchen"})
    walk["run"] = False; th.join()
    R["task"] = {"status": r["status"], "message": str(r.get("message", ""))[:200], "wall_s": round(time.monotonic() - t0, 1),
                 "dock_state_after": dock.state, "battery_after": round(dock.level, 1)}
    sp = [x["LShoulderPitch"] for x in walk["arms"]] + [x["RShoulderPitch"] for x in walk["arms"]]
    R["arms_during_walk"] = {"shoulder_pitch_min": min(sp), "shoulder_pitch_max": max(sp), "samples": len(walk["arms"])}
    R["leds_during_task"] = walk["leds"][len(walk["leds"]) // 2] if walk["leds"] else None
    capture_supervisor(nao.sup, os.path.join(out, "04_after_task_in_kitchen.png"))
    R["leds_idle_after_task"] = leds()

    # 5. idle again -> walk home -> charging
    R["second_return_wall_s"] = wait_for(lambda: dock.state == "charging", 400, "the second return and charging")
    R["docked_2"] = dock.status()
    R["station_shots_back"] = shoot(s, out, STATION_VIEW, prefix="05_back_")
    track["run"] = False
    dock.stop()
    R["events"] = dock.events
    R["max_robot_jump_per_0_1s_m"] = round(track["max_jump_m"], 4)
    R["position_samples"] = track["samples"]
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(R, fh, indent=1)
    print(json.dumps({k: R[k] for k in ("first_return_wall_s", "full_wall_s", "second_return_wall_s",
                                        "charging_led_distinct_chest_values", "full_led_distinct_chest_values",
                                        "max_robot_jump_per_0_1s_m", "arms_during_walk", "task")}), "->", out, flush=True)


if __name__ == "__main__":
    main()
