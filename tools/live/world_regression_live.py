"""Live check that the house world still works after a world-file change (6 Dec 2026: `solid` removed from IndexedFaceSet,
quadratic fill-light attenuation). Runs through the real MCP dispatch against the Webots named by WEBOTS_CONTROLLER_URL.

  1. every node the generator writes is in the loaded world (all DEF lights, the frying pan, the dock ring segments, the
     four tables and their boxes), with the light settings of the world file;
  2. the NAO: load_scene, go_to_room kitchen and back, a red-box transfer table 1 -> 3 and its return, upright throughout;
  3. screenshots of the frying pan and the dock (the two places whose IndexedFaceSets changed) and the robot.

    python tools/live/world_regression_live.py     -> results_experiments/world_regression_<stamp>/summary.json
"""
import json, os, re, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

OUT = os.path.join(ROOT, "results_experiments", "world_regression_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
checks, log = [], []


def say(*a):
    line = time.strftime("%H:%M:%S ") + " ".join(str(x) for x in a); print(line, flush=True); log.append(line)


def check(name, ok, **info):
    checks.append({"check": name, "passed": bool(ok), **info}); say(("PASS " if ok else "FAIL ") + name, json.dumps(info, default=str)[:300])


s = HumanoidSession(sim="webots"); srv = HumanoidMcpServer(s, "worldreg")


def call(name, args=None):
    r = srv.call_tool(name, args or {}); return r[0] if isinstance(r, tuple) else r


def shot(label):
    r = call("capture_evidence", {"label": label, "experiment_id": os.path.basename(OUT)})
    return (((r.get("data") or {}).get("screenshot") or {}) if isinstance(r, dict) else {}).get("screenshot")


try:
    sup = s.nao.sup
    world = open(os.path.join(ROOT, "webots", "worlds", "orbit_house.wbt"), encoding="utf-8").read()
    defs = sorted(set(re.findall(r"DEF (\w+) ", world)))
    missing = [d for d in defs if sup.getFromDef(d) is None]
    check("every DEF node of the world file is loaded", not missing, defs=len(defs), missing=missing)
    fills = []
    for k in range(len(house.FILL_LIGHTS)):
        n = sup.getFromDef(f"FILL_LIGHT_{k}")
        fills.append([round(v, 4) for v in n.getField("attenuation").getSFVec3f()] + [n.getField("intensity").getSFFloat()])
    check("fill lights loaded with quadratic attenuation and their intensity",
          all(f[0] == 0 and f[1] == 0 and abs(f[2] - house.FILL_LIGHTS[i][3]) < 1e-6 and abs(f[3] - house.FILL_LIGHTS[i][2]) < 1e-6
              for i, f in enumerate(fills)), fills=fills)
    root = sup.getRoot().getField("children")
    names = [root.getMFNode(i).getField("name").getSFString() for i in range(root.getCount())
             if root.getMFNode(i).getField("name") is not None]
    pans = [n for n in names if n.startswith("frying_pan")]
    check("frying pan present", bool(pans), names=pans)

    r = call("load_scene", {"scene": "living_room"}); say("load_scene", r.get("status"))
    shots = {"start": shot("worldreg_start")}
    r = call("go_to_room", {"room": "kitchen"})
    p = s.nao.pose()
    check("go_to_room kitchen", r.get("status") == "ok" and house.room_of(p[0], p[1]) == "kitchen" and not p[3],
          status=r.get("status"), pose=[round(v, 3) for v in p[:3]])
    shots["kitchen"] = shot("worldreg_kitchen_pan")
    r = call("transfer_chocolate_box", {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True})
    p = s.nao.pose()
    check("transfer red box table 1 -> 3", r.get("status") == "ok" and not p[3], status=r.get("status"),
          detail=str(r.get("detail") or r.get("message") or "")[:200])
    shots["transfer"] = shot("worldreg_transfer_done")
    r = call("return_chocolate_box", {"colour": "red", "experimental": True})
    p = s.nao.pose()
    check("return red box", r.get("status") == "ok" and not p[3], status=r.get("status"),
          detail=str(r.get("detail") or r.get("message") or "")[:200])
    r = call("go_to_room", {"room": "living_room"})
    p = s.nao.pose()
    check("back to the living room, upright", r.get("status") == "ok" and not p[3], pose=[round(v, 3) for v in p[:3]])
    shots["back"] = shot("worldreg_back_living_room")
finally:
    passed = sum(c["passed"] for c in checks)
    json.dump({"checks": checks, "passed": passed, "total": len(checks), "screenshots": locals().get("shots"), "log": log},
              open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    say(f"RESULT: {passed}/{len(checks)} checks passed | {OUT}")
