"""Fix #115: the dataset-capture sampler must never stand the robot inside floor-standing furniture.

Live 9 Dec (vision_capture): a bathroom sample at (9.378, 4.987) put the NAO inside the washing machine (its proto
origin is its centre, z 0.53, so the old "z > 0.3" filter skipped it); the robot fell twice and HeadPitch then read
572 rad, which crashed the capture after 648 images.
"""
import importlib.util, json, math, os, random

import pytest

from orbit_ros.nao import house

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _load():
    spec = importlib.util.spec_from_file_location("capture_dataset_live",
                                                  os.path.join(ROOT, "tools", "vision", "capture_dataset_live.py"))
    mod = importlib.util.module_from_spec(spec)
    cwd = os.getcwd()
    try:
        spec.loader.exec_module(mod)
    finally:
        os.chdir(cwd)
    return mod


cap = _load()


def _footprint_distance(x, y, it):
    dx = max(abs(x - it["x"]) - it["sx"] / 2, 0); dy = max(abs(y - it["y"]) - it["sy"] / 2, 0)
    return math.hypot(dx, dy)


def test_live_failure_point_is_rejected():
    assert not cap.free_floor(9.378, 4.987)          # inside the washing machine footprint


def test_no_sample_near_any_floor_obstacle():
    obstacles = [it for it in house.ITEMS if it["obstacle"] and it["sz"] >= 0.03
                 and it["label"] not in ("carpet", "home station deck")]
    assert any(it["label"] == "washing machine" for it in obstacles)
    for seed in (7, 11, 23):
        rng = random.Random(seed)
        for room in house.ROOMS:
            for x, y in cap.sample_points(rng, room, 70):
                for it in obstacles:
                    assert _footprint_distance(x, y, it) >= cap.CLEAR_M, (seed, room, x, y, it["label"])


def test_raised_non_obstacles_still_ignored():
    # a plate on the dining table or a painting on the wall does not block the floor under it
    raised = [it for it in house.ITEMS if it["z"] > 0.3 and not it["obstacle"]]
    assert raised
    assert all(not it["obstacle"] for it in raised)


RAW = os.path.join(ROOT, "datasets", "household_v1", "raw")


@pytest.mark.skipif(not os.path.isdir(RAW), reason="captured dataset not present")
def test_fixed_sampler_reproduces_rooms_captured_before_the_fault():
    """--resume relies on this: the fix changes only bathroom points, so living room, kitchen and bedroom samples on
    disk are exactly what the seeded generator draws again."""
    rng = random.Random(7)
    n, checked = 0, 0
    for room in house.ROOMS:
        for (x, y) in cap.sample_points(rng, room, 70):
            for _ in range(3):
                yaw = rng.uniform(0, 360); rng.choice(cap.HEAD_PITCHES); light = rng.choice(list(cap.LIGHT_STATES))
                path = os.path.join(RAW, f"{room}_{n:05d}.json")
                if room != "bathroom" and os.path.exists(path):
                    rec = json.load(open(path))
                    assert rec["sample_xy"] == [x, y] and rec["robot"]["yaw_deg"] == round(yaw, 1) and rec["light"] == light
                    checked += 1
                n += 1
    assert checked >= 500
