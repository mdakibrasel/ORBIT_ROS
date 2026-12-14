"""Compose the per-room live coverage maps into one figure: each room cropped from its own run's map.

    python tools/live/coverage_figure.py OUT.png living_room=<dir> kitchen=<dir> bedroom=<dir> bathroom=<dir>

Each <dir> is a results_experiments/coverage_* folder holding <room>_map.png (drawn by coverage_benchmark.draw_map at 60 px/m
with a 24 px title band). Only the pixels are cropped and labelled; nothing is recoloured. The coverage figure under each
room is read from that run's results.json.
"""
import json, os, sys
from PIL import Image, ImageDraw
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from orbit_ros.nao import house

K, TOP, MARGIN = 60, 24, 0.04         # px per metre, title band, margin around the room (m)
H = 8.0                               # house depth (m)


def crop(room, folder):
    im = Image.open(os.path.join(folder, f"{room}_map.png")).convert("RGB")
    x0, y0, x1, y1 = house.ROOMS[room][1]
    box = (int((x0 - MARGIN) * K), int((H - y1 - MARGIN) * K) + TOP, int((x1 + MARGIN) * K), int((H - y0 + MARGIN) * K) + TOP)
    box = (max(0, box[0]), max(TOP, box[1]), min(im.width, box[2]), min(im.height, box[3]))
    r = json.load(open(os.path.join(folder, "results.json")))["rooms"][room]["this_room"]
    return im.crop(box), f"{room.replace('_', ' ')}: {100 * r['coverage']:.1f}% ({r['cleaned_cells']}/{r['reachable_cells']} cells)"


def main():
    out, pairs = sys.argv[1], dict(a.split("=", 1) for a in sys.argv[2:])
    tiles = [crop(room, folder) for room, folder in pairs.items()]
    w = max(t.width for t, _ in tiles); h = max(t.height for t, _ in tiles) + 22
    cols = 2; rows = (len(tiles) + 1) // 2
    sheet = Image.new("RGB", (cols * w + 10, rows * h), "white"); d = ImageDraw.Draw(sheet)
    for i, (t, label) in enumerate(tiles):
        x, y = (i % cols) * (w + 10), (i // cols) * h
        sheet.paste(t, (x, y)); d.text((x + 4, y + t.height + 4), label, fill="black")
    sheet.save(out); print(out)


if __name__ == "__main__":
    main()
