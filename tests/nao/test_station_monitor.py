"""Home-station monitor rendering (fix log #101): resolution, texture sampling, glyphs and the drawn layout."""
import os, re, subprocess, sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "tools", "station_render"))
C_SRC = os.path.join(ROOT, "webots", "controllers", "orbit_station", "orbit_station.c")

from orbit_ros.nao import house
import make_station_font


def test_display_is_drawn_one_to_one_at_the_font_scale():
    # the 768 x 480 layout is drawn at SCALE device pixels per layout pixel: the Display has exactly that many pixels,
    # so nothing is resampled (the old 768 -> 512 reduction by 1.5 smeared every glyph stem)
    assert house.STATION_DISPLAY_PX == (768 * make_station_font.SCALE, 480 * make_station_font.SCALE)
    assert make_station_font.SCALE >= 2
    assert house.STATION_MONITOR_SIZE == (0.40, 0.25)                 # the physical screen is unchanged
    src = open(C_SRC, encoding="utf-8").read()
    assert re.search(r"#define W 768\b", src) and re.search(r"#define H 480\b", src)
    assert "#define SC STF_SCALE" in src
    assert "reduce(" not in src                                      # no resampling step left


def test_screen_texture_is_filtered_and_mipmapped():
    world = house.world_text((0, 0, 10), (0, 0, 1, 0), house.NAO_WORLD_START)
    line = next(l for l in world.splitlines() if '"station display"' in l)
    assert f"width {house.STATION_DISPLAY_PX[0]} height {house.STATION_DISPLAY_PX[1]}" in line
    assert "filtering 0" not in line                                 # nearest texel, no mipmaps: blocky and shimmering
    assert line.count(f"filtering {house.STATION_TEXTURE_FILTERING}") == 2 and house.STATION_TEXTURE_FILTERING >= 4


def test_font_header_matches_its_generator():
    r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "make_station_font.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_no_text_size_below_fifteen_layout_pixels_and_no_glow():
    src = open(C_SRC, encoding="utf-8").read()
    sizes = [int(m) for m in re.findall(r"\bfont\((\d+),", src)]
    sizes += [int(b) for _, b in re.findall(r"\bfit1?\([^;]*?,\s*(\d+),\s*(\d+),\s*[01],", src)]
    assert sizes and min(sizes) >= 15, sorted(set(sizes))
    assert "glow(" not in src
    assert min(px for _, px, _ in make_station_font.SIZES) >= 13


def test_secondary_text_colours_have_strong_contrast_on_the_cards():
    src = open(C_SRC, encoding="utf-8").read()
    col = {k: int(v, 16) for k, v in re.findall(r"#define (C_\w+) 0x([0-9A-Fa-f]{6})", src)}

    def lum(h):
        c = [((h >> s) & 255) / 255 for s in (16, 8, 0)]
        c = [v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in c]
        return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]

    def ratio(a, b):
        x, y = sorted((lum(a), lum(b)), reverse=True)
        return (x + 0.05) / (y + 0.05)

    for name, need in (("C_TEXT", 12), ("C_SUB", 7), ("C_LABEL", 7), ("C_DIM", 4.5)):
        assert ratio(col[name], col["C_CARD"]) >= need, name
        assert ratio(col[name], col["C_BG"]) >= need, name


def test_every_screen_renders_without_clipped_or_overlapping_text(tmp_path):
    import check_station
    if check_station.gcc() is None:
        pytest.skip("gcc (Webots msys64) not available")
    if not os.path.isdir(os.path.join(check_station.WEBOTS, "include", "controller", "c")):
        pytest.skip("Webots controller headers not available (Webots not installed)")
    size, screens = check_station.parse(check_station.build_and_render(str(tmp_path)))
    assert size == house.STATION_DISPLAY_PX
    assert len(screens) >= 18 and all(s["ink"] for s in screens.values())
    assert check_station.check(size, screens) == []


def test_the_checker_finds_text_touching_a_card_edge():
    import check_station
    size = (1536, 960)
    screens = {0: {"ink": [(100, 100, 300, 140, "inside"), (100, 650, 300, 662, "at the edge")],
                   "cards": [(48, 50, 1488, 664)]},
               1: {"ink": [(100, 100, 300, 140, "a"), (250, 120, 400, 150, "b")], "cards": []}}
    problems = check_station.check(size, screens)
    assert [(p["screen"], p["problem"]) for p in problems] == [(0, "crosses or touches a card edge"),
                                                               (1, "strings overlap")]
