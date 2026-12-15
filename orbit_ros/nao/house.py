"""ORBIT house (v0.16): a furnished one-floor home for the NAO humanoid, one definition used three ways:

* `tools/make_house_world.py` writes the Webots world `webots/worlds/orbit_house.wbt` from it (walls, floors and furniture);
* the humanoid session uses it as the robot's map (the safety guard and the path planner);
* the FakeNao test backend uses it for contacts.

Layout (metres, x to the right, y up, house [0, 10] x [0, 8]):

    y=8 +------------------------+-------------+
        |  kitchen + dining      |  bathroom   |
        |  fridge, counter,      |  bath, WC,  |
        |  dining table, chairs  |  washbasin  |
    4.5 +---------------+-door-+-------------+     (x=6 wall: doors at y 1.4-2.6 and 5.9-7.1; 1.2 m doorways)
        |  living room           |  bedroom    |
        |  TV, coffee table,     |  bed, desk, |
        |  sofa, armchair        |  wardrobe   |
    y=0 +------------------------+-------------+
        x=0                     x=6          x=10

Everything is built from Webots R2027a's own object library where it has the object (checked against the R2027a sources and the
"complete_apartment" sample world that ships with Webots): Sofa, Armchair, Table, Chair, OfficeChair, Desk, Bed, Fridge, Sink,
HotPlate, Cookware, Plate, FruitBowl, Apple, Orange, Television, Laptop, PottedTree, BunchOfSunFlowers, FloorLight, CeilingLight,
LandscapePainting, Clock, Bathtube, Toilet, BathroomSink, WashingMachine, RubberDuck, Wall and Window, with the Parquetry,
PorcelainChevronTiles, CementTiles, CarpetFibers and PaintedWood materials. Simple boxes only where Webots has no ready object (TV
stand, bookshelf, wardrobe, kitchen counter, stove, washbasin cabinet). Walls are 2.4 m high like a real house; there is no ceiling, so you
can look in from above. Every item has a footprint box used by the guard and the planner.
"""
from __future__ import annotations
import heapq, math

W, H = 10.0, 8.0
WALL_T, WALL_H = 0.12, 2.4
# wall segments (x1, y1, x2, y2), axis-aligned; doorways are the gaps
WALLS = [(0, 0, 10, 0), (0, 8, 10, 8), (0, 0, 0, 8), (10, 0, 10, 8),
         (0, 4.5, 4.4, 4.5), (5.6, 4.5, 6, 4.5), (6, 4.5, 10, 4.5),          # living | kitchen, door x 4.4-5.6
         (6, 0, 6, 1.4), (6, 2.6, 6, 5.9), (6, 7.1, 6, 8)]                     # x=6: doors y 1.4-2.6 (bedroom) and 5.9-7.1 (bathroom)
# windows in the outside walls: (x1, y1, x2, y2) on a wall line, sill height, window height (metres)
WINDOWS = [(4.0, 0, 5.4, 0, 0.8, 1.4),        # living room, south
           (0, 4.65, 0, 5.85, 0.8, 1.4),      # kitchen, west (between the living-room wall and the clock)
           (1.8, 8, 3.2, 8, 1.05, 1.0),       # kitchen, above the counter
           (8.0, 0, 9.4, 0, 0.8, 1.4),        # bedroom, south
           (10, 5.9, 10, 6.7, 1.4, 0.7)]      # bathroom, high
# the main entrance in the outside walls: (x1, y1, x2, y2) on a wall line, door height (metres). It opens into the living
# room through its west wall, where that room's west window used to be (the window moved to the kitchen's west wall):
# clear of the potted plant (y < 0.75) and the bookshelf (y > 2.9), with the open floor up to the sofa and the rug in
# front of it. The door stays closed: the robot never leaves the house, so for the guard and the planner this wall line is
# still a solid wall (WALLS keeps it); only the world draws the opening with the door in it.
DOORS = [(0, 1.35, 0, 2.25, 2.05)]
TEXTURE_ROOT = "../protos/textures"

def _orbit_material(color=None, base=None, roughness=None, normal=None, occlusion=None, scale=None,
                    surface_roughness=None):
    fields = []
    if color is not None: fields.append(f"colorOverride {' '.join(map(str, color))}")
    if surface_roughness is not None: fields.append(f"roughness {surface_roughness:g}")
    for field, texture in (("baseColorTexture", base), ("roughnessTexture", roughness),
                           ("normalTexture", normal), ("occlusionTexture", occlusion)):
        if texture: fields.append(f'{field} ["{TEXTURE_ROOT}/{texture}"]')
    if scale: fields.append(f"textureTransform TextureTransform {{ scale {scale[0]} {scale[1]} }}")
    return f"OrbitPBRMaterial {{ {' '.join(fields)} }}"

AP = {   # Webots appearance nodes used here
    "parquet_light": _orbit_material(base="parquetry/light_strip_parquetry_base_color.jpg",
                                     normal="parquetry/light_strip_parquetry_normal.jpg", scale=(6, 4.5),
                                     surface_roughness=0.68),
    "parquet_dark": _orbit_material(base="parquetry/dark_strip_parquetry_base_color.jpg",
                                    normal="parquetry/dark_strip_parquetry_normal.jpg",
                                    occlusion="parquetry/dark_strip_parquetry_occlusion.jpg", scale=(4, 4.5),
                                    surface_roughness=0.68),
    "kitchen_tiles": _orbit_material(base="porcelain_chevron/porcelain_chevron_tiles_base_color.jpg",
                                     roughness="porcelain_chevron/porcelain_chevron_tiles_roughness.jpg",
                                     normal="porcelain_chevron/porcelain_chevron_tiles_normal.jpg",
                                     occlusion="porcelain_chevron/porcelain_chevron_tiles_occlusion.jpg", scale=(6, 3.5),
                                     surface_roughness=0.58),
    "bath_tiles": _orbit_material(base="cement_tiles/cement_tiles_base_color.jpg",
                                  roughness="cement_tiles/cement_tiles_roughness.jpg",
                                  normal="cement_tiles/cement_tiles_normal.jpg",
                                  occlusion="cement_tiles/cement_tiles_occlusion.jpg", scale=(4, 3.5),
                                  surface_roughness=0.68),
    "carpet": _orbit_material(color=(0.75, 0.3, 0.3), base="carpet/carpet_wooly_base_color.jpg",
                              normal="carpet/carpet_wooly_normal.jpg", occlusion="carpet/carpet_wooly_occlusion.jpg",
                              scale=(4, 3), surface_roughness=0.95),
    "dark_wood": _orbit_material(color=(0.25, 0.2, 0.18), roughness="painted_wood/painted_wood_roughness.jpg",
                                 normal="painted_wood/painted_wood_normal.jpg",
                                 occlusion="painted_wood/painted_wood_occlusion.jpg", surface_roughness=0.72),
    "light_wood": _orbit_material(color=(0.82, 0.7, 0.52), roughness="painted_wood/painted_wood_roughness.jpg",
                                  normal="painted_wood/painted_wood_normal.jpg",
                                  occlusion="painted_wood/painted_wood_occlusion.jpg", surface_roughness=0.72),
    "white": _orbit_material(color=(0.93, 0.93, 0.91), roughness="painted_wood/painted_wood_roughness.jpg",
                             normal="painted_wood/painted_wood_normal.jpg",
                             occlusion="painted_wood/painted_wood_occlusion.jpg", surface_roughness=0.58),
    # the entrance door: stained oak leaf, slightly lighter raised panels, white painted frame like the window frames
    "door_wood": _orbit_material(color=(0.43, 0.27, 0.15), roughness="painted_wood/painted_wood_roughness.jpg",
                                 normal="painted_wood/painted_wood_normal.jpg",
                                 occlusion="painted_wood/painted_wood_occlusion.jpg", scale=(1, 3), surface_roughness=0.62),
    "door_panel": _orbit_material(color=(0.5, 0.32, 0.18), roughness="painted_wood/painted_wood_roughness.jpg",
                                  normal="painted_wood/painted_wood_normal.jpg", scale=(1, 2), surface_roughness=0.6),
    "led_warm": "PBRAppearance { baseColor 1 0.9 0.75 emissiveColor 1 0.8 0.55 emissiveIntensity 1.3 roughness 0.5 metalness 0 }",
    # home station platform: satin graphite plate and brushed-aluminium trim (the RGB light comes from the inlaid LEDs)
    "station_graphite": "PBRAppearance { baseColor 0.055 0.06 0.07 roughness 0.3 metalness 0.5 }",
    "station_trim": "PBRAppearance { baseColor 0.6 0.63 0.67 roughness 0.26 metalness 0.9 }",
    "led_teal": "PBRAppearance { baseColor 0.2 0.55 0.6 emissiveColor 0.15 0.6 0.65 emissiveIntensity 0.8 roughness 0.5 metalness 0 }",
    "stone": _orbit_material(color=(0.62, 0.6, 0.57), base="cement_tiles/cement_tiles_base_color.jpg",
                             normal="cement_tiles/cement_tiles_normal.jpg", scale=(1, 2), surface_roughness=0.9),
}

ROOMS = {   # name: (start / target point x, y, yaw for a start), floor rectangle, floor appearance
    "living_room": ((5.45, 3.45, 180), (0, 0, 6, 4.5), "parquet_light"),
    "kitchen": ((3.9, 5.8, 180), (0, 4.5, 6, 8), "kitchen_tiles"),
    "bedroom": ((7.0, 2.9, 0), (6, 0, 10, 4.5), "parquet_dark"),
    "bathroom": ((7.2, 5.6, 90), (6, 4.5, 10, 8), "bath_tiles"),
}
LIGHTS = [  # ceiling lights (x, y, colour, intensity): one warm, shadow-casting light per room
    (3.0, 2.3, "1 0.94 0.86", 7.0), (3.0, 6.25, "1 0.94 0.86", 7.0),
    (8.0, 2.3, "1 0.94 0.86", 12.5), (8.0, 6.25, "1 0.94 0.86", 9.0)]
# Shadowless warm fill lights just under the ceiling. (x, y, intensity, quadratic attenuation k: the light falls off as
# intensity / (k d^2), the only falloff Webots accepts without a warning). Until 6 Dec 2026 they used a linear falloff
# (attenuation 0 0.6 0) so that a single centre light did not leave the far ends of the 6 m rooms at a third of the light
# under it. k keeps that look: k = 0.6 / (geometric mean of the distances from the light to its room's floor and walls),
# the least-squares fit of log(intensity / (k d^2)) to log(intensity / (0.6 d)) over those surfaces (fix log #68).
# Only the ceiling lights (and the floor lamp) cast shadows, so furniture shadows stay single and crisp.
# A fill closer than about 1.2 m to a wall lit the upper wall next to it about twice as strongly as the floor (a bright
# patch high on the wall: the bedroom's east wall and the living room's west wall), so the fills keep 1.7 m from the
# walls: two per long room (living room, kitchen), 1.25 m to each side of the ceiling light.
# The bedroom and the bathroom have no fill (6 Dec 2026, fix log #72): those rooms are too small for a fill 1.7 m from
# every wall anywhere but in their middle, and there it hung 0.35 m above the ceiling light's bulb. Shadowless light from
# almost the same point as the shadow-casting light filled in exactly the ceiling light's shadows (bedroom shadow depth
# 0.19, bathroom no measurable cast shadow at all) and overexposed the bulb into a blurred glow. Their ceiling lights are
# stronger instead (12.5 and 9.0), which keeps the rooms' brightness within about 6 % (tools/live/shadow_probe_live.py,
# results_experiments/shadow_probe_*).
FILL_LIGHTS = [(1.75, 2.25, 1.4, 0.185), (4.25, 2.25, 1.4, 0.185), (1.75, 6.25, 1.4, 0.199), (4.25, 6.25, 1.4, 0.199)]
FILL_COLOUR = "1 0.93 0.84"

def _i(label, x, y, sx, sy, sz, proto=None, rot=0, color=(0.7, 0.7, 0.7), parts=None, obstacle=True, z=0.0, fields="", mass=None):
    return {"label": label, "x": x, "y": y, "sx": sx, "sy": sy, "sz": sz, "proto": proto, "rot": rot, "color": color,
            "parts": parts, "obstacle": obstacle, "z": z, "fields": fields, "mass": mass}

# x, y: where the item stands (for a PROTO its origin); sx, sy: footprint after rotation, used by the guard and the planner.
# parts: (dx, dy, dz_bottom, sx, sy, sz, colour or AP key) relative to the item centre, for items built from boxes.
# Webots objects face +x before rotation (Sofa, Armchair, Chair, Fridge, Television, Toilet: back at -x); rot turns them (degrees).
ITEMS = [
    # living room
    _i("sofa", 2.8, 0.6, 1.8, 1.0, 0.8, proto="Sofa", rot=90, fields="color 0.55 0.6 0.7"),
    _i("armchair", 4.25, 1.75, 1.0, 1.1, 0.8, proto="Armchair", rot=180, fields="color 0.55 0.6 0.7"),
    _i("coffee table", 2.8, 1.75, 1.0, 0.6, 0.4, proto="Table", fields="size 1 0.6 0.4"),
    _i("TV remote", 2.8, 1.75, 0.18, 0.07, 0.03,
       parts=[(0, 0, 0.4, 0.18, 0.07, 0.025, (0.12, 0.12, 0.13)),
              (0, 0, 0.426, 0.045, 0.025, 0.008, (0.75, 0.16, 0.12))], obstacle=False, mass=0.06),
    _i("carpet", 2.8, 1.9, 2.2, 1.6, 0.004, parts=[(0, 0, 0, 2.2, 1.6, 0.004, "carpet")], obstacle=False),
    _i("TV stand", 2.8, 4.15, 1.2, 0.45, 0.5, parts=[(0, 0, 0, 1.2, 0.45, 0.5, "dark_wood"), (-0.3, -0.226, 0.08, 0.5, 0.005, 0.3, (0.15, 0.12, 0.1)),
                                                     (0.3, -0.226, 0.08, 0.5, 0.005, 0.3, (0.15, 0.12, 0.1))]),
    # webots/controllers/orbit_television: the stock clip at 512x256, one frame per 160 ms (sharp, no flicker)
    _i("television", 2.8, 4.2, 1.0, 0.1, 0.6, proto="Television", rot=-90, z=0.8, obstacle=False,
       fields='controller "orbit_television" displayWidth 512 displayHeight 256'),
    _i("potted plant", 0.45, 0.45, 0.6, 0.6, 1.3, proto="PottedTree"),
    # The lamp's bulb 0.34 m from the wall at 1.5 m high lit the wall behind it about ten times as strongly as the floor (a
    # burnt-out white halo). 0.55 m from the wall at a reading-lamp strength it leaves a soft warm glow.
    _i("floor lamp", 1.45, 0.6, 0.4, 0.4, 1.7, proto="FloorLight",
       fields="pointLightColor 1 0.94 0.86 pointLightIntensity 0.5 pointLightRadius 4 pointLightCastShadows TRUE"),
    _i("sunflowers", 0.35, 4.15, 0.35, 0.35, 1.0, proto="BunchOfSunFlowers"),
    _i("bookshelf", 0.25, 3.3, 0.35, 0.8, 1.1, parts=[(0, 0, 0, 0.35, 0.8, 1.1, "light_wood"),
                                                     (0.02, -0.2, 0.75, 0.3, 0.3, 0.25, (0.7, 0.15, 0.15)), (0.02, 0.2, 0.4, 0.3, 0.3, 0.25, (0.15, 0.3, 0.7)),
                                                     (0.02, 0.15, 0.08, 0.3, 0.4, 0.25, (0.2, 0.5, 0.3))]),
    _i("painting", 0.09, 3.3, 0.05, 1.5, 1.0, proto="LandscapePainting", z=1.25, obstacle=False),
    # kitchen and dining
    _i("fridge", 0.42, 7.57, 0.75, 0.75, 1.8, proto="Fridge", rot=-90),
    _i("kitchen counter", 2.6, 7.65, 2.6, 0.6, 0.9, parts=[(0, 0, 0, 2.6, 0.6, 0.86, "white"), (0, 0, 0.86, 2.6, 0.62, 0.04, (0.22, 0.22, 0.24))]),
    _i("sink", 2.2, 7.65, 0.6, 0.45, 0.05, proto="Sink", rot=-90, z=0.9, obstacle=False),
    _i("stove", 4.3, 7.65, 0.6, 0.6, 0.9, parts=[(0, 0, 0, 0.6, 0.6, 0.88, (0.15, 0.15, 0.15)), (0, -0.301, 0.15, 0.5, 0.005, 0.45, (0.05, 0.05, 0.06))]),
    _i("hot plate", 4.3, 7.65, 0.55, 0.55, 0.03, proto="HotPlate", rot=-90, z=0.92, obstacle=False),
    _i("frying pan", 4.21, 7.61, 0.26, 0.26, 0.05, proto="FryingPan", rot=200, z=0.953, obstacle=False),   # on the back-left burner, handle to the left; modelled in _frying_pan
    _i("dining table", 2.2, 5.9, 1.2, 0.8, 0.74, proto="Table", fields="size 1.2 0.8 0.74"),
    _i("chair", 1.35, 5.9, 0.5, 0.5, 0.95, proto="Chair", rot=0, fields="color 0.6 0.45 0.3"),
    _i("chair", 3.05, 5.9, 0.5, 0.5, 0.95, proto="Chair", rot=180, fields="color 0.6 0.45 0.3"),
    _i("fruit bowl", 2.2, 5.9, 0.3, 0.3, 0.1, proto="FruitBowl", z=0.74, obstacle=False),
    _i("apple", 2.16, 5.88, 0.08, 0.08, 0.08, proto="Apple", z=0.8, obstacle=False),
    _i("orange", 2.25, 5.93, 0.08, 0.08, 0.08, proto="Orange", z=0.8, obstacle=False),
    _i("plate", 1.8, 5.9, 0.22, 0.22, 0.01, proto="Plate", z=0.75, obstacle=False),
    _i("plate", 2.6, 5.9, 0.22, 0.22, 0.01, proto="Plate", z=0.75, obstacle=False),
    _i("clock", 0.08, 6.1, 0.05, 0.33, 0.33, proto="Clock", z=1.8, obstacle=False),
    # bedroom
    _i("bed", 8.88, 1.3, 2.12, 1.75, 0.9, proto="Bed", rot=180),
    _i("wardrobe", 9.65, 3.6, 0.6, 1.4, 1.8, parts=[(0, 0, 0, 0.6, 1.4, 1.8, "light_wood"), (-0.301, 0, 0.05, 0.005, 0.01, 1.7, (0.3, 0.25, 0.2)),
                                                    (-0.305, -0.08, 0.95, 0.01, 0.03, 0.2, (0.6, 0.6, 0.62)), (-0.305, 0.08, 0.95, 0.01, 0.03, 0.2, (0.6, 0.6, 0.62))]),
    _i("desk", 6.8, 0.43, 1.2, 0.7, 0.72, proto="Desk", rot=90),
    _i("desk chair", 6.8, 1.12, 0.6, 0.6, 1.0, proto="OfficeChair", rot=-90, fields="enablePhysics FALSE"),
    _i("laptop", 6.8, 0.4, 0.35, 0.25, 0.25, proto="Laptop", rot=90, z=0.72, obstacle=False),
    _i("potted plant", 6.4, 4.1, 0.6, 0.6, 1.3, proto="PottedTree"),
    _i("painting", 9.91, 1.3, 0.05, 1.5, 1.0, proto="LandscapePainting", rot=180, z=1.35, obstacle=False),
    # bathroom
    _i("bathtub", 8.98, 7.47, 1.9, 0.93, 0.6, proto="Bathtube", rot=90),
    _i("rubber duck", 8.7, 7.45, 0.1, 0.1, 0.1, proto="RubberDuck", z=0.25, obstacle=False),
    _i("toilet", 6.5, 7.51, 0.58, 0.86, 0.8, proto="Toilet", rot=-90),
    _i("washbasin", 7.6, 7.72, 0.7, 0.45, 0.9, parts=[(0, 0, 0, 0.7, 0.45, 0.8, "white")]),
    _i("bathroom sink", 7.6, 7.94, 0.7, 0.35, 0.2, proto="BathroomSink", rot=-90, z=0.8, obstacle=False),
    _i("washing machine", 9.55, 4.95, 0.73, 0.77, 1.05, proto="WashingMachine", z=0.53),
]

# Four low, narrow chocolate tables (0.85 m long, 0.16 m deep), one per room, each standing with its back edge flush against a wall
# (like the kitchen counter and the wardrobe) and its front facing the open room, so the NAO walks straight up to it and reaches forward.
# Table frame: local +x runs along the table (the number badge is at the -x end), local -y is the front. TABLE_FACING gives the world
# direction of the front (degrees); the table's rotation is TABLE_FACING + 90.
TABLE_WIDTH, TABLE_DEPTH = 0.85, 0.16
TABLE_BOX_SLOTS = (-0.27, -0.18, -0.09, 0.0, 0.09, 0.18, 0.27, 0.36)
CHOCOLATE_BOX_SIZE = (0.025, 0.025)    # along the table, across the table: the NAO hand encloses only ~2-3 cm between thumb and curled fingers
_FLUSH = WALL_T / 2 + TABLE_DEPTH / 2        # wall line to table centre: back edge exactly on the wall face, no gap, no overlap
TABLES = ((1, "living_room", 1.35, 4.5 - _FLUSH),      # living room, against the north wall beside the TV stand
          (2, "bathroom", 10.0 - _FLUSH, 6.17),        # bathroom, against the east wall between the washing machine and the bath
          (3, "kitchen", 3.45, 4.5 + _FLUSH),          # kitchen, against the south wall, clear of the dining set and the doorway
          (4, "bedroom", 8.0, 4.5 - _FLUSH))           # bedroom, against the north wall between the potted tree and the wardrobe
TABLE_FACING = {1: -90, 2: 180, 3: 90, 4: -90}


def table_rot(number):
    return ((TABLE_FACING[number] + 90 + 180) % 360) - 180


def table_axes(item):
    """(along, front) unit vectors of a table item in world coordinates."""
    r = math.radians(item["rot"])
    return (math.cos(r), math.sin(r)), (math.sin(r), -math.cos(r))


def table_slot_xy(item, offset):
    (ax, ay), _ = table_axes(item)
    return item["x"] + offset * ax, item["y"] + offset * ay


def aligned_size(sx, sy, rot):
    """World footprint of a local sx by sy box turned by rot degrees (tables only use multiples of 90)."""
    return (sy, sx) if round(rot) % 180 == 90 else (sx, sy)


def box_world_size(table_item):
    """World footprint of a chocolate box lying along the given table."""
    return aligned_size(*CHOCOLATE_BOX_SIZE, table_item["rot"])
# Every table holds the same row, in this order from the numbered end: red, blue, green, orange, purple, yellow.
CHOCOLATE_COLOURS = {"red": (0.85, 0.08, 0.08), "blue": (0.10, 0.25, 0.90), "green": (0.08, 0.62, 0.18),
                     "orange": (0.98, 0.50, 0.08), "purple": (0.55, 0.15, 0.72), "yellow": (0.97, 0.85, 0.08)}
TABLE_SURFACE_Z = 0.36
CHOCOLATE_BOX_HEIGHT = 0.03
CHOCOLATE_BOX_CENTER_Z = TABLE_SURFACE_Z + CHOCOLATE_BOX_HEIGHT / 2
# Legs: the back pair at the wall, the front pair set 0.07 m behind the front edge so the NAO's toes fit under the top when it stands
# close enough to reach the box row (the tables collide as a top and four legs, not as a solid block).
TABLE_LEG_DY = (TABLE_DEPTH / 2 - 0.03, -TABLE_DEPTH / 2 + 0.07)
CHOCOLATE_BOXES = []        # one record per box: colour, table number, room and world position
for _num, _room, _tx, _ty in TABLES:
    _rot_deg = table_rot(_num)
    ITEMS.append(_i(f"table {_num}", _tx, _ty, *aligned_size(TABLE_WIDTH, TABLE_DEPTH, _rot_deg), TABLE_SURFACE_Z, rot=_rot_deg,
                    parts=[(0, 0, 0.33, TABLE_WIDTH, TABLE_DEPTH, 0.03, (0.60, 0.42, 0.25)),
                           *((dx, dy, 0, 0.035, 0.035, 0.33, (0.40, 0.27, 0.15))
                             for dx in (-TABLE_WIDTH / 2 + 0.03, TABLE_WIDTH / 2 - 0.03)
                             for dy in TABLE_LEG_DY)]))
    _table = ITEMS[-1]
    _bsx, _bsy = CHOCOLATE_BOX_SIZE
    _colours = list(CHOCOLATE_COLOURS)                     # the same order on every table
    for _k, _colour in enumerate(_colours):
        _bx, _by = (round(v, 4) for v in table_slot_xy(_table, TABLE_BOX_SLOTS[_k]))
        _rgb = CHOCOLATE_COLOURS[_colour]
        _light = tuple(round(v + (1 - v) * 0.35, 3) for v in _rgb)
        ITEMS.append(_i(f"{_colour} chocolate box", _bx, _by, *aligned_size(*CHOCOLATE_BOX_SIZE, _rot_deg), CHOCOLATE_BOX_HEIGHT,
                        z=TABLE_SURFACE_Z, obstacle=False, mass=0.02, rot=_rot_deg,
                        parts=[(0, 0, 0, _bsx, _bsy, CHOCOLATE_BOX_HEIGHT, _rgb),
                               (0, 0, 0.0225, _bsx + 0.002, _bsy + 0.002, 0.0075, _light),
                               (0, 0, 0, 0.008, _bsy + 0.002, CHOCOLATE_BOX_HEIGHT + 0.0005, (0.88, 0.88, 0.86)),
                               (0, 0, 0, _bsx + 0.002, 0.008, CHOCOLATE_BOX_HEIGHT + 0.0005, (0.88, 0.88, 0.86))]))
        CHOCOLATE_BOXES.append({"colour": _colour, "table": _num, "room": _room, "x": round(_bx, 3), "y": round(_by, 3),
                                "z": CHOCOLATE_BOX_CENTER_Z})

# NAO home station: where the robot parks between tasks, in the living room (the hub between the kitchen and the bedroom)
# against the east wall, between the bedroom doorway (y 1.4-2.6) and the kitchen doorway (x 4.4-5.6). A 4 mm oak deck
# (as low as the rug the robot already walks over, no edge to trip on) with a parking ring, and against the wall a slatted
# oak backdrop with warm LED strips and a dim spot aimed down at the deck, away from the wall. Only the backdrop is an
# obstacle (4 cm deep): the deck is floor, so the robot walks and cleans over it like the rug. The robot parks on the
# ring facing into the room, 0.45 m from the backdrop (more than the planner's clearance), with the whole room in front
# of it to walk off. Appended after the tables so the names of the items above keep their numbers.
HOME_STATION = {"park": (5.45, 3.45), "yaw": 180.0, "tolerance_m": 0.05, "room": "living_room"}
# three concentric arc rings in the hub (segment counts must match orbit_station.c N_OUT / N_SEG / N_IN)
STATION_RING_RADIUS, STATION_RING_SEGMENTS = 0.150, 48      # state ring (DEF ST_LED_<k>)
STATION_OUTER_RADIUS, STATION_OUTER_SEGMENTS = 0.185, 48    # outer RGB flow ring (DEF ST_OLED_<k>)
STATION_INNER_RADIUS, STATION_INNER_SEGMENTS = 0.115, 32    # inner energy-flow ring (DEF ST_ILED_<k>)
STATION_PLATFORM_RADIUS = 0.372                             # gunmetal platform disc, chrome bezel 1 cm wider
STATION_DOCK_RADIUS = 0.46                                  # reach of the three modules (floor camera skips it)
# The physical screen keeps its original 0.40 x 0.25 m. Its Display has 1536 x 960 device pixels (2026-12-08, fix log
# #101): the dashboard is laid out in 768 x 480 layout pixels and drawn at 2 device pixels each (orbit_station.c SC,
# tools/make_station_font.py SCALE), with no resampling; before, 512 x 320 pixels made blurry, blocky text.
STATION_MONITOR_SIZE, STATION_MONITOR_Z, STATION_DISPLAY_PX = (0.40, 0.25), 0.98, (1536, 960)
STATION_TEXTURE_FILTERING = 5
_SX, _SY = 5.49, 3.45                        # deck centre: x 5.04 to the wall face, y 2.95-3.95
STATION_DECK_H = 0.004
# The deck collides (a thin box whose top is level with the inlaid ring's oak disc), so a robot parked on the ring stands
# ON the deck instead of sinking its soles into the visual boards; everything on the deck is inlaid at or below this.
STATION_STAND_Z = 0.0036


def floor_z(x: float, y: float) -> float:
    """Height of the walkable surface at (x, y): the station deck top on the deck, else the floor (0)."""
    return STATION_STAND_Z if abs(x - _SX) <= 0.45 and abs(y - _SY) <= 0.5 else 0.0


def box_support(x: float, y: float, z: float, tolerance: float = 0.06):
    """What a chocolate box whose centre is at (x, y, z) can be resting on: "floor" (upright or tipped, centre within
    `tolerance` of the walkable surface), the label of an item whose footprint holds (x, y) and whose top is within
    `tolerance` below the centre, or None when nothing in the house is at that height: the box is held up by the robot
    (live 8 Dec: a box wedged against the palm at z 0.18 m, touching no finger, was not recognised as held)."""
    if z - floor_z(x, y) <= tolerance: return "floor"
    for it in ITEMS:
        if abs(x - it["x"]) <= it["sx"] / 2 and abs(y - it["y"]) <= it["sy"] / 2:
            if -0.01 <= z - (it["z"] + it["sz"]) <= tolerance: return it["label"]
    return None


def landing_surface(x: float, y: float, z: float):
    """What a box let go at (x, y, z) would fall onto: the label of the highest item whose footprint holds (x, y) and
    whose top is at or below z (+1 cm), else "floor" (fix log #102: the scene-start release let a box held over the
    bedroom floor fall there)."""
    best, top = "floor", floor_z(x, y)
    for it in ITEMS:
        if it.get("sz") is None or it["label"].endswith(" chocolate box"): continue
        if abs(x - it["x"]) <= it["sx"] / 2 and abs(y - it["y"]) <= it["sy"] / 2:
            t = it["z"] + it["sz"]
            if top < t <= z + 0.01: best, top = it["label"], t
    return best


# the saved world starts the robot parked on the charging ring, facing the room (no runtime teleport needed)
NAO_WORLD_START = (HOME_STATION["park"][0], HOME_STATION["park"][1], HOME_STATION["yaw"])
NAO_STAND_Z = 0.334                          # Nao PROTO origin height for soles on the floor
ITEMS.append(_i("home station deck", _SX, _SY, 0.9, 1.0, STATION_DECK_H, obstacle=False,
                parts=[(0, 0, 0, 0.9, 1.0, 0.003, "station_graphite"),
                       (-0.435, 0, 0, 0.03, 1.0, 0.004, "station_trim"), (0, 0.485, 0, 0.9, 0.03, 0.004, "station_trim"),
                       (0, -0.485, 0, 0.9, 0.03, 0.004, "station_trim")]))
ITEMS.append(_i("home station backdrop", 5.92, _SY, 0.04, 1.0, 1.43,
                parts=[(0, 0, 0, 0.04, 1.0, 0.08, "dark_wood"),                          # plinth
                       (0.005, 0, 0.08, 0.03, 1.0, 1.32, "dark_wood"),                   # back board
                       *((-0.012, -0.4 + 0.1 * _s, 0.14, 0.016, 0.05, 1.18, "light_wood") for _s in range(9)),   # oak slats
                       (-0.012, 0, 1.345, 0.012, 0.92, 0.014, "led_warm"),              # LED strip under the cap
                       # the RGB strips down the sides are drawn with the station (DEF ST_BACK_LED, driven by the dock state)
                       (0, 0, 1.4, 0.04, 1.0, 0.03, "dark_wood")]))                     # top cap
PROTOS = {   # paths follow Webots R2027a's pinned PROTO URLs
    "Sofa": "living_room_furniture/protos/Sofa", "Armchair": "living_room_furniture/protos/Armchair", "Table": "tables/protos/Table",
    "Desk": "tables/protos/Desk", "Chair": "chairs/protos/Chair", "OfficeChair": "chairs/protos/OfficeChair", "Bed": "bedroom/protos/Bed",
    "Fridge": "kitchen/fridge/protos/Fridge", "Sink": "kitchen/components/protos/Sink", "HotPlate": "kitchen/components/protos/HotPlate",
    "Cookware": "kitchen/utensils/protos/Cookware", "Plate": "kitchen/utensils/protos/Plate", "FruitBowl": "fruits/protos/FruitBowl",
    "Apple": "fruits/protos/Apple", "Orange": "fruits/protos/Orange", "Television": "television/protos/Television",
    "Laptop": "computers/protos/Laptop", "PottedTree": "plants/protos/PottedTree", "BunchOfSunFlowers": "plants/protos/BunchOfSunFlowers",
    "CleaningBrush": "../protos/CleaningBrush.proto",
    "FloorLight": "lights/protos/FloorLight", "CeilingLight": "lights/protos/CeilingLight", "LandscapePainting": "paintings/protos/LandscapePainting",
    "Clock": "school_furniture/protos/Clock", "Bathtube": "bathroom/protos/Bathtube", "Toilet": "bathroom/protos/Toilet",
    "BathroomSink": "bathroom/protos/BathroomSink", "WashingMachine": "bathroom/protos/WashingMachine", "RubberDuck": "toys/protos/RubberDuck",
    "Wall": "apartment_structure/protos/Wall", "Window": "apartment_structure/protos/Window",
}
WEBOTS_RELEASE = "R2027a"
WEBOTS_PROTO_BASE = f"https://raw.githubusercontent.com/cyberbotics/webots/{WEBOTS_RELEASE}/projects"
PROTOS = {k: f"{WEBOTS_PROTO_BASE}/objects/{v}.proto" for k, v in PROTOS.items()}
PROTOS["CleaningBrush"] = "../protos/CleaningBrush.proto"
MODELLED = {"FryingPan"}       # item kinds modelled in this file (geometry written by world_text), not Webots PROTOs

def wall_boxes(t=WALL_T):
    """Walls as footprint boxes {x, y, sx, sy} (the guard and the planner treat them like furniture)."""
    out = []
    for x1, y1, x2, y2 in WALLS:
        out.append({"label": "wall", "x": (x1 + x2) / 2, "y": (y1 + y2) / 2, "sx": abs(x2 - x1) + t, "sy": abs(y2 - y1) + t, "wall": True})
    return out

def obstacles():
    """Everything the robot must not walk into."""
    return wall_boxes() + [{k: it[k] for k in ("label", "x", "y", "sx", "sy")} for it in ITEMS if it["obstacle"]]

def room_of(x, y):
    for name, (_, (x0, y0, x1, y1), _) in ROOMS.items():
        if x0 <= x <= x1 and y0 <= y <= y1: return name
    return None

def floor_material(x, y):
    """Floor appearance at a point: a rug lying on the floor, otherwise the room's floor (None outside every room)."""
    px, py = HOME_STATION["park"]
    if math.hypot(x - px, y - py) <= STATION_DOCK_RADIUS:
        # the charging platform's LED rings change colour with the dock state, so no single floor colour describes it:
        # unknown to the floor camera (vision_nav skips such blocks; the map and the sonar still guard the area).
        # Until 2026-12-05 the plain teal ring was "station_ring"; the RGB rings made the camera report the dock itself
        # as an unmapped obstacle and the walk home stopped 0.4 m short.
        return None
    for it in ITEMS:
        if abs(x - it["x"]) <= it["sx"] / 2 and abs(y - it["y"]) <= it["sy"] / 2:
            if it["label"] == "carpet": return "carpet"
            if it["label"] == "home station deck": return "station_deck"   # graphite deck, not the room's parquet
    room = room_of(x, y)
    return None if room is None else ROOMS[room][2]

def blocks_view(x0, y0, x1, y1) -> bool:
    """True when the straight line between two points crosses a wall (used for what the camera can see)."""
    for wx1, wy1, wx2, wy2 in WALLS:
        if wx1 == wx2:                                           # vertical wall
            if (x0 - wx1) * (x1 - wx1) < 0:
                t = (wx1 - x0) / (x1 - x0); yy = y0 + t * (y1 - y0)
                if min(wy1, wy2) <= yy <= max(wy1, wy2): return True
        else:
            if (y0 - wy1) * (y1 - wy1) < 0:
                t = (wy1 - y0) / (y1 - y0); xx = x0 + t * (x1 - x0)
                if min(wx1, wx2) <= xx <= max(wx1, wx2): return True
    return False

# ------------------------------------------------------------------------------------------------------------- path planner
def plan_path(start, goal, obstacle_boxes, clearance, res=0.1, w=W, h=H, comfort=0.2, escape=0.6, body=0.2,
              clearance_by_label=None):
    """A* on a res-metre grid over the free space (boxes inflated by `clearance`). Cells closer than clearance + comfort to an obstacle
    cost more, so paths keep to the middle of doorways and gaps. A robot that stands too close already (after a bump) may cross
    cells within `escape` m of the start that keep `body` m from everything, to get clear. -> list of waypoints (first = start) or None."""
    nx, ny = int(round(w / res)), int(round(h / res))
    clearance_by_label = clearance_by_label or {}
    if any(not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0
           for value in clearance_by_label.values()):
        raise ValueError("per-obstacle clearances must be finite non-negative numbers")
    def free_at(i, j, c):
        x, y = (i + 0.5) * res, (j + 0.5) * res
        if not (c <= x <= w - c and c <= y <= h - c): return False
        for obstacle in obstacle_boxes:
            need = clearance_by_label.get(obstacle.get("label"), c)
            if obstacle.get("label") in clearance_by_label and c >= clearance:
                need += c - clearance
            if (abs(x - obstacle["x"]) < obstacle["sx"] / 2 + need
                    and abs(y - obstacle["y"]) < obstacle["sy"] / 2 + need):
                return False
        return True
    cell = lambda p: (min(nx - 1, max(0, int(p[0] / res))), min(ny - 1, max(0, int(p[1] / res))))
    s, g = cell(start), cell(goal)
    grid, wide = {}, {}
    def ok(c):
        if c not in grid:
            grid[c] = free_at(*c, clearance) or (math.hypot((c[0] + 0.5) * res - start[0], (c[1] + 0.5) * res - start[1]) <= escape
                                                  and free_at(*c, body))
        return grid[c]
    def roomy(c):
        if c not in wide: wide[c] = free_at(*c, clearance + comfort)
        return wide[c]
    if not free_at(*g, clearance): return None
    openq, came, cost = [(0.0, s)], {s: None}, {s: 0.0}
    steps = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while openq:
        _, c = heapq.heappop(openq)
        if c == g: break
        for di, dj, dc in steps:
            n = (c[0] + di, c[1] + dj)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny) or not ok(n): continue
            if di and dj and not (ok((c[0] + di, c[1])) and ok((c[0], c[1] + dj))): continue
            nc = cost[c] + dc * (1 if roomy(n) else 4)
            if nc < cost.get(n, 1e18):
                cost[n], came[n] = nc, c; heapq.heappush(openq, (nc + math.hypot(g[0] - n[0], g[1] - n[1]), n))
    if g not in came: return None
    path, c = [], g
    while c is not None: path.append(((c[0] + 0.5) * res, (c[1] + 0.5) * res)); c = came[c]
    path = path[::-1]; path[0] = tuple(start); path[-1] = tuple(goal)
    # keep only the corners: drop points a straight line can skip; the line must keep the roomy clearance where the path itself did
    def clear(a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (res / 2)))
        cells = [cell((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)) for k in range(n + 1)]
        return all(ok(c) for c in cells) and all(roomy(c) for c in cells[1:-1])
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not clear(path[i], path[j]): j -= 1
        out.append(path[j]); i = j
    return out

# ------------------------------------------------------------------------------------------------------------- Webots world
def _rot(deg): return f"0 0 1 {math.radians(deg):.4f}"

def _box(name, x, y, z, sx, sy, sz, color, bounding=True, rough=0.7):
    r, g, b = color; sx, sy, sz = (f"{round(v, 4):g}" for v in (sx, sy, sz))
    shape = f"Shape {{ appearance PBRAppearance {{ baseColor {r} {g} {b} roughness {rough} metalness 0 }} geometry Box {{ size {sx} {sy} {sz} }} }}"
    bo = f" boundingObject Box {{ size {sx} {sy} {sz} }}" if bounding else ""
    return f"Solid {{ translation {x:.3f} {y:.3f} {z:.3f} name \"{name}\" children [ {shape} ]{bo} }}"

def _ap(c, rough=0.6):
    """Appearance node: a colour tuple or a key of AP (a Webots material)."""
    if isinstance(c, str): return AP[c]
    r, g, b = c
    return f"PBRAppearance {{ baseColor {r} {g} {b} roughness {rough} metalness 0 }}"

def _n(v): return f"{round(v, 4):g}"

BRASS = "PBRAppearance { baseColor 0.78 0.62 0.32 roughness 0.35 metalness 1 }"

def _entrance_door(k, x1, y1, x2, y2, door_h, wall_ap):
    """The entrance door in an opening of an outside wall: the wall above it, a lined frame, a four-panel oak leaf (closed,
    static) with brass levers, a white casing, a small canopy on brackets and a stone step outside. Built in a local frame:
    +x out of the house, +y along the wall, z up. Inside the house nothing stands more than 2 mm proud of the wall face
    (the interior casing is a 2 mm trim and the inside lever stays within the wall's thickness), so the robot's clearance
    to this wall is the same as to any other."""
    horiz = y1 == y2
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    yaw = (-90 if y1 == 0 else 90) if horiz else (180 if x1 == 0 else 0)
    wh, h, T = (abs(x2 - x1) + abs(y2 - y1)) / 2, WALL_T / 2, WALL_T
    leaf_t, leaf_x = 0.045, 0.0125                      # leaf 45 mm thick, from 10 mm inside the wall centre outward
    leaf_w, z0, z1 = 2 * wh - 0.086, 0.016, door_h - 0.044
    leaf_out, leaf_in = leaf_x + leaf_t / 2, leaf_x - leaf_t / 2
    parts = [  # (x, y, z centre, sx, sy, sz, appearance, solid)
        (0, wh - 0.02, door_h / 2, T, 0.04, door_h, "white", True),                      # jamb linings
        (0, -wh + 0.02, door_h / 2, T, 0.04, door_h, "white", True),
        (0, 0, door_h - 0.02, T, 2 * wh, 0.04, "white", True),                           # head lining
        (0.015, 0, 0.0075, T + 0.03, 2 * wh - 0.08, 0.015, "light_wood", True),          # oak threshold
        (leaf_x, 0, (z0 + z1) / 2, leaf_t, leaf_w, z1 - z0, "door_wood", True),          # door leaf
        # exterior casing: two legs, head, and a moulded cap
        (h + 0.0125, wh + 0.025, (door_h + 0.07) / 2, 0.025, 0.09, door_h + 0.07, "white", False),
        (h + 0.0125, -wh - 0.025, (door_h + 0.07) / 2, 0.025, 0.09, door_h + 0.07, "white", False),
        (h + 0.0125, 0, door_h + 0.035, 0.025, 2 * wh + 0.14, 0.11, "white", False),
        (h + 0.0225, 0, door_h + 0.105, 0.045, 2 * wh + 0.2, 0.03, "white", False),
        # interior casing: 2 mm trim on the wall face
        (-h - 0.001, wh + 0.015, door_h / 2 + 0.03, 0.002, 0.07, door_h + 0.06, "white", False),
        (-h - 0.001, -wh - 0.015, door_h / 2 + 0.03, 0.002, 0.07, door_h + 0.06, "white", False),
        (-h - 0.001, 0, door_h + 0.025, 0.002, 2 * wh + 0.1, 0.07, "white", False),
        # stone step and canopy outside
        (h + 0.3, 0, -0.03, 0.6, 2 * wh + 0.5, 0.06, "stone", True),
        (h + 0.25, 0, 2.275, 0.5, 2 * wh + 0.5, 0.05, "dark_wood", True),
    ]
    for face, x in ((1, leaf_out + 0.004), (-1, leaf_in - 0.004)):                     # raised panels, both faces
        for py in (-0.167, 0.167):
            parts += [(x, py, 0.62, 0.008, 0.24, 0.72, "door_panel", False),
                      (x, py, 1.53, 0.008, 0.24, 0.68, "door_panel", False)]
    for py in (-(wh + 0.17), wh + 0.17):                                                 # canopy rails
        parts.append((h + 0.24, py, 2.235, 0.48, 0.04, 0.03, "dark_wood", False))
    kids, bounds = [], []
    for x, y, z, sx, sy, sz, ap, solid in parts:
        geo = f"Box {{ size {_n(sx)} {_n(sy)} {_n(sz)} }}"
        kids.append(f"Pose {{ translation {_n(x)} {_n(y)} {_n(z)} children [ Shape {{ appearance {_ap(ap)} geometry {geo} }} ] }}")
        if solid: bounds.append(f"Pose {{ translation {_n(x)} {_n(y)} {_n(z)} children [ {geo} ] }}")
    a = math.atan2(0.3, 0.35)                                                            # canopy brackets
    for py in (-(wh + 0.17), wh + 0.17):
        kids.append(f"Pose {{ translation {_n(h + 0.175)} {_n(py)} {_n(2.1)} rotation 0 1 0 {_n(-a)} children [ Shape {{ "
                    f"appearance {_ap('dark_wood')} geometry Box {{ size 0.46 0.035 0.045 }} }} ] }}")
    hy = -wh + 0.12                                                                      # levers on the latch side
    for face, xr in ((1, leaf_out), (-1, leaf_in)):
        kids.append(f"Pose {{ translation {_n(xr + face * 0.005)} {_n(hy)} 1.0 rotation 0 1 0 1.5708 children [ Shape {{ "
                    f"appearance {BRASS} geometry Cylinder {{ height 0.01 radius 0.028 }} }} ] }}")
        kids.append(f"Pose {{ translation {_n(xr + face * 0.005)} {_n(hy)} 0.88 rotation 0 1 0 1.5708 children [ Shape {{ "
                    f"appearance {BRASS} geometry Cylinder {{ height 0.01 radius 0.018 }} }} ] }}")
        kids.append(f"Pose {{ translation {_n(xr + face * 0.022)} {_n(hy)} 1.0 rotation 0 1 0 1.5708 children [ Shape {{ "
                    f"appearance {BRASS} geometry Cylinder {{ height 0.025 radius 0.008 }} }} ] }}")
        kids.append(f"Pose {{ translation {_n(xr + face * 0.036)} {_n(hy + 0.05)} 1.0 children [ Shape {{ "
                    f"appearance {BRASS} geometry Box {{ size 0.016 0.12 0.018 }} }} ] }}")
    lintel_h = WALL_H - door_h
    lintel = (f"Solid {{ translation {_n(cx)} {_n(cy)} {_n(door_h + lintel_h / 2)} rotation {_rot(yaw)} name \"wall above door {k}\" "
              f"children [ Shape {{ appearance {wall_ap} geometry Box {{ size {_n(T)} {_n(2 * wh)} {_n(lintel_h)} }} }} ] "
              f"boundingObject Box {{ size {_n(T)} {_n(2 * wh)} {_n(lintel_h)} }} }}")
    door = (f"DEF ENTRANCE_DOOR_{k} Solid {{ translation {_n(cx)} {_n(cy)} 0 rotation {_rot(yaw)} name \"entrance door {k}\" "
            f"children [ {' '.join(kids)} ] boundingObject Group {{ children [ {' '.join(bounds)} ] }} }}")
    return [lintel, door]

def _table_number_marker(number):
    """Render a high-contrast tabletop number badge from simple boxes."""
    badge_x = -TABLE_WIDTH / 2 + 0.055
    segments = {
        1: "bc", 2: "abged", 3: "abgcd", 4: "fgbc", 5: "afgcd", 6: "afgcde",
    }[number]
    width, height, thickness = 0.048, 0.068, 0.009
    positions = {
        "a": (0, height / 2, width, thickness),
        "b": ((width - thickness) / 2, height / 4, thickness, height / 2),
        "c": ((width - thickness) / 2, -height / 4, thickness, height / 2),
        "d": (0, -height / 2, width, thickness),
        "e": (-(width - thickness) / 2, -height / 4, thickness, height / 2),
        "f": (-(width - thickness) / 2, height / 4, thickness, height / 2),
        "g": (0, 0, width, thickness),
    }
    children = [
        f"Shape {{ appearance {_ap((0.96, 0.92, 0.78), rough=0.8)} geometry Box {{ size 0.085 0.085 0.006 }} }}"
    ]
    for segment in segments:
        x, y, sx, sy = positions[segment]
        children.append(
            f"Pose {{ translation {_n(x)} {_n(y)} 0.0045 children [ Shape {{ "
            f"appearance {_ap((0.12, 0.12, 0.12), rough=0.8)} geometry Box {{ size {_n(sx)} {_n(sy)} 0.002 }} "
            f"}} ] }}"
        )
    return f"DEF TABLE_NUMBER_{number} Pose {{ translation {_n(badge_x)} 0 0.363 children [ {' '.join(children)} ] }}"

def wall_pieces():
    """Wall segments split around the windows and the entrance door: [(kind, x1, y1, x2, y2, sill, height)],
    kind = wall | window | door (sill 0, height = door height)."""
    out = []
    for x1, y1, x2, y2 in WALLS:
        horiz = y1 == y2
        a, b = (min(x1, x2), max(x1, x2)) if horiz else (min(y1, y2), max(y1, y2))
        pt = (lambda u: (u, y1)) if horiz else (lambda u: (x1, u))
        cuts = []
        openings = [("window", *w) for w in WINDOWS] + [("door", dx1, dy1, dx2, dy2, 0.0, dh) for dx1, dy1, dx2, dy2, dh in DOORS]
        for kind, wx1, wy1, wx2, wy2, sill, hgt in openings:
            on = (horiz and wy1 == wy2 == y1) or (not horiz and wx1 == wx2 == x1)
            c0, c1 = sorted((wx1, wx2) if horiz else (wy1, wy2))
            if on and a <= c0 < c1 <= b: cuts.append((c0, c1, sill, hgt, kind))
        pos = a
        for c0, c1, sill, hgt, kind in sorted(cuts):
            if c0 > pos: out.append(("wall", *pt(pos), *pt(c0), None, None))
            out.append((kind, *pt(c0), *pt(c1), sill, hgt)); pos = c1
        if pos < b: out.append(("wall", *pt(pos), *pt(b), None, None))
    return out

# The NAO hand closes on a chocolate box but cannot hold it by friction alone through a walk, so once the fingers hold the
# box from both sides the hand's active connector locks onto the box's passive one (snap FALSE: the box stays where the
# fingers hold it) and unlocks at the destination before the fingers open. Locking needs the two connectors within
# CONNECTOR_DISTANCE of each other; boxes sit 9 cm apart, so only the box in the hand qualifies.
HAND_CONNECTOR = "right hand connector"
NAO_CAMERA_SIZE = (640, 480)
CONNECTOR_MODEL = "orbit chocolate box"
CONNECTOR_DISTANCE = 0.04
HAND_CONNECTOR_OFFSET = (-0.0122, 0.013, -0.0292)  # where a gripped box centre sits, in the hand slot's frame (measured live)


def _connector(name, kind, translation):
    return (f'Connector {{ translation {" ".join(_n(v) for v in translation)} name "{name}" model "{CONNECTOR_MODEL}" type "{kind}" '
            f"isLocked FALSE autoLock FALSE unilateralLock TRUE unilateralUnlock TRUE snap FALSE "
            f"distanceTolerance {_n(CONNECTOR_DISTANCE)} axisTolerance 3.1 rotationTolerance 3.1 numberOfRotations 0 }}")


def _lathe(profile, n, ap, close_bottom=False):
    """Surface of revolution about z: profile = [(r, z), ...] from inside the base outward/upward; one IndexedFaceSet."""
    pts, faces = [], []
    for r, z in profile:
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append(f"{_n(r * math.cos(a))} {_n(r * math.sin(a))} {_n(z)}")
    for i in range(len(profile) - 1):
        for k in range(n):
            a, b = i * n + k, i * n + (k + 1) % n
            faces.append(f"{a} {b} {b + n} {a + n} -1")
    if close_bottom:                                  # fan at the first ring (r of the first point is the disc radius)
        pts.append(f"0 0 {_n(profile[0][1])}")
        c = len(pts) - 1
        faces += [f"{c} {(k + 1) % n} {k} -1" for k in range(n)]
    return (f"Shape {{ appearance {ap} geometry IndexedFaceSet {{ coord Coordinate {{ point [ {', '.join(pts)} ] }} "
            f"coordIndex [ {' '.join(faces)} ] creaseAngle 0.9 }} }}")


def _frying_pan(name, it):
    """A 26 cm household frying pan, modelled to size (not the Cookware PROTO's deep pot): a lathe-turned body with a flat
    21 cm base, gently flared walls 4.5 cm high, a rolled rim, 2.5 mm wall; dark matte non-stick inside,
    brushed stainless outside; a riveted bracket and a tapered handle rising 12 degrees, its end 19 cm past the rim.
    The pan's origin sits on the burner (it['z'] is the burner top); the handle points along the item's rotation."""
    n = 64
    # outer wall: base edge (0.105, 0) curving into the flared side up to the rim (0.13, 0.045); smooth corner radius
    outer = [(0.0, 0.0), (0.098, 0.0), (0.104, 0.0012), (0.1075, 0.004), (0.1105, 0.0105), (0.1155, 0.021),
             (0.1215, 0.032), (0.1275, 0.0425), (0.1305, 0.0458)]
    inner = [(0.1275, 0.0458), (0.1245, 0.0425), (0.1188, 0.032), (0.1128, 0.021), (0.108, 0.0115), (0.1045, 0.0062),
             (0.0985, 0.0032), (0.09, 0.0025), (0.0, 0.0025)]
    rim = [(0.1275, 0.0458), (0.1283, 0.0472), (0.1297, 0.0474), (0.1305, 0.0458)]
    steel = "PBRAppearance { baseColor 0.78 0.79 0.81 roughness 0.38 metalness 0.6 }"   # brushed stainless (not a mirror)
    coat = "PBRAppearance { baseColor 0.055 0.055 0.06 roughness 0.62 metalness 0.1 }"      # non-stick, matte
    handle_ap = "PBRAppearance { baseColor 0.08 0.08 0.085 roughness 0.55 metalness 0.05 }"  # bakelite-like grip
    body = " ".join([_lathe(outer[1:], n, steel, close_bottom=False),
                     # flat base and cooking surface as thin Cylinders (R2027a did not draw the triangle-fan caps)
                     f"Pose {{ translation 0 0 0.0005 children [ Shape {{ appearance {steel} geometry Cylinder {{ height 0.001 radius 0.0985 subdivision {n} }} }} ] }}",
                     _lathe(inner[:-1], n, coat),
                     f"Pose {{ translation 0 0 0.0022 children [ Shape {{ appearance {coat} geometry Cylinder {{ height 0.0008 radius 0.0905 subdivision {n} }} }} ] }}",
                     _lathe(rim, n, steel)])
    # handle: a steel bracket on the wall (two rivets), then a rounded grip tapering from 2.5 x 1.65 cm to 1.9 x 1.25 cm
    # with a rounded end, rising 12 deg
    tilt = math.radians(12)
    grip_len, x0 = 0.165, 0.152
    gx, gz = x0 + grip_len / 2 * math.cos(tilt), 0.036 + grip_len / 2 * math.sin(tilt)
    def taper(l, w0, h0, w1, h1):                      # box tapering along x, centred on the origin
        v = [(-l / 2, sy * w0 / 2, sz * h0 / 2) for sy in (-1, 1) for sz in (-1, 1)] +             [(l / 2, sy * w1 / 2, sz * h1 / 2) for sy in (-1, 1) for sz in (-1, 1)]
        pts = ", ".join(f"{_n(a)} {_n(b)} {_n(c)}" for a, b, c in v)
        faces = "0 1 3 2 -1 4 6 7 5 -1 0 4 5 1 -1 2 3 7 6 -1 0 2 6 4 -1 1 5 7 3 -1"
        return f"IndexedFaceSet {{ coord Coordinate {{ point [ {pts} ] }} coordIndex [ {faces} ] creaseAngle 0.5 }}"
    def grip(l, m=20):
        """Lofted grip along x, centred: elliptical sections (width, height) tapering from the bracket to the end, the
        last few closing into a rounded tip; smooth-shaded."""
        secs = [(-l / 2, 0.024, 0.016), (-l / 2 + 0.01, 0.025, 0.0165), (0.0, 0.0225, 0.0148), (l / 2 - 0.02, 0.0205, 0.0135),
                (l / 2 - 0.008, 0.019, 0.0126), (l / 2 - 0.002, 0.014, 0.0095), (l / 2, 0.0, 0.0)]
        pts = [f"{_n(x)} {_n(w / 2 * math.cos(2 * math.pi * k / m))} {_n(h / 2 * math.sin(2 * math.pi * k / m))}"
               for x, w, h in secs for k in range(m)]
        faces = [f"{i * m + k} {(i + 1) * m + k} {(i + 1) * m + (k + 1) % m} {i * m + (k + 1) % m} -1"
                 for i in range(len(secs) - 1) for k in range(m)]
        pts.append(f"{_n(secs[0][0])} 0 0"); c = len(pts) - 1                  # cap at the bracket end
        faces += [f"{c} {(k + 1) % m} {k} -1" for k in range(m)]
        return (f"IndexedFaceSet {{ coord Coordinate {{ point [ {', '.join(pts)} ] }} coordIndex [ {' '.join(faces)} ] "
                f"creaseAngle 1.2 }}")
    kids = [
        body,
        f"Pose {{ translation 0.139 0 0.034 rotation 0 1 0 {_n(-tilt)} children [ Shape {{ appearance {steel} geometry {taper(0.03, 0.03, 0.012, 0.024, 0.01)} }} ] }}",
        f"Pose {{ translation {_n(gx)} 0 {_n(gz)} rotation 0 1 0 {_n(-tilt)} children [ Shape {{ appearance {handle_ap} geometry {grip(grip_len)} }} ] }}",
        # hang hole near the end of the grip: a dark ring set into the top face
        f"Pose {{ translation {_n(x0 + 0.145 * math.cos(tilt))} 0 {_n(0.036 + 0.145 * math.sin(tilt) + 0.0068)} rotation 0 1 0 {_n(-tilt)} children [ "
        f"Shape {{ appearance PBRAppearance {{ baseColor 0.01 0.01 0.01 roughness 0.9 metalness 0 }} geometry Cylinder {{ height 0.0006 radius 0.0045 }} }} ] }}",
    ] + [f"Pose {{ translation 0.1285 {_n(sy * 0.008)} 0.034 rotation 0 1 0 1.5708 children [ Shape {{ appearance {steel} "
         f"geometry Cylinder {{ height 0.004 radius 0.0032 subdivision 12 }} }} ] }}" for sy in (-1, 1)]
    bo = "boundingObject Pose { translation 0 0 0.023 children [ Cylinder { height 0.046 radius 0.13 } ] }"
    return (f"Solid {{ translation {it['x']:.3f} {it['y']:.3f} {it['z']:.3f} rotation {_rot(it['rot'])} name \"{name}\" "
            f"children [ {' '.join(kids)} ] {bo} }}")


def world_text(view_pos, view_rot, nao_start) -> str:
    """The Webots world file text (written by tools/make_house_world.py)."""
    used = sorted({it["proto"] for it in ITEMS if it["proto"] and it["proto"] not in MODELLED} | {"Wall", "Window", "CeilingLight", "CleaningBrush"})
    L = [f"#VRML_SIM {WEBOTS_RELEASE} utf8", "",
         f'EXTERNPROTO "{WEBOTS_PROTO_BASE}/robots/softbank/nao/protos/Nao.proto"',
         f'EXTERNPROTO "{WEBOTS_PROTO_BASE}/objects/backgrounds/protos/TexturedBackground.proto"',
         f'EXTERNPROTO "{WEBOTS_PROTO_BASE}/objects/backgrounds/protos/TexturedBackgroundLight.proto"']
    L.append('EXTERNPROTO "../protos/OrbitPBRMaterial.proto"')
    L += [f'EXTERNPROTO "{PROTOS[p]}"' for p in used]
    L += ["", "# ORBIT house (v0.16): a furnished home for the NAO humanoid. GENERATED by tools/make_house_world.py from orbit_ros/nao/house.py;",
          "# edit house.py and run the tool again instead of editing this file. The NAO's controller is <extern>: start the world with",
          "# .\\START_STOP_ORBIT.ps1 -Mode server, then the MCP server (orbit_mcp_server.py --robot nao --sim webots) drives it.",
          "WorldInfo {", '  title "ORBIT house (NAO humanoid, extern controller for the MCP server)"', "  basicTimeStep 20", '  coordinateSystem "ENU"',
          "  contactProperties [", '    ContactProperties {', '      material2 "NAO foot material"', "      coulombFriction [", "        7", "      ]",
          "      bounce 0.3", "      bounceVelocity 0.003", "    }",
          # rubber-like fingertips (the Nao PROTO gives the fingers their own contact material for this): without it the
          # fingers slide off a held object at the default friction of 1
          '    ContactProperties {', '      material2 "NAO finger material"', "      coulombFriction [", "        4", "      ]",
          "      bounce 0", "    }", "  ]", "}",
          "DEF ORBIT_VIEW Viewpoint {", f"  orientation {' '.join(f'{v:.4f}' for v in view_rot)}", f"  position {' '.join(f'{v:.3f}' for v in view_pos)}",
          # Ambient occlusion darkens creases; with a 1 m radius it laid a dark band a metre wide along every wall and
          # piece of furniture. 0.3 m keeps the contact darkening where things meet the floor.
          "  near 0.05", "  exposure 0.7", "  ambientOcclusionRadius 0.3", "}",
          'TexturedBackground {', '  texture "noon_cloudy_countryside"', "}", "TexturedBackgroundLight {", '  texture "noon_cloudy_countryside"',
          # The sky light is a directional "sun". The house has no ceiling, so with shadows on it cast the 2.4 m walls' and the
          # furniture's long diagonal shadows across every floor (dark bands next to walls). Indoors it acts as daylight
          # fill: no shadows; the ceiling lights and the floor lamp give the furniture its shadows.
          "  luminosity 0.85", "  castShadows FALSE", "}"]
    L.append(_box("ground", W / 2, H / 2, -0.06, 30, 30, 0.1, (0.42, 0.55, 0.32), rough=1))
    floors = " ".join(f"Pose {{ translation {_n((x0 + x1) / 2 - W / 2)} {_n((y0 + y1) / 2 - H / 2)} 0 children [ Shape {{ appearance {AP[ap]} "
                      f"geometry Plane {{ size {_n(x1 - x0)} {_n(y1 - y0)} }} }} ] }}" for _, (x0, y0, x1, y1), ap in ROOMS.values())
    L.append(f'DEF FLOOR Solid {{ translation {_n(W / 2)} {_n(H / 2)} 0 name "floor" children [ {floors} ] boundingObject Plane {{ size {_n(W)} {_n(H)} }} }}')
    wall_ap = _orbit_material(color=(0.95, 0.92, 0.86), normal="roughcast/roughcast_normal.jpg", scale=(4, 2))
    # Webots adds up the light of every lamp pass by pass, so two surfaces in the same plane are lit twice where they overlap:
    # wall pieces that ran 6 cm on into a window's own wall section showed as bright 6 cm stripes beside every window, and
    # wall ends flush with the outside face of the wall they meet as bright patches at the outside corners. A wall piece
    # now stops exactly at a window or door, and at a wall's end it runs 1 mm less than half a wall thickness on, so its
    # end face stays hidden inside the wall it meets.
    cuts = {(x, y) for wx1, wy1, wx2, wy2, *_ in WINDOWS + DOORS for x, y in ((wx1, wy1), (wx2, wy2))}
    ext = WALL_T / 2 - 0.001
    for k, (kind, x1, y1, x2, y2, sill, hgt) in enumerate(wall_pieces()):
        horiz = y1 == y2
        rot = "0 0 1 1.5708" if horiz else "0 0 1 0"
        if kind == "wall":
            (ax, ay), (bx, by) = sorted(((x1, y1), (x2, y2)))
            ea, eb = (0.0 if (ax, ay) in cuts else ext), (0.0 if (bx, by) in cuts else ext)
            if horiz: x1, x2 = ax - ea, bx + eb
            else: y1, y2 = ay - ea, by + eb
        length = abs(x2 - x1) + abs(y2 - y1)
        common = f"translation {_n((x1 + x2) / 2)} {_n((y1 + y2) / 2)} 0 rotation {rot} name \"{kind}_{k}\" size {_n(WALL_T)} {_n(length)} {_n(WALL_H)}"
        if kind == "wall": L.append(f"Wall {{ {common} appearance {wall_ap} }}")
        elif kind == "door": L.extend(_entrance_door(k, x1, y1, x2, y2, hgt, wall_ap))
        else: L.append(f"Window {{ {common} bottomWallHeight {_n(sill)} windowHeight {_n(hgt)} wallAppearance {wall_ap} }}")
    for k, (x, y, col, inten) in enumerate(LIGHTS):
        L.append(f'CeilingLight {{ translation {_n(x)} {_n(y)} {_n(WALL_H)} name "ceiling light {k}" bulbColor {col} pointLightColor {col} '
                 f'pointLightIntensity {_n(inten)} pointLightRadius 8 pointLightCastShadows TRUE castShadows FALSE }}')
    for k, (x, y, inten, quad) in enumerate(FILL_LIGHTS):
        L.append(f'DEF FILL_LIGHT_{k} PointLight {{ location {_n(x)} {_n(y)} {_n(WALL_H - 0.25)} color {FILL_COLOUR} '
                 f'intensity {_n(inten)} attenuation 0 0 {_n(quad)} radius 13 castShadows FALSE }}')
    for k, it in enumerate(ITEMS):
        name = f"{it['label'].replace(' ', '_')}_{k}"
        if it["proto"] == "FryingPan":
            L.append(_frying_pan(name, it))
        elif it["proto"]:
            extra = f" {it['fields']}" if it["fields"] else ""
            L.append(f"{it['proto']} {{ translation {it['x']:.3f} {it['y']:.3f} {it['z']:.3f} rotation {_rot(it['rot'])} name \"{name}\"{extra} }}")
        else:
            kids = []
            if it["label"].startswith("table "):
                kids.append(_table_number_marker(int(it["label"].split()[1])))
            if it["label"].endswith("chocolate box"):
                kids.append(_connector("box connector", "passive", (0, 0, it["sz"] / 2)))
            for dx, dy, dz, sx, sy, sz, col in it["parts"]:
                kids.append(f"Pose {{ translation {_n(dx)} {_n(dy)} {_n(dz + sz / 2)} children [ Shape {{ appearance {_ap(col)} "
                            f"geometry Box {{ size {_n(sx)} {_n(sy)} {_n(sz)} }} }} ] }}")
            if it["label"].startswith("table "):      # collide as the real top and legs, in the table's own frame
                shapes = " ".join(f"Pose {{ translation {_n(dx)} {_n(dy)} {_n(dz + sz / 2)} children [ Box {{ size {_n(sx)} {_n(sy)} {_n(sz)} }} ] }}"
                                  for dx, dy, dz, sx, sy, sz, _ in it["parts"])
                bo, physics = f" boundingObject Group {{ children [ {shapes} ] }}", ""
            elif it["mass"] is not None:
                dx, dy, dz, sx, sy, sz, _ = it["parts"][0]
                bo = f" boundingObject Pose {{ translation {_n(dx)} {_n(dy)} {_n(dz + sz / 2)} children [ Box {{ size {_n(sx)} {_n(sy)} {_n(sz)} }} ] }}"
                physics = f" physics Physics {{ density -1 mass {_n(it['mass'])} }}"
            elif it["label"] == "home station deck":   # walkable: collides as a thin slab level with the ring disc
                bo = f" boundingObject Pose {{ translation 0 0 {_n(STATION_STAND_Z / 2)} children [ Box {{ size {_n(it['sx'])} {_n(it['sy'])} {_n(STATION_STAND_Z)} }} ] }}"
                physics = ""
            else:
                bo = f" boundingObject Pose {{ translation 0 0 {_n(it['sz'] / 2)} children [ Box {{ size {_n(it['sx'])} {_n(it['sy'])} {_n(it['sz'])} }} ] }}" if it["obstacle"] else ""
                physics = ""
            L.append(f"Solid {{ translation {it['x']:.3f} {it['y']:.3f} {it['z']:.3f} rotation {_rot(it['rot'])} name \"{name}\" children [ {' '.join(kids)} ]{bo}{physics} }}")
    # Home station platform (6 Dec 2026 redesign, fix log #73): a gunmetal charging base in a sci-fi style -- an outer
    # ring of engraved panels, a dark spoked field, three trapezoid modules at 120 degrees (one behind the parked robot,
    # two angled toward the room, each with a grille and three square LEDs), a hub collar holding three concentric rings
    # of segmented RGB arcs, and a black contact disc with four gold pins under the robot's feet. Everything stays inlaid
    # and flush with the deck's collision slab (tops 3.2-4.0 mm, the slab is 3.6 mm) so the feet neither trip nor sink;
    # the "depth" is in the materials and in lighter bevel lines and dark grooves, not in height.
    # Radii (m): 0.383 bezel | 0.372 gunmetal base | 0.366 lit outer rim line (DEF ST_RIM) | 0.30-0.36 panel ring with
    # engraved squares | 0.300 lit border line (USE ST_RIM) | 0.235-0.30 dark spoked field | 0.25-0.45 the three modules,
    # their LEDs DEF ST_ACCENT | 0.20-0.235 hub collar, inner edge lit (DEF ST_HALO) | arc rings: 0.185 outer flow
    # (48 segments, DEF ST_OLED_<k>), 0.150 state ring (48, DEF ST_LED_<k>), 0.115 inner flow (32, DEF ST_ILED_<k>), every
    # 6th (4th) segment a short gap piece so each ring reads as eight arcs | 0.086 lit ring (DEF ST_CORE) | 0.085 black
    # contact disc with four gold pins. orbit_station.c drives every emissive colour from the dock state (names unchanged);
    # one PointLight (DEF ST_RING_LIGHT) follows the mean colour, so the glow on the deck and floor is real light.
    px, py = HOME_STATION["park"]
    N = 96                                                   # circle resolution of the annulus meshes
    def disc(r, top, h, ap):
        return (f"Pose {{ translation 0 0 {_n(top - h / 2)} children [ Shape {{ appearance {ap} "
                f"geometry Cylinder {{ height {_n(h)} radius {_n(r)} subdivision 96 }} }} ] }}")
    def annulus(r0, r1, z, ap):
        pts = [(r * math.cos(2 * math.pi * k / N), r * math.sin(2 * math.pi * k / N)) for r in (r0, r1) for k in range(N)]
        coords = ", ".join(f"{_n(x)} {_n(y)} {_n(z)}" for x, y in pts)
        faces = " ".join(f"{k} {N + k} {N + (k + 1) % N} {(k + 1) % N} -1" for k in range(N))
        return (f"Shape {{ appearance {ap} geometry IndexedFaceSet {{ coord Coordinate {{ point [ {coords} ] }} "
                f"coordIndex [ {faces} ] }} }}")
    def poly(pts, z, ap):                                    # flat convex polygon, counter-clockwise, facing up
        coords = ", ".join(f"{_n(x)} {_n(y)} {_n(z)}" for x, y in pts)
        return (f"Shape {{ appearance {ap} geometry IndexedFaceSet {{ coord Coordinate {{ point [ {coords} ] }} "
                f"coordIndex [ {' '.join(str(k) for k in range(len(pts)))} -1 ] }} }}")
    def box(x, y, top, sx, sy, h, ap, a=0.0):
        return (f"Pose {{ translation {_n(x)} {_n(y)} {_n(top - h / 2)} rotation 0 0 1 {_n(a)} children [ Shape {{ "
                f"appearance {ap} geometry Box {{ size {_n(sx)} {_n(sy)} {_n(h)} }} }} ] }}")
    def arcs(n, r, width, top, h, gap_every, defname, ap):
        # n segments on equal angles; every gap_every-th one is a short piece, so the ring reads as n/gap_every arcs
        out = []
        for k in range(n):
            a = 2 * math.pi * k / n
            seg = 2 * math.pi * r / n * (0.22 if k % gap_every == gap_every - 1 else 0.94)
            out.append(f"Pose {{ translation {_n(r * math.cos(a))} {_n(r * math.sin(a))} {_n(top - h / 2)} rotation 0 0 1 {_n(a + math.pi / 2)} "
                       f"children [ Shape {{ appearance DEF {defname.format(k=k)} {ap} geometry Box {{ size {_n(seg)} {_n(width)} {_n(h)} }} }} ] }}")
        return " ".join(out)
    # near-black, matt LED bodies: the room light must not grey the colours out (an unlit LED reads as dark glass)
    led = "PBRAppearance {{ baseColor 0.015 0.017 0.02 roughness 0.55 metalness 0 emissiveColor 0 0 0 emissiveIntensity {i} }}"
    gun = "PBRAppearance { baseColor 0.2 0.205 0.215 roughness 0.42 metalness 0.85 }"         # weathered gunmetal
    gun_hi = "PBRAppearance { baseColor 0.42 0.43 0.45 roughness 0.3 metalness 0.9 }"         # bevel highlights
    groove = "PBRAppearance { baseColor 0.03 0.032 0.036 roughness 0.6 metalness 0.3 }"       # engraved lines
    field_ap = "PBRAppearance { baseColor 0.045 0.048 0.055 roughness 0.35 metalness 0.5 }"   # dark spoked field
    MODULES = (math.pi, math.pi / 3, -math.pi / 3)          # back, front-left, front-right (robot faces +x)
    def near_module(a, half):
        return any(abs((a - m + math.pi) % (2 * math.pi) - math.pi) < half for m in MODULES)
    panels = []                                              # engraved square panels round the outer ring
    for k in range(24):
        a = 2 * math.pi * (k + 0.5) / 24
        if near_module(a, 0.42): continue
        x, y = 0.333 * math.cos(a), 0.333 * math.sin(a)
        panels += [box(x, y, 0.00342, 0.03, 0.03, 0.0001, gun_hi, a), box(x, y, 0.00344, 0.022, 0.022, 0.0001, groove, a),
                   box(x, y, 0.00346, 0.003, 0.026, 0.0001, gun_hi, a + math.pi / 4)]          # the diagonal stroke
    spokes = [box(0.2675 * math.cos(a), 0.2675 * math.sin(a), 0.0035, 0.065, 0.018, 0.0001, gun, a)
              for a in (2 * math.pi * (k + 0.5) / 6 for k in range(6))]
    modules = []
    for i, m in enumerate(MODULES):
        r0, r1 = 0.25, (0.42 if i == 0 else 0.45)           # the back module stops short of the backdrop
        c, s = math.cos(m), math.sin(m)
        def P(r, t): return (r * c - t * s, r * s + t * c)  # radial r, tangential t -> frame x, y
        w0, w1 = 0.078, 0.095                               # half widths at the inner and the outer end
        body = [P(r0, -w0), P(r1, -w1), P(r1, w1), P(r0, w0)]
        modules.append(poly(body, 0.00372, gun))
        modules += [box(*P((r0 + r1) / 2, t), 0.00374, r1 - r0, 0.004, 0.0001, gun_hi, m) for t in (-0.074, 0.074)]  # edges
        modules.append(box(*P(r1 - 0.004, 0), 0.00374, 0.004, 2 * w1 - 0.01, 0.0001, gun_hi, m))
        for j in range(4):                                  # grille: dark slots across the outer part
            modules.append(box(*P(0.33 + j * 0.026, 0), 0.00376, 0.008, 0.11, 0.0001, groove, m))
        modules.append(box(*P(0.37, 0), 0.00377, 0.09, 0.004, 0.0001, groove, m))
        for j, t in enumerate((-0.035, 0, 0.035)):          # three square LEDs near the hub
            ap = ("DEF ST_ACCENT " + led.format(i=2.4)) if (i == 0 and j == 0) else "USE ST_ACCENT"
            modules.append(box(*P(0.285, t), 0.0039, 0.016, 0.016, 0.0002, ap, m))
    pins = " ".join(box(0, t, 0.0040, 0.009, 0.009, 0.0002,
                        "PBRAppearance { baseColor 0.95 0.68 0.32 roughness 0.25 metalness 1 emissiveColor 0.35 0.2 0.05 emissiveIntensity 0.6 }")
                    for t in (-0.033, -0.011, 0.011, 0.033))
    ring = " ".join([
        disc(STATION_PLATFORM_RADIUS + 0.011, 0.0032, 0.0003, _ap("station_trim")),            # chrome bezel (a 1 cm lip)
        disc(STATION_PLATFORM_RADIUS, 0.0033, 0.0002, gun),                                     # gunmetal base
        annulus(0.366, 0.369, 0.00336, "DEF ST_RIM " + led.format(i=2.0)),                     # lit outer rim line
        annulus(0.355, 0.358, 0.00338, groove), annulus(0.303, 0.306, 0.00338, groove),         # panel-ring grooves
        " ".join(panels),
        disc(0.300, 0.00345, 0.0001, field_ap),                                                # dark spoked field
        annulus(0.297, 0.300, 0.00347, "USE ST_RIM"),                                          # lit border line
        " ".join(spokes),
        " ".join(modules),
        disc(0.235, 0.0036, 0.0002, gun),                                                       # hub collar
        annulus(0.229, 0.233, 0.00362, gun_hi),                                                # collar bevel
        disc(0.2, 0.0037, 0.0001, "PBRAppearance { baseColor 0.02 0.022 0.026 roughness 0.4 metalness 0.2 }"),  # arc channel
        annulus(0.198, 0.201, 0.00372, "DEF ST_HALO " + led.format(i=2.2)),                    # collar inner edge glow
        arcs(STATION_OUTER_SEGMENTS, STATION_OUTER_RADIUS, 0.013, 0.0039, 0.0002, 6, "ST_OLED_{k}", led.format(i=3.0)),
        arcs(STATION_RING_SEGMENTS, STATION_RING_RADIUS, 0.013, 0.0039, 0.0002, 6, "ST_LED_{k}", led.format(i=2.8)),
        arcs(STATION_INNER_SEGMENTS, STATION_INNER_RADIUS, 0.011, 0.0039, 0.0002, 4, "ST_ILED_{k}", led.format(i=2.6)),
        annulus(0.086, 0.089, 0.00385, "DEF ST_CORE " + led.format(i=2.0)),                    # lit ring round the contacts
        disc(0.085, 0.0038, 0.0001, "PBRAppearance { baseColor 0.01 0.01 0.012 roughness 0.2 metalness 0.1 }"),  # contacts
        annulus(0.06, 0.062, 0.00385, gun_hi),
        pins,
    ])
    L.append(f"Pose {{ translation {_n(px)} {_n(py)} 0 rotation {_rot(HOME_STATION['yaw'])} children [ {ring} ] }}")
    L.append(f"DEF ST_RING_LIGHT PointLight {{ location {_n(px)} {_n(py)} 0.09 color 0.2 0.8 1 intensity 0 attenuation 0 0 5 "
             f"radius 1.1 castShadows FALSE }}")
    # RGB strips down the sides of the backdrop (in the old warm strips' place), one shared appearance driven with the ring
    L.append(" ".join(
        f"Pose {{ translation 5.908 {_n(py + sy * 0.475)} 0.73 children [ Shape {{ appearance "
        f"{'DEF ST_BACK_LED ' + led.format(i=1.6) if sy < 0 else 'USE ST_BACK_LED'} geometry Box {{ size 0.01 0.012 1.18 }} }} ] }}"
        for sy in (-1, 1)))
    # integrated LED accent lines along the inside of the deck's aluminium trim (room side and both ends), lit with the rim
    x0, x1, yb = _SX - 0.45 + 0.034, _SX + 0.45 - 0.04, 0.5 - 0.034
    L.append(" ".join(
        f"Pose {{ translation {_n(cx)} {_n(cy)} 0.0031 children [ Shape {{ appearance USE ST_RIM geometry Box {{ size {_n(sx)} {_n(sy)} 0.0002 }} }} ] }}"
        for cx, cy, sx, sy in ((x0, _SY, 0.004, 2 * yb), ((x0 + x1) / 2, _SY + yb, x1 - x0, 0.004), ((x0 + x1) / 2, _SY - yb, x1 - x0, 0.004))))
    # Charging monitor on the backdrop, above the parked robot's head (NAO is 0.58 m tall): a Robot so its Display can be
    # drawn by its own controller; the dock writes the measured state into customData (home_dock.HomeDock.publish).
    mw, mh = STATION_MONITOR_SIZE
    mx = 5.92 - 0.02 - 0.0125
    L.append(f'DEF ORBIT_STATION Robot {{ translation {_n(mx)} {_n(py)} {_n(STATION_MONITOR_Z)} rotation 0 0 1 3.14159 '
             f'name "home station monitor" controller "orbit_station" supervisor TRUE customData "" children [ '
             f'Shape {{ appearance PBRAppearance {{ baseColor 0.16 0.17 0.19 roughness 0.35 metalness 0.6 }} geometry Box {{ size 0.022 {_n(mw + 0.024)} {_n(mh + 0.024)} }} }} '
             f'Pose {{ translation 0.0112 0 0 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.02 0.02 0.025 roughness 0.15 metalness 0 }} '
             f'geometry Box {{ size 0.0004 {_n(mw + 0.012)} {_n(mh + 0.012)} }} }} ] }} '
             # the screen Shape is the Display's direct first child (Webots Display reference); the Display carries the
             # rotation that turns the Plane (normal +z) to face the room (+x), texture right = +y, up = +z
             f'Display {{ translation 0.0116 0 0 rotation 0.57735 0.57735 0.57735 2.0944 name "station display" '
             f'width {STATION_DISPLAY_PX[0]} height {STATION_DISPLAY_PX[1]} children [ '
             # black base colour: the room lights must not wash the screen out; the picture comes only from the emissive map.
             # filtering 5: trilinear, mipmapped and anisotropic sampling of the Display texture. filtering 0 (before
             # 2026-12-08) sampled the nearest texel with no mipmaps: blocky up close, shimmering and aliased from afar.
             f'Shape {{ appearance PBRAppearance {{ baseColor 0 0 0 roughness 0.35 metalness 0 '
             f'baseColorMap ImageTexture {{ filtering {STATION_TEXTURE_FILTERING} }} '
             f'emissiveColorMap ImageTexture {{ filtering {STATION_TEXTURE_FILTERING} }} emissiveIntensity 1.5 }} '
             f'geometry Plane {{ size {_n(mw)} {_n(mh)} }} }} ] }} ] }}')
    L.append(f"DEF HOME_STATION_LIGHT SpotLight {{ location 5.86 {_n(py)} 1.44 direction -0.3 0 -1 color 1 0.86 0.66 intensity 0.35 "
             f"attenuation 0 0 1 beamWidth 0.4 cutOffAngle 0.6 radius 3 castShadows FALSE }}")
    x, y, yaw = nao_start
    # standing on the 4 mm deck: lift the robot by the deck height so the soles rest on it instead of starting inside it
    z = NAO_STAND_Z + floor_z(x, y)
    L += [f'DEF NAO_CLEANING_BRUSH CleaningBrush {{ translation {x + 0.32 * math.cos(math.radians(yaw)):.3f} {y + 0.32 * math.sin(math.radians(yaw)):.3f} {floor_z(x + 0.32 * math.cos(math.radians(yaw)), y + 0.32 * math.sin(math.radians(yaw))) + 0.0005:.4f} rotation {_rot(yaw)} name "nao_cleaning_brush" mode "off" }}',
           "Nao {", f"  translation {x} {y} {z:.3f}", f"  rotation {_rot(yaw)}", '  name "orbit_nao"', '  controller "<extern>"', "  supervisor TRUE",
           # 640x480 top camera: at the default 160x120 a 2.5 cm box seen from the approach spot is only 3-4 pixels wide
           f"  cameraWidth {NAO_CAMERA_SIZE[0]}", f"  cameraHeight {NAO_CAMERA_SIZE[1]}",
           f"  rightHandSlot [ {_connector(HAND_CONNECTOR, 'active', HAND_CONNECTOR_OFFSET)} ]", "}", ""]
    return "\n".join(L)
