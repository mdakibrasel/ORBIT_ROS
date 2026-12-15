"""Optional local image-based object detection for the NAO top camera."""
from __future__ import annotations

import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MODEL_PATH = os.path.join(ROOT, "results_mcp", "yolov8n.pt")
# ORBIT_DETECTOR_MODEL selects other weights (e.g. the household detector trained by tools/vision/train_detector.py);
# unset, the stock COCO yolov8n is used as before.
MODEL_PATH = os.environ.get("ORBIT_DETECTOR_MODEL") or MODEL_PATH


# Colour name -> (hue ranges in degrees or None for colourless, min saturation, max saturation, min value, max value).
# Value is the brightest RGB channel (0-1). The six chocolate-box colours keep their original ranges.
COLOUR_SPECS = {
    "red": (((0, 18), (342, 360)), 0.38, 1.0, 0.18, 1.0),
    "orange": (((18, 42),), 0.6, 1.0, 0.18, 1.0),    # table wood is hue 26-29 at saturation <= 0.51 (live): keep above it
    "yellow": (((42, 75),), 0.38, 1.0, 0.18, 1.0),
    "green": (((75, 170),), 0.38, 1.0, 0.18, 1.0),
    "cyan": (((165, 200),), 0.30, 1.0, 0.18, 1.0),
    "blue": (((190, 260),), 0.38, 1.0, 0.18, 1.0),
    "purple": (((260, 330),), 0.38, 1.0, 0.18, 1.0),
    "magenta": (((285, 335),), 0.38, 1.0, 0.25, 1.0),
    "pink": (((300, 360), (0, 10)), 0.15, 0.55, 0.6, 1.0),
    "brown": (((5, 45),), 0.35, 1.0, 0.12, 0.6),
    "white": (None, 0.0, 0.12, 0.85, 1.0),
    "grey": (None, 0.0, 0.12, 0.3, 0.85),
    "black": (None, 0.0, 1.0, 0.0, 0.18),
}
COLOUR_SPECS["gray"] = COLOUR_SPECS["grey"]
COLOUR_SPECS["violet"] = COLOUR_SPECS["purple"]


def _hex_spec(text):
    """A spec around a #rrggbb colour: its hue +-18 degrees, or its brightness for a near-grey colour."""
    r, g, b = (int(text[i:i + 2], 16) / 255 for i in (1, 3, 5))
    hi, lo = max(r, g, b), min(r, g, b)
    sat = (hi - lo) / hi if hi > 0 else 0.0
    if sat < 0.2 or hi < 0.18:
        return None, 0.0, 0.2, max(0.0, hi - 0.15), min(1.0, hi + 0.15)
    d = hi - lo
    h = (60 * (((g - b) / d) % 6) if hi == r else 60 * ((b - r) / d + 2) if hi == g else 60 * ((r - g) / d + 4))
    lo_h, hi_h = h - 18, h + 18
    hues = ((lo_h % 360, 360), (0, hi_h)) if lo_h < 0 else ((lo_h, 360), (0, hi_h % 360)) if hi_h > 360 else ((lo_h, hi_h),)
    return hues, max(0.2, sat - 0.35), 1.0, max(0.1, hi - 0.4), 1.0


def colour_spec(colour):
    name = str(colour).strip().lower()
    if name in COLOUR_SPECS:
        return COLOUR_SPECS[name]
    if len(name) == 7 and name.startswith("#") and all(c in "0123456789abcdef" for c in name[1:]):
        return _hex_spec(name)
    raise ValueError(f"unsupported colour {colour!r}: use one of {', '.join(sorted(COLOUR_SPECS))} or #rrggbb")


def colour_mask(colour, hue, saturation, value):
    """Pixels of `colour` given per-pixel hue (degrees), saturation and value arrays."""
    import numpy as np
    hues, s_min, s_max, v_min, v_max = colour_spec(colour)
    mask = (saturation >= s_min) & (saturation <= s_max) & (value >= v_min) & (value <= v_max)
    if hues is not None:
        hue_match = np.zeros_like(mask)
        for low, high in hues:
            hue_match |= (hue >= low) & (hue <= high)
        mask &= hue_match
    return mask


class CameraDetector:
    def __init__(self):
        self._model = None

    def detect_box_colours(self, png, colours):
        """Find compact, box-like regions of the given colours (any name in COLOUR_SPECS or a #rrggbb value) without
        loading the YOLO model."""
        try:
            import numpy as np
            from PIL import Image
        except ImportError as exc:
            raise RuntimeError("image colour detection dependencies missing; install requirements-vision.txt") from exc
        try:
            with Image.open(io.BytesIO(png)) as source:
                image = source.convert("RGB")
        except (OSError, ValueError) as exc:
            raise ValueError(f"invalid camera image: {exc}") from exc

        width, height = image.size
        rgb = np.asarray(image, dtype=np.float32) / 255.0
        red, green, blue = rgb[..., 0], rgb[..., 1], rgb[..., 2]
        maximum, minimum = rgb.max(axis=2), rgb.min(axis=2)
        delta = maximum - minimum
        hue = np.zeros_like(maximum)
        non_gray = delta > 1e-6
        is_red = (maximum == red) & non_gray
        is_green = (maximum == green) & non_gray
        is_blue = (maximum == blue) & non_gray
        hue[is_red] = ((green - blue)[is_red] / delta[is_red]) % 6
        hue[is_green] = (blue - red)[is_green] / delta[is_green] + 2
        hue[is_blue] = (red - green)[is_blue] / delta[is_blue] + 4
        hue *= 60
        saturation = np.divide(delta, maximum, out=np.zeros_like(delta), where=maximum > 0)
        detections = []
        min_area = max(10, width * height // 20000)
        max_area = max(24, width * height * 0.02)
        for colour in colours:
            mask = colour_mask(colour, hue, saturation, maximum)
            # the gold ribbon crossing each box splits its colour into strips; close gaps up to about the ribbon width
            mask = _close(mask, max(1, round(width / 110)))
            ys, xs = np.nonzero(mask)
            visited = np.zeros_like(mask)
            for seed_y, seed_x in zip(ys, xs):
                seed_y, seed_x = int(seed_y), int(seed_x)
                if visited[seed_y, seed_x]:
                    continue
                visited[seed_y, seed_x] = True
                stack = [(seed_y, seed_x)]
                area = 0
                min_x = max_x = seed_x
                min_y = max_y = seed_y
                while stack:
                    y, x = stack.pop()
                    area += 1
                    min_x, max_x = min(min_x, x), max(max_x, x)
                    min_y, max_y = min(min_y, y), max(max_y, y)
                    for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1),
                                   (y - 1, x - 1), (y - 1, x + 1), (y + 1, x - 1), (y + 1, x + 1)):
                        if 0 <= ny < height and 0 <= nx < width and mask[ny, nx] and not visited[ny, nx]:
                            visited[ny, nx] = True
                            stack.append((ny, nx))
                box_width, box_height = max_x - min_x + 1, max_y - min_y + 1
                fill = area / (box_width * box_height)
                aspect = box_width / box_height
                if (area >= min_area and area <= max_area and box_width >= 4 and box_height >= 3
                        and 0.55 <= aspect <= 2.5 and fill >= 0.65):
                    detections.append({"colour": colour, "bbox_xyxy": [min_x, min_y, max_x + 1, max_y + 1],
                                       "pixel_area": area, "fill_ratio": round(fill, 3)})
        detections.sort(key=lambda detection: detection["pixel_area"], reverse=True)
        return {"source": "nao_top_camera", "perception": "image", "method": "colour segmentation",
                "image_width": width, "image_height": height, "detections": detections}

    def detect(self, png):
        if not os.path.isfile(MODEL_PATH):
            raise RuntimeError("YOLO model not found; follow the camera detection setup in README.md")
        # MCP stdio must contain protocol messages only, including during model loading.
        with contextlib.redirect_stdout(sys.stderr):
            try:
                from PIL import Image
                from ultralytics import YOLO
                from ultralytics.utils.events import events
            except ImportError as exc:
                raise RuntimeError("YOLO dependencies missing; install requirements-vision.txt") from exc
            events.enabled = False
            with Image.open(io.BytesIO(png)) as source:
                image = source.convert("RGB")
            if self._model is None:
                self._model = YOLO(MODEL_PATH)
            result = self._model.predict(source=image, device="cpu", verbose=False)[0]
        detections = []
        for box in result.boxes:
            detections.append({
                "label": result.names[int(box.cls.item())],
                "confidence": round(float(box.conf.item()), 4),
                "bbox_xyxy": [round(float(value), 2) for value in box.xyxy[0].tolist()],
            })
        return {"source": "nao_top_camera", "perception": "image", "model": os.path.splitext(os.path.basename(MODEL_PATH))[0],
                "image_width": image.width, "image_height": image.height, "detections": detections}


def _shift(mask, dy, dx):
    import numpy as np
    out = np.zeros_like(mask)
    h, w = mask.shape
    out[max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] = mask[max(0, -dy):h + min(0, -dy), max(0, -dx):w + min(0, -dx)]
    return out


def _close(mask, gap):
    """Binary closing with a (2*gap+1)-pixel square: fills gaps up to 2*gap pixels without growing the blobs."""
    grown = mask.copy()
    for dy in range(-gap, gap + 1):
        for dx in range(-gap, gap + 1):
            grown |= _shift(mask, dy, dx)
    closed = grown.copy()
    for dy in range(-gap, gap + 1):
        for dx in range(-gap, gap + 1):
            closed &= _shift(grown, dy, dx)
    return closed
