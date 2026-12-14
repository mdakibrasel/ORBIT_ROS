"""Verified Webots screenshot capture and evidence metadata.

This module uses the already-connected Webots Supervisor. It never creates a
second controller and never uses fake or reconstructed images.
"""
from __future__ import annotations

import json
import os
import struct
import time
import binascii
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # repository root (was orbit_ros/, 2026-12-04)
CATEGORIES = (
    "01_Webots_Environment",
    "02_System_Architecture",
    "03_Robot_Execution",
    "04_Task_Execution",
    "05_Safety_and_Recovery",
    "06_Benchmark_Results",
    "07_Isaac_Sim",
)
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


class ScreenshotError(RuntimeError):
    """Raised when a genuine Webots image cannot be captured or validated."""


def ensure_evidence_dirs(root=ROOT):
    root = os.path.abspath(root)
    for category in CATEGORIES:
        os.makedirs(os.path.join(root, "screenshots", category), exist_ok=True)
        os.makedirs(os.path.join(root, "metadata", category), exist_ok=True)
    for name in ("logs", "benchmarks", "manifests"):
        os.makedirs(os.path.join(root, name), exist_ok=True)
    return root


def _safe(value, fallback="capture"):
    text = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(value or "").strip())
    return text[:80] or fallback


def _metadata_text(name, value):
    if value is None:
        return None
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    return value.strip() or None


def validate_png(path):
    """Validate PNG structure, dimensions and integrity without third-party packages."""
    with open(path, "rb") as stream:
        data = stream.read()
    if data[:8] != PNG_SIGNATURE:
        raise ScreenshotError(f"not a PNG file: {path}")
    offset = 8
    saw_header = False
    saw_data = False
    saw_end = False
    width = height = 0
    while offset < len(data):
        if offset + 12 > len(data):
            raise ScreenshotError(f"truncated PNG chunk: {path}")
        length = struct.unpack(">I", data[offset:offset + 4])[0]
        chunk_type = data[offset + 4:offset + 8]
        chunk_end = offset + 12 + length
        if chunk_end > len(data):
            raise ScreenshotError(f"truncated PNG data: {path}")
        chunk_data = data[offset + 8:offset + 8 + length]
        stored_crc = struct.unpack(">I", data[offset + 8 + length:chunk_end])[0]
        if binascii.crc32(chunk_type + chunk_data) & 0xffffffff != stored_crc:
            raise ScreenshotError(f"invalid PNG chunk checksum: {path}")
        if not saw_header:
            if chunk_type != b"IHDR" or length != 13:
                raise ScreenshotError(f"PNG must begin with IHDR: {path}")
            saw_header = True
            width, height = struct.unpack(">II", chunk_data[:8])
            if width <= 0 or height <= 0:
                raise ScreenshotError(f"PNG dimensions are invalid: {path}")
        elif chunk_type == b"IDAT":
            saw_data = True
        elif chunk_type == b"IEND":
            if length != 0:
                raise ScreenshotError(f"invalid PNG IEND chunk: {path}")
            saw_end = True
            offset = chunk_end
            break
        offset = chunk_end
    if not saw_header:
        raise ScreenshotError(f"PNG has no valid IHDR: {path}")
    if not saw_data:
        raise ScreenshotError(f"PNG has no image data: {path}")
    if not saw_end or offset != len(data):
        raise ScreenshotError(f"PNG has no valid IEND terminator: {path}")
    return {"width": width, "height": height, "bytes": os.path.getsize(path)}


def _simulation_time(supervisor):
    try:
        return float(supervisor.getTime())
    except (AttributeError, RuntimeError, TypeError, ValueError):
        return None


def capture_supervisor(supervisor, output_path, quality=90):
    """Export one genuine Webots Supervisor image and validate the PNG."""
    exporter = getattr(supervisor, "exportImage", None)
    if not callable(exporter):
        raise ScreenshotError("installed Webots Supervisor has no exportImage API")
    output_path = os.path.abspath(os.fspath(output_path))
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    try:
        exporter(output_path, int(quality))
    except (OSError, RuntimeError, TypeError, ValueError) as exc:
        raise ScreenshotError(f"Webots exportImage failed: {exc}") from exc
    try:
        return validate_png(output_path)
    except (OSError, struct.error) as exc:
        raise ScreenshotError(f"captured PNG could not be read: {exc}") from exc


def capture_session(session, category="01_Webots_Environment", scenario="manual",
                    instruction=None, tool=None, execution_status="NOT TESTED",
                    result=None, label="webots", llm_provider=None, llm_model=None,
                    experiment_id=None):
    """Capture a live Webots frame and write its sidecar metadata."""
    if category not in CATEGORIES:
        raise ValueError(f"unknown evidence category: {category}")
    if getattr(session, "sim", None) != "webots":
        raise ScreenshotError("live screenshot requires HumanoidSession(sim='webots')")
    backend = session.nao
    backend_class = backend.__class__
    if backend_class.__name__ != "WebotsNao" or backend_class.__module__ != "orbit_ros.nao.humanoid":
        raise ScreenshotError("live screenshot requires a real WebotsNao backend")
    experiment_id = _metadata_text("experiment_id", experiment_id) or uuid.uuid4().hex
    llm_provider = _metadata_text("llm_provider", llm_provider)
    llm_model = _metadata_text("llm_model", llm_model)
    root = ensure_evidence_dirs()
    stamp = time.strftime("%Y%m%dT%H%M%S", time.gmtime()) + f"{time.time_ns() % 1000000:06d}Z"
    stem = f"{stamp}_{_safe(scenario)}_{_safe(label)}"
    image_path = os.path.join(root, "screenshots", category, stem + ".png")
    metadata_path = os.path.join(root, "metadata", category, stem + ".json")
    backend = session.nao
    supervisor = getattr(backend, "sup", None)
    if supervisor is None:
        raise ScreenshotError("live Webots Supervisor is unavailable")
    image_info = capture_supervisor(supervisor, image_path)
    try:
        pose = session._pose()
    except Exception:
        pose = None
    metadata = {
        "schema": "orbit.screenshot_metadata/v1",
        "screenshot": os.path.relpath(image_path, root),
        "timestamp": stamp,
        "experiment_id": experiment_id,
        "scenario": scenario,
        "instruction": instruction,
        "llm_provider": llm_provider,
        "llm_model": llm_model,
        "mcp_tool": tool,
        "execution_status": execution_status,
        "robot_pose": pose,
        "simulation_time_s": _simulation_time(supervisor),
        "capture_method": "Webots Supervisor.exportImage",
        "source": "live Webots Supervisor",
        "result": result,
        "image": image_info,
    }
    with open(metadata_path, "w", encoding="utf-8") as stream:
        json.dump(metadata, stream, indent=2, ensure_ascii=False, default=str)
    return {
        "status": "ok",
        "screenshot": image_path,
        "metadata": metadata_path,
        "data": metadata,
    }


def export_manifest(root=ROOT):
    """Index existing screenshot metadata without altering or deleting evidence."""
    root = ensure_evidence_dirs(root)
    records = []
    metadata_root = os.path.join(root, "metadata")
    for category in CATEGORIES:
        directory = os.path.join(metadata_root, category)
        for name in sorted(os.listdir(directory)):
            if not name.lower().endswith(".json"):
                continue
            path = os.path.join(directory, name)
            try:
                with open(path, "r", encoding="utf-8") as stream:
                    records.append(json.load(stream))
            except (OSError, ValueError):
                continue
    path = os.path.join(root, "manifests", "screenshot_manifest.json")
    with open(path, "w", encoding="utf-8") as stream:
        json.dump({"schema": "orbit.screenshot_manifest/v1", "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                   "count": len(records), "records": records}, stream, indent=2, ensure_ascii=False)
    return {"status": "ok", "count": len(records), "path": path}
