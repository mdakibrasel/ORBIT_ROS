"""Room clarification and the house's kitchen/dining-area alias."""
from __future__ import annotations

import re
from . import house

ROOM_QUESTION = (
    "Which room: living room, kitchen, bedroom, or bathroom? "
    "The dining area is in the kitchen."
)
DINING_NOTE = "The dining area is in the kitchen."
_UNSPECIFIED_ROOM = re.compile(
    r"^(?:please\s+)?(?:go|walk|move|navigate)\s+to\s+(?:(?:the|a)\s+)?room(?:\s+please)?[.!?]*$",
    re.IGNORECASE,
)
_DINING_ROOM = re.compile(r"\bdining[\s_]+(?:room|area)\b", re.IGNORECASE)


def needs_room(instruction):
    return bool(_UNSPECIFIED_ROOM.fullmatch(instruction.strip()))


def normalize_dining(instruction):
    normalized, count = _DINING_ROOM.subn("kitchen", instruction)
    return normalized, bool(count)


def selected_room(text):
    name = re.sub(r"\s+", " ", text.strip().lower().strip(".!?").strip())
    if name.startswith("please "):
        name = name[7:]
    if name.endswith(" please"):
        name = name[:-7].strip()
    if name.startswith("the "):
        name = name[4:]
    if name in ("dining room", "dining area", "kitchen and dining"):
        return "kitchen", True
    name = name.replace(" ", "_")
    return (name, False) if name in house.ROOMS else (None, False)


class RoomDialog:
    def __init__(self):
        self.pending = False

    def resolve(self, text):
        if self.pending:
            room, dining = selected_room(text)
            if room:
                self.pending = False
                return f"go to the {room.replace('_', ' ')}", DINING_NOTE if dining else ""
            if needs_room(text):
                return None, ROOM_QUESTION
            self.pending = False
        if needs_room(text):
            self.pending = True
            return None, ROOM_QUESTION
        normalized, dining = normalize_dining(text)
        return normalized, DINING_NOTE if dining else ""
