"""One multilingual conversation pipeline for typed and spoken commands (orbit_chat.py and voice_chat.py share it).

Flow of every utterance, whatever its source:

    text (typed, or the speech transcript and Whisper's detected language)
      -> Conversation.handle()
         - the language model reads it with the whole conversation so far (follow-ups, "do it again", "now the blue one")
         - it understands free phrasing, informal speech, misspellings and mixed languages, and identifies the language
         - it either calls the robot's MCP tools (registry + safety guard + verification, as before) or asks one
           clarifying question when the request is ambiguous; it never guesses a robot action
         - its final answer starts with a language tag [lang=xx] (ISO 639-1), which is stripped here
      -> (answer, language) -> printed, and spoken in that language by voice_chat.Speaker

Language identification is done by the language model, which also handles Latin-script languages and mixed sentences
that a character-set heuristic cannot. For speech, Whisper's own detection is passed in as a hint. script_language()
is a cheap fallback for when the model omits the tag.
"""
from __future__ import annotations

import json
import re

LANG_TAG = re.compile(r"^\s*\[lang\s*=\s*([a-zA-Z]{2,3})(?:-[A-Za-z]{2,4})?\]\s*", re.IGNORECASE)

# Whisper reports a language name; the rest of the pipeline uses ISO 639-1 codes.
WHISPER_LANGUAGES = {
    "english": "en", "bengali": "bn", "bangla": "bn", "hindi": "hi", "urdu": "ur", "arabic": "ar", "turkish": "tr",
    "hungarian": "hu", "german": "de", "french": "fr", "spanish": "es", "italian": "it", "portuguese": "pt",
    "dutch": "nl", "russian": "ru", "ukrainian": "uk", "polish": "pl", "chinese": "zh", "japanese": "ja",
    "korean": "ko", "persian": "fa", "indonesian": "id", "malay": "ms", "vietnamese": "vi", "thai": "th",
    "greek": "el", "swedish": "sv", "norwegian": "no", "danish": "da", "finnish": "fi", "czech": "cs",
    "romanian": "ro", "hebrew": "he", "tamil": "ta", "telugu": "te", "nepali": "ne", "punjabi": "pa",
    "marathi": "mr", "gujarati": "gu", "kannada": "kn", "malayalam": "ml", "swahili": "sw", "tagalog": "tl",
}

# Unicode ranges that identify a language (or a small family) from the script alone.
_SCRIPTS = [((0x0980, 0x09FF), "bn"), ((0x0900, 0x097F), "hi"), ((0x0600, 0x06FF), "ar"), ((0x0400, 0x04FF), "ru"),
            ((0x0370, 0x03FF), "el"), ((0x0590, 0x05FF), "he"), ((0x0E00, 0x0E7F), "th"), ((0xAC00, 0xD7AF), "ko"),
            ((0x3040, 0x30FF), "ja"), ((0x4E00, 0x9FFF), "zh"), ((0x0B80, 0x0BFF), "ta"), ((0x0A00, 0x0A7F), "pa")]


def whisper_code(name):
    """ISO 639-1 code for Whisper's language name (or a code it already returned); None when unknown."""
    if not name: return None
    name = str(name).strip().lower()
    return name if re.fullmatch(r"[a-z]{2}", name) else WHISPER_LANGUAGES.get(name)


def script_language(text):
    """The language a non-Latin script points to (the most frequent one), or None for Latin or empty text."""
    counts = {}
    for ch in text:
        cp = ord(ch)
        for (lo, hi), code in _SCRIPTS:
            if lo <= cp <= hi:
                counts[code] = counts.get(code, 0) + 1
                break
    if not counts: return None
    # Japanese text mixes kana with kanji (CJK ideographs): any kana means Japanese.
    if "ja" in counts: return "ja"
    return max(counts, key=counts.get)


def split_language_tag(answer, fallback="en"):
    """('answer without its tag', 'xx'): the model's [lang=xx] tag, else the script of the answer, else fallback."""
    answer = answer or ""
    m = LANG_TAG.match(answer)
    if m:
        return answer[m.end():].strip(), m.group(1).lower()[:2]
    return answer.strip(), script_language(answer) or fallback


CONVERSATION_RULES = """
Conversation rules (typed and spoken input share them):
- People talk to you naturally, in any language, possibly mixing languages in one sentence, with informal phrasing,
  accents rendered by speech recognition, and spelling mistakes. Work out what they mean; never require fixed commands.
- Spoken input arrives as "[speech, recognised language: xx] <transcript>". The transcript may contain recognition
  errors: read it by meaning and sound, not letter by letter.
- Always answer in the language the user used in their latest message (for a mixed sentence, the language most of it is
  in). Robot names, colours, numbers and tool names may stay as they are.
- Start EVERY final answer with the tag [lang=xx], where xx is the ISO 639-1 code of the language you answer in, e.g.
  "[lang=bn] ...", "[lang=en] ...". The tag is removed before the user sees or hears the answer.
- Keep track of the conversation: "again", "the other one", "now table 4", "bring it back" refer to earlier turns and
  to what the robot did. Resolve them from the history and from tool results.
- If a request is ambiguous (which box, which table, which room, unclear amount or direction) or you are not sure what
  was said, do NOT call any robot tool: ask one short clarifying question in the user's language. Never guess an action.
- Talking is not acting. Questions, small talk, explanations and opinions get a real, thoughtful answer in words with NO
  robot tool call. Call a physical tool (walking, arms, transfers, cleaning, motions) only when the user asks the robot
  to do something. If it is unclear whether they want an action or just information, ask before moving.
- Read-only tools (pose, look, object_locations, recall_memory, scene descriptions) may be used to answer questions about
  what the robot sees, where it is or what it remembers. Never describe observations, positions or completed tasks you
  did not get from a tool result in this conversation; say plainly when you do not know or cannot check.
- Where an object is: object_locations answers from measurement and memory for every box at once, without moving.
  Camera tools only see what is in front of the robot now; use them to look, not to say where something is.
- Talk to people in plain words: never read tool names, function names or JSON to the user.
- Say when you are unsure or did not understand, explain what is unclear, and ask a relevant follow-up question.
- During and after a task, tell the user in natural language what you decided, what the robot did, its progress, and any
  error or refusal, exactly as the tool results report it.
- After acting, report what really happened from the tool results (status, failures), briefly. Spoken answers are read
  aloud, so keep them to one to three sentences without lists, markup or coordinates unless asked.
""".strip()


class Conversation:
    """Shared by typed and spoken input: one history, one language model, one MCP connection to the robot.

    mode "stepwise": the model calls the robot tools itself, turn by turn, with the full conversation history.
    mode "plan": the model first turns the utterance (with the history) into one standalone English instruction or a
    clarifying question; the server-side meta-tool loop (plan_and_execute) runs it; the model then reports the result in
    the user's language.
    mode "auto" (default): one routing call decides between talking (a reply, no tool), a question about the robot or the
    house (the stepwise loop restricted to READ-ONLY tools: it cannot move anything) and a physical task (the
    plan-conditioned meta-tool loop: plan before acting, scratchpad, verified steps, replanning, loop and drift guards)."""

    # Tools that only read: sensing tools of the robot plus the server's memory/status readers. Nothing here moves.
    READ_ONLY = frozenset(("get_pose", "object_locations", "scan_obstacles", "look", "describe_view", "detect_objects",
                           "search_visible_object", "choose_box_colour", "motion_stop_status", "get_joint_positions",
                           "motion_accuracy", "verify_task", "verify_cleaning", "clean_status", "recall_memory",
                           "task_memory", "get_task_status", "list_skills", "explain_last_run", "get_metrics",
                           "scene_graph", "stop_robot"))

    ALWAYS_TOOLS = ("get_pose", "stop_robot")
    MAX_SELECTED = 8
    OLD_TOOL_RESULT_CHARS = 300

    def __init__(self, model, mcp, tools, mode="stepwise", memory=False, out=print, history_turns=20, select_tools=True):
        self.model, self.mcp, self.tools, self.mode, self.memory, self.out = model, mcp, tools, mode, memory, out
        base = (mcp.instructions if mcp is not None else "") or "You control a robot through the given tools."
        self.system = {"role": "system", "content": base + "\n\n" + CONVERSATION_RULES}
        self.messages = [self.system]
        self.history_turns = history_turns
        self.last_language = "en"
        # Per-turn tool selection keeps each request small: the full catalogue (100+ tools, ~12k tokens of schemas) does
        # not fit a free-tier per-minute token budget (Groq: 8k). The model itself picks the tools from a one-line
        # catalogue, so selection works in every language (keyword retrieval would not).
        self.select = select_tools and len(tools) > self.MAX_SELECTED + len(self.ALWAYS_TOOLS)
        self.catalogue = "\n".join(f"{t['function']['name']}: {self._first_sentence(t['function'].get('description', ''))}"
                                    for t in tools)
        self.last_selection = None
        self.last_route = None

    @staticmethod
    def _first_sentence(text, limit=80):
        text = " ".join(str(text).split())
        cut = re.split(r"(?<=[.;:])\s", text, maxsplit=1)[0]
        return (cut[:limit - 1] + "…") if len(cut) > limit else cut

    SELECT = ("You route requests for a home robot. From the catalogue, pick the tools that may be needed to handle the "
              "user's LATEST message (any language; use the conversation for follow-ups). Reply with JSON only: "
              "{\"tools\": [\"name\", ...]} with at most %d names, most important first; [] when the message needs no "
              "robot tool (small talk, a general question, or a clarifying question back).")

    def _tools_for(self, content):
        if not self.select:
            return self.tools
        recent = [m for m in self.messages[1:] if m.get("role") in ("user", "assistant") and m.get("content")][-4:]
        convo = "\n".join(f"{m['role']}: {str(m['content'])[:200]}" for m in recent)
        prompt = [{"role": "system", "content": self.SELECT % self.MAX_SELECTED + "\n\nCatalogue:\n" + self.catalogue},
                  {"role": "user", "content": (f"Conversation so far:\n{convo}\n\n" if convo else "") + f"Latest message: {content}"}]
        names = []
        try:
            raw = self.model.ask(prompt, []).get("content") or ""
            m = re.search(r"\{.*\}", raw, re.DOTALL)
            names = [n for n in (json.loads(m.group(0)).get("tools") or []) if isinstance(n, str)] if m else []
        except (ValueError, AttributeError, RuntimeError):
            names = []
        wanted = list(dict.fromkeys(list(self.ALWAYS_TOOLS) + names[:self.MAX_SELECTED]))
        chosen = [t for t in self.tools if t["function"]["name"] in wanted]
        self.last_selection = [t["function"]["name"] for t in chosen]
        return chosen

    # ------------------------------------------------------------------------------------------------------ utterance
    def handle(self, text, source="text", heard_language=None):
        """One utterance -> (answer, language code). heard_language: Whisper's detection for speech."""
        text = (text or "").strip()
        if not text:
            return "", self.last_language
        hint = whisper_code(heard_language) if source == "speech" else None
        content = f"[speech, recognised language: {hint or 'unknown'}] {text}" if source == "speech" else text
        if self.mode in ("plan", "auto"):
            answer = self._plan_mode(content)
        else:
            from orbit_chat import run_turn
            answer = run_turn(self.model, self.mcp, self.messages, self._tools_for(content), content, memory=self.memory, out=self.out)
        fallback = hint or script_language(text) or self.last_language
        answer, language = split_language_tag(answer, fallback)
        self._trim()
        self.last_language = language
        return answer, language

    # ------------------------------------------------------------------------------------------------------ plan mode
    RESOLVE = ("Turn the user's latest message, using the conversation so far, into ONE standalone robot instruction in "
               "English that the planner can execute (resolve references like 'again' or 'the other one'). Reply with JSON "
               "only: {\"language\": \"xx\", \"instruction\": \"...\"} or, if it is ambiguous or not a robot task, "
               "{\"language\": \"xx\", \"reply\": \"<clarifying question or answer in the user's language>\"}.")

    ROUTE = ("Route the user's latest message for a home robot, using the conversation so far. Reply with JSON only, one of: "
             "(1) {\"language\": \"xx\", \"reply\": \"...\"} for small talk, a general question, an opinion, or a clarifying "
             "question when the request is ambiguous (which box/table/room?), written in the user's language; "
             "(2) {\"language\": \"xx\", \"question\": \"...\"} for a question that needs the robot's current state, view, "
             "memory or object locations (answered with read-only tools, nothing moves); "
             "(3) {\"language\": \"xx\", \"instruction\": \"...\"} when the user asks the robot to DO something physical: "
             "ONE standalone English instruction with references like 'again' or 'the other one' resolved. "
             "xx is the ISO 639-1 code of the language the user wrote or spoke in.")

    def _plan_mode(self, content):
        from orbit_chat import plan_turn
        self.messages.append({"role": "user", "content": content})
        prompt = self.ROUTE if self.mode == "auto" else self.RESOLVE
        resolved = self.model.ask(self.messages + [{"role": "system", "content": prompt}], [])
        raw = (resolved.get("content") or "").strip()
        m = re.search(r"\{.*\}", raw, re.DOTALL)
        try:
            decision = json.loads(m.group(0)) if m else {}
        except ValueError:
            decision = {}
        language = str(decision.get("language") or "en")[:2].lower()
        if self.mode == "auto" and decision.get("question") and not decision.get("instruction"):
            from orbit_chat import run_turn
            self.messages.pop()                    # run_turn appends the user message itself
            tools = [t for t in self._tools_for(content) if t["function"]["name"] in self.READ_ONLY] or                     [t for t in self.tools if t["function"]["name"] in ("get_pose", "object_locations")]
            self.last_route = "question"
            return run_turn(self.model, self.mcp, self.messages, tools, content, memory=self.memory, out=self.out)
        if decision.get("reply") or not decision.get("instruction"):
            self.last_route = "reply"
            reply = decision.get("reply") or raw or "Could you say that again?"
            self.messages.append({"role": "assistant", "content": f"[lang={language}] {reply}"})
            return f"[lang={language}] {reply}"
        self.last_route = "instruction"
        self.out(f"  [plan] instruction: {decision['instruction']}")
        result = plan_turn(self.mcp, decision["instruction"])
        self.messages.append({"role": "system", "content": f"Robot result for '{decision['instruction']}': {result}"})
        report = self.model.ask(self.messages + [{"role": "system", "content":
                                f"Tell the user briefly what happened, in language '{language}', starting with [lang={language}]."}], [])
        answer = report.get("content") or f"[lang={language}] {result}"
        self.messages.append({"role": "assistant", "content": answer})
        return answer

    # ------------------------------------------------------------------------------------------------------ history
    def _trim(self):
        """Keep the system prompt and the last history_turns user turns (whole turns, so tool calls stay paired); tool
        results of earlier turns are shortened (the answers that used them stay whole)."""
        users = [i for i, m in enumerate(self.messages) if m.get("role") == "user"]
        last_user = users[-1] if users else len(self.messages)
        for m in self.messages[:last_user]:
            if m.get("role") == "tool" and len(str(m.get("content", ""))) > self.OLD_TOOL_RESULT_CHARS:
                m["content"] = str(m["content"])[:self.OLD_TOOL_RESULT_CHARS] + " …(shortened)"
        if len(users) > self.history_turns:
            cut = users[-self.history_turns]
            self.messages[:] = [self.system] + self.messages[cut:]
