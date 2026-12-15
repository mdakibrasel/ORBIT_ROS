"""Live end-to-end test of voice input (fix log #76): spoken command -> robot motion in Webots.

The only part replaced is the microphone: each spoken command is synthesised with a Windows voice (System.Speech) and
handed to voice_chat exactly where MicrophoneRecorder.record() would return the recorded WAV. Everything after that is
the real voice_chat.main loop: Groq Whisper transcription, the room dialog, the chat model with the MCP tools, and the
MCP server (orbit_mcp_server.py, a subprocess) driving the live NAO. Speech output is off (--no-speak).

Evidence: the transcript of the voice loop (console.txt), the WAV files, and the MCP session log the server writes
(results_mcp/nao_session_*.jsonl, newest after the run): which tools ran and what they returned.

    python tools/live/voice_e2e_live.py           (Webots house open, no other ORBIT controller running)
Writes results_experiments/voice_e2e_<stamp>/.
"""
import contextlib, glob, io, json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scripts")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)
import voice_chat
import subprocess


def speak_to_wav(text, path):
    """Same synthesis as tools/live/voice_stt_live.py (not imported: that module runs its test on import)."""
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          f"$s.SetOutputToWaveFile('{path}'); $s.Speak('{text}'); $s.Dispose()")
    subprocess.run(["powershell", "-NoProfile", "-Command", ps], check=True, capture_output=True, timeout=60)

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join(ROOT, "results_experiments", f"voice_e2e_{STAMP}")
COMMANDS = ["Go to the kitchen.", "Where are you right now?"]


class WavRecorder:
    """Stands in for MicrophoneRecorder: returns the next synthesised WAV."""
    def __init__(self, *a, **k):
        self.queue = [open(p, "rb").read() for p in WAVS]

    def record(self):
        return self.queue.pop(0)


def main():
    os.makedirs(OUT, exist_ok=True)
    global WAVS
    WAVS = []
    for i, text in enumerate(COMMANDS):
        path = os.path.join(OUT, f"command_{i + 1}.wav")
        speak_to_wav(text, path); WAVS.append(path)
    before = set(glob.glob(os.path.join(ROOT, "results_mcp", "nao_session_*.jsonl")))
    voice_chat.MicrophoneRecorder = WavRecorder
    sys.stdin = io.StringIO("\n" * len(COMMANDS) + "quit\n")       # Enter = speak, once per command, then quit
    # a real file (not StringIO): voice_chat starts the MCP server as a subprocess that inherits stderr's file handle
    console_path = os.path.join(OUT, "console.txt")
    t0 = time.time()
    with open(console_path, "w", encoding="utf-8") as fh, contextlib.redirect_stdout(fh), contextlib.redirect_stderr(fh):
        code = voice_chat.main(["--provider", "groq", "--no-speak"])
    console = open(console_path, encoding="utf-8", errors="replace").read()
    new_logs = sorted(set(glob.glob(os.path.join(ROOT, "results_mcp", "nao_session_*.jsonl"))) - before)
    calls = []
    for p in new_logs:
        for line in open(p, encoding="utf-8"):
            try: e = json.loads(line)
            except ValueError: continue
            if e.get("event") == "call":
                calls.append({"tool": e["call"]["tool"], "args": e["call"].get("args"), "status": e.get("status"),
                              "message": str(e.get("message"))[:200], "data": e.get("data") if e["call"]["tool"] in ("go_to_room", "where_am_i", "get_pose") else None})
    heard = [l for l in console.splitlines() if l.startswith("you [speech")]
    answers = [l for l in console.splitlines() if l.startswith("NAO [")]
    summary = {"started_utc": STAMP, "exit_code": code, "wall_s": round(time.time() - t0, 1), "spoken": COMMANDS,
               "heard": heard, "answers": answers, "mcp_session_logs": [os.path.relpath(p, ROOT) for p in new_logs],
               "robot_calls": calls}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    print(json.dumps(summary, indent=1, default=str)[:4000]); print("OUT", OUT)


if __name__ == "__main__":
    main()
