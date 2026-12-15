"""Live check of the voice input layer without a microphone: spoken commands are synthesised with a Windows voice
(System.Speech), written as WAV and sent through voice_chat.Transcriber to the real transcription service (Groq Whisper by
default), exactly as recorded microphone audio would be. Only speech-to-text is checked; no robot tool is called and no
chat model is used.

    python tools/live/voice_stt_live.py

Output: results_experiments/voice_stt_<stamp>/ summary.json and the WAV files.
"""
import json, os, re, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scripts"))
try:
    from dotenv import load_dotenv; load_dotenv(os.path.join(ROOT, ".env"))
except ImportError:
    pass
from voice_chat import Transcriber

PHRASES = ["Go to the kitchen.", "Clean the living room.", "Move the red box from table one to table three.",
           "Stop the robot.", "Where are you right now?"]
out = os.path.join(ROOT, "results_experiments", "voice_stt_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)


def speak_to_wav(text, path):
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          f"$s.SetOutputToWaveFile('{path}'); $s.Speak('{text}'); $s.Dispose(); $s.Voice")
    subprocess.run(["powershell", "-NoProfile", "-Command", ps], check=True, capture_output=True, timeout=60)


def norm(t):
    return re.sub(r"[^a-z0-9 ]", "", t.lower().replace("1", "one").replace("3", "three")).split()


voice = subprocess.run(["powershell", "-NoProfile", "-Command", "Add-Type -AssemblyName System.Speech; "
                        "(New-Object System.Speech.Synthesis.SpeechSynthesizer).Voice.Name"],
                       capture_output=True, text=True).stdout.strip()
tr = Transcriber("groq", language=None)
rows = []
for i, text in enumerate(PHRASES):
    wav = os.path.join(out, f"phrase_{i}.wav")
    speak_to_wav(text, wav)
    t0 = time.monotonic()
    heard, lang = tr.transcribe_detailed(open(wav, "rb").read())
    want, got = norm(text), norm(heard)
    rows.append({"spoken": text, "heard": heard, "language": lang, "latency_s": round(time.monotonic() - t0, 2),
                 "exact_words": want == got, "word_recall": round(sum(w in got for w in want) / len(want), 2)})
    print(rows[-1], flush=True)
summary = {"voice": voice, "transcriber": tr.model, "url": tr.url, "phrases": rows,
           "all_exact": all(r["exact_words"] for r in rows)}
json.dump(summary, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
print("all exact:", summary["all_exact"], out)
