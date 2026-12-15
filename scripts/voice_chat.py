r"""Multilingual conversational voice and text interface for ORBIT-ROS.

Audio is only an input/output layer. Speech is transcribed by Whisper (automatic language detection), and the transcript
with its detected language goes through the SAME Conversation pipeline as typed text (orbit_ros/nao/conversation.py):
one history, one language model, the MCP server's registry, safety guard and verification. Answers come back in the
user's language and are spoken with a local Windows voice for that language, or with OpenAI speech when no local
voice is installed (most non-English languages on a default Windows).

In the same session you can speak (press Enter on an empty line to start recording, Enter again to stop) or type a
command at the prompt.

Windows quick start:
    .venv\Scripts\python.exe scripts/voice_chat.py --provider groq --mode plan

The microphone recorder requires sounddevice. Groq transcription uses the
OpenAI-compatible /audio/transcriptions endpoint. Text-to-speech uses the
Windows PowerShell System.Speech fallback, so no TTS package is required.
"""
from __future__ import annotations

import argparse
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import wave
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # repository root (orbit_ros, orbit_mcp_server)
import urllib.error
import urllib.request

from orbit_chat import (
    BASE_URLS,
    ChatModel,
    McpConnection,
    load_env,
    openai_tools,
    plan_turn,
    run_turn,
    view_turn,
)
from orbit_ros.nao.conversation import Conversation, script_language, whisper_code
from orbit_ros.nao.room_requests import RoomDialog


class VoiceError(RuntimeError):
    """A user-actionable microphone, transcription, or speech-output error."""


def _configure_console_output():
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is not None:
            reconfigure(errors="backslashreplace")


class MicrophoneRecorder:
    def __init__(self, sample_rate=16000, channels=1, max_seconds=30):
        self.sample_rate = sample_rate
        self.channels = channels
        self.max_seconds = max_seconds
        try:
            import sounddevice as sd
        except ImportError as exc:
            raise VoiceError(
                "Microphone support requires sounddevice. Install optional voice dependencies "
                "with: python -m pip install sounddevice"
            ) from exc
        self._sd = sd

    def record(self):
        print(f"[voice] listening for up to {self.max_seconds}s; press Enter when finished", file=sys.stderr)
        try:
            recording = self._sd.rec(
                int(self.max_seconds * self.sample_rate),
                samplerate=self.sample_rate,
                channels=self.channels,
                dtype="int16",
                blocking=False,
            )
            input()
            self._sd.stop()
            self._sd.wait()
        except (KeyboardInterrupt, EOFError):
            self._sd.stop()
            raise VoiceError("Listening cancelled; no command was sent to the robot.") from None
        except Exception as exc:
            self._sd.stop()
            raise VoiceError(f"Microphone recording failed: {exc}") from exc
        return _wav_bytes(recording, self.sample_rate, self.channels)


def _wav_bytes(samples, sample_rate, channels):
    raw = samples.tobytes()
    buf = io.BytesIO()
    with wave.open(buf, "wb") as out:
        out.setnchannels(channels)
        out.setsampwidth(2)
        out.setframerate(sample_rate)
        out.writeframes(raw)
    return buf.getvalue()


class Transcriber:
    def __init__(self, provider, model=None, api_key=None, base_url=None, timeout=90, language=None):
        if provider not in ("groq", "openai"):
            raise VoiceError("Voice transcription currently supports --transcriber groq or openai.")
        if language is not None:
            if not isinstance(language, str):
                raise VoiceError("Transcription language must be a two-letter ISO-639-1 code.")
            language = language.strip().lower()
            if language and not re.fullmatch(r"[a-z]{2}", language):
                raise VoiceError(
                    "Transcription language must be a two-letter ISO-639-1 code, such as bn, tr, or hu."
                )
        env_key = "GROQ_API_KEY" if provider == "groq" else "OPENAI_API_KEY"
        self.key = api_key or os.getenv(env_key, "")
        if not self.key:
            raise VoiceError(f"Set {env_key} in .env before starting voice mode.")
        self.provider = provider
        self.model = model or os.getenv(
            "GROQ_TRANSCRIBER_MODEL" if provider == "groq" else "OPENAI_TRANSCRIBER_MODEL",
            "whisper-large-v3-turbo" if provider == "groq" else "gpt-4o-mini-transcribe",
        )
        root = base_url or BASE_URLS[provider]
        self.url = root.rstrip("/") + "/audio/transcriptions"
        self.timeout = timeout
        self.language = language or None

    response_format = "verbose_json"           # includes the detected language

    def transcribe(self, audio):
        """The transcript text (see transcribe_detailed for the detected language too)."""
        return self.transcribe_detailed(audio)[0]

    def transcribe_detailed(self, audio):
        """(transcript, detected language, e.g. 'bengali'). With expected languages (ORBIT_VOICE_LANGUAGES, e.g.
        "en,bn,tr,hu") and no fixed --language: when Whisper's own detection is not one of them -- it confuses close
        languages, e.g. Bengali heard as Hindi -- the audio is transcribed again with each expected language and the
        most confident transcript (highest mean segment log-probability) wins."""
        payload = self._request(audio, self.language)
        text = str(payload.get("text", "")).strip()
        if not text:
            raise VoiceError("I could not understand any speech. Please repeat the command.")
        detected = payload.get("language") or self.language
        expected = [c.strip().lower() for c in os.getenv("ORBIT_VOICE_LANGUAGES", "").split(",")
                    if re.fullmatch(r"[a-z]{2}", c.strip().lower())]
        if self.language or not expected or detected is None or whisper_code(detected) in expected:
            return text, detected
        best = (self._confidence(payload), text, detected)
        for code in expected[:4]:
            try:
                retry = self._request(audio, code)
            except VoiceError:
                continue
            retry_text = str(retry.get("text", "")).strip()
            if retry_text and self._confidence(retry) > best[0]:
                best = (self._confidence(retry), retry_text, code)
        return best[1], best[2]

    @staticmethod
    def _confidence(payload):
        segments = payload.get("segments") or []
        values = [seg.get("avg_logprob") for seg in segments if isinstance(seg.get("avg_logprob"), (int, float))]
        return sum(values) / len(values) if values else float("-inf")

    def _request(self, audio, language):
        boundary = "----OrbitVoiceBoundary" + str(int(time.time() * 1000))
        language_part = (
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"language\"\r\n\r\n"
            f"{language}\r\n"
            if language
            else ""
        )
        body = (
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"model\"\r\n\r\n{self.model}\r\n"
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"response_format\"\r\n\r\n{self.response_format}\r\n"
            f"{language_part}"
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"command.wav\"\r\n"
            "Content-Type: audio/wav\r\n\r\n"
        ).encode() + audio + f"\r\n--{boundary}--\r\n".encode()
        req = urllib.request.Request(
            self.url,
            data=body,
            method="POST",
            headers={
                "Authorization": "Bearer " + self.key,
                "Content-Type": f"multipart/form-data; boundary={boundary}",
                "User-Agent": "orbit-voice/1.0",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as response:
                payload = json.loads(response.read().decode())
        except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError) as exc:
            detail = ""
            if isinstance(exc, urllib.error.HTTPError):
                detail = exc.read().decode(errors="replace")[:300]
            raise VoiceError(f"Speech transcription failed: {detail or exc}") from exc
        return payload


class Speaker:
    """Speak an answer in its language: a matching installed Windows voice if there is one, else cloud speech --
    Gemini TTS (GEMINI_API_KEY; GEMINI_TTS_MODEL, default gemini-3.8-flash-lite-tts) or OpenAI speech (OPENAI_API_KEY),
    both multilingual and detecting the language from the text.
    Non-English text without a voice is not read with an English voice (it would be unintelligible): it is only printed."""

    def __init__(self, cloud=True):
        self.backend = None
        if cloud:
            self.backend = "gemini" if os.getenv("GEMINI_API_KEY") else "openai" if os.getenv("OPENAI_API_KEY") else None
        self.cloud = self.backend is not None
        self._voices = None

    def local_voices(self):
        """{culture prefix 'en': voice name} of the installed System.Speech voices."""
        if self._voices is None:
            self._voices = {}
            command = ("Add-Type -AssemblyName System.Speech; "
                       "(New-Object System.Speech.Synthesis.SpeechSynthesizer).GetInstalledVoices() | "
                       "Where-Object { $_.Enabled } | ForEach-Object { $_.VoiceInfo.Culture.Name + '|' + $_.VoiceInfo.Name }")
            try:
                result = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", command],
                                        capture_output=True, text=True, timeout=30, check=False)
                for line in result.stdout.splitlines():
                    culture, _, name = line.strip().partition("|")
                    if name: self._voices.setdefault(culture.split("-")[0].lower(), name)
            except (OSError, subprocess.TimeoutExpired):
                pass
        return self._voices

    def say(self, text, language="en"):
        """Speak; returns how ('local:<voice>', 'cloud', or 'none: <reason>')."""
        text = " ".join(str(text).split()).strip()
        if not text:
            return "none: empty"
        language = (language or "en")[:2].lower()
        voice = self.local_voices().get(language)
        if voice:
            self._say_local(text, voice)
            return f"local:{voice}"
        if self.cloud:
            self._say_cloud(text)
            return f"cloud:{self.backend}"
        return (f"none: no voice installed for '{language}' (add one in Windows Settings > Time & language > Speech, "
                "or set GEMINI_API_KEY / OPENAI_API_KEY)")

    @staticmethod
    def _say_local(text, voice):
        escaped, voice = text.replace("'", "''"), voice.replace("'", "''")
        command = ("Add-Type -AssemblyName System.Speech; "
                   "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
                   f"$s.SelectVoice('{voice}'); $s.Speak('{escaped}')")
        try:
            result = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", command],
                                    capture_output=True, text=True, timeout=60, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise VoiceError(f"Text-to-speech failed: {exc}") from exc
        if result.returncode:
            raise VoiceError(f"Text-to-speech failed: {result.stderr.strip()[:300]}")

    def synthesize_cloud(self, text):
        """WAV bytes of the text spoken by the configured cloud backend (the language is detected from the text)."""
        return self._gemini_tts(text) if self.backend == "gemini" else self._openai_tts(text)

    @staticmethod
    def _gemini_tts(text):
        import base64
        model = os.getenv("GEMINI_TTS_MODEL", "gemini-3.8-flash-lite-tts")
        body = json.dumps({"contents": [{"parts": [{"text": text[:4000]}]}],
                           "generationConfig": {"responseModalities": ["AUDIO"], "speechConfig": {"voiceConfig": {
                               "prebuiltVoiceConfig": {"voiceName": os.getenv("GEMINI_TTS_VOICE", "Kore")}}}}}).encode()
        req = urllib.request.Request(f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent",
                                     data=body, method="POST", headers={"x-goog-api-key": os.getenv("GEMINI_API_KEY", ""),
                                                                        "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=90) as response:
                payload = json.loads(response.read().decode())
        except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError) as exc:
            detail = exc.read().decode(errors="replace")[:300] if isinstance(exc, urllib.error.HTTPError) else ""
            raise VoiceError(f"Cloud speech failed: {detail or exc}") from exc
        try:
            part = next(p for p in payload["candidates"][0]["content"]["parts"] if "inlineData" in p)["inlineData"]
        except (KeyError, IndexError, StopIteration):
            raise VoiceError("Cloud speech returned no audio") from None
        rate = int((re.search(r"rate=(\d+)", part.get("mimeType", "")) or [None, 24000])[1])
        pcm = base64.b64decode(part["data"])                # 16-bit little-endian mono PCM
        buf = io.BytesIO()
        with wave.open(buf, "wb") as out:
            out.setnchannels(1); out.setsampwidth(2); out.setframerate(rate); out.writeframes(pcm)
        return buf.getvalue()

    @staticmethod
    def _openai_tts(text):
        body = json.dumps({"model": os.getenv("OPENAI_TTS_MODEL", "gpt-4o-mini-tts"), "voice": os.getenv("OPENAI_TTS_VOICE", "alloy"),
                           "input": text[:4000], "response_format": "wav"}).encode()
        base = os.getenv("OPENAI_BASE_URL") or BASE_URLS["openai"]
        req = urllib.request.Request(base.rstrip("/") + "/audio/speech", data=body, method="POST",
                                     headers={"Authorization": "Bearer " + os.getenv("OPENAI_API_KEY", ""),
                                              "Content-Type": "application/json", "User-Agent": "orbit-voice/1.1"})
        try:
            with urllib.request.urlopen(req, timeout=60) as response:
                return response.read()
        except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError) as exc:
            detail = exc.read().decode(errors="replace")[:300] if isinstance(exc, urllib.error.HTTPError) else ""
            raise VoiceError(f"Cloud speech failed: {detail or exc}") from exc

    def _say_cloud(self, text):
        audio = self.synthesize_cloud(text)
        try:
            import winsound
            winsound.PlaySound(audio, winsound.SND_MEMORY)
        except (ImportError, RuntimeError) as exc:
            raise VoiceError(f"Playing speech failed: {exc}") from exc


def main(argv=None):
    _configure_console_output()
    load_env()
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--provider", default="groq", choices=sorted(BASE_URLS))
    ap.add_argument("--model", default=None)
    ap.add_argument("--mode", default="auto", choices=("auto", "stepwise", "plan"))
    ap.add_argument("--transcriber", default="groq", choices=("groq", "openai"))
    ap.add_argument("--transcriber-model", default=None)
    ap.add_argument(
        "--language",
        default=None,
        help="optional ISO-639-1 transcription hint (e.g. bn, tr, hu); omit for automatic detection",
    )
    ap.add_argument("--max-seconds", type=int, default=30)
    ap.add_argument("--no-speak", action="store_true", help="print answers without speech output")
    ap.add_argument("--local-speech-only", action="store_true", help="never use OpenAI speech; only installed Windows voices")
    ap.add_argument("--dry-run", action="store_true", help="record and transcribe, but never call robot tools")
    args = ap.parse_args(argv)
    try:
        recorder = MicrophoneRecorder(max_seconds=args.max_seconds)
        transcriber = Transcriber(
            args.transcriber,
            args.transcriber_model,
            language=args.language,
        )
        model = ChatModel(args.provider, args.model) if not args.dry_run else None
        mcp = McpConnection(["--robot", "nao", "--sim", "webots"]) if model else None
        speaker = Speaker(cloud=not args.local_speech_only)
    except (RuntimeError, ValueError, VoiceError) as exc:
        print(f"[voice] ERROR: {exc}", file=sys.stderr)
        return 2

    tools = openai_tools(mcp.tools) if mcp else []
    conversation = Conversation(model, mcp, tools, mode=args.mode, memory=True, out=lambda line: print(line, file=sys.stderr)) if mcp else None
    room_dialog = RoomDialog()
    print("[voice] READY: press Enter (empty line) to speak, or type a command; 'quit' or Ctrl+C stops.", file=sys.stderr)

    def answer_out(response, language):
        response = response or "I understood the request, but I have no spoken response."
        print(f"NAO [{language}]> {response}")
        if not args.no_speak:
            try:
                how = speaker.say(response, language)
                if how.startswith("none"): print(f"[voice] not spoken: {how[6:]}", file=sys.stderr)
            except VoiceError as exc:
                print(f"[voice] {exc}", file=sys.stderr)

    try:
        while True:
            typed = input("\nyou (Enter = speak)> ").strip()
            source, heard = "text", None
            if typed:
                text = typed
            else:
                try:
                    text, heard = transcriber.transcribe_detailed(recorder.record())
                    source = "speech"
                    print(f"you [speech, {heard or '?'}]> {text}")
                except VoiceError as exc:
                    answer_out(str(exc), conversation.last_language if conversation else "en")
                    continue
            if text.casefold().strip(" .!") in {"quit", "exit", "stop listening"}:
                answer_out("Voice conversation stopped.", "en")
                break
            if args.dry_run:
                answer_out(f"I heard: {text}", whisper_code(heard) or script_language(text) or "en")
                continue
            if text.strip().lower().startswith(("/view", "/camera")):
                answer_out(view_turn(mcp, text), "en")
                continue
            instruction, note = room_dialog.resolve(text)
            if instruction is None:
                answer_out(note, "en")
                continue
            response, language = conversation.handle(instruction, source=source, heard_language=heard)
            answer_out(" ".join(part for part in (note, response) if part), language)
    except KeyboardInterrupt:
        print("\n[voice] STOPPING: no new command was sent.", file=sys.stderr)
    finally:
        if mcp:
            mcp.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
