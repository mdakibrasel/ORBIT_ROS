r"""Conversational voice interface for ORBIT-ROS.

Audio is only an input/output layer. Recognized text is sent through the same
orbit_chat MCP, MetaTool, validation, and safety path as typed conversation.

Windows quick start:
    .venv\Scripts\python.exe voice_chat.py --provider groq --mode plan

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

    def transcribe(self, audio):
        boundary = "----OrbitVoiceBoundary" + str(int(time.time() * 1000))
        language_part = (
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"language\"\r\n\r\n"
            f"{self.language}\r\n"
            if self.language
            else ""
        )
        body = (
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"model\"\r\n\r\n{self.model}\r\n"
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"response_format\"\r\n\r\njson\r\n"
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
        text = str(payload.get("text", "")).strip()
        if not text:
            raise VoiceError("I could not understand any speech. Please repeat the command.")
        return text


class Speaker:
    def say(self, text):
        text = " ".join(str(text).split()).strip()
        if not text:
            return
        escaped = text.replace("'", "''")
        command = (
            "Add-Type -AssemblyName System.Speech; "
            "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
            f"$s.Speak('{escaped}')"
        )
        try:
            result = subprocess.run(
                ["powershell", "-NoProfile", "-NonInteractive", "-Command", command],
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise VoiceError(f"Text-to-speech failed: {exc}") from exc
        if result.returncode:
            raise VoiceError(f"Text-to-speech failed: {result.stderr.strip()[:300]}")


def main(argv=None):
    _configure_console_output()
    load_env()
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--provider", default="groq", choices=sorted(BASE_URLS))
    ap.add_argument("--model", default=None)
    ap.add_argument("--mode", default="plan", choices=("stepwise", "plan"))
    ap.add_argument("--transcriber", default="groq", choices=("groq", "openai"))
    ap.add_argument("--transcriber-model", default=None)
    ap.add_argument(
        "--language",
        default=None,
        help="optional ISO-639-1 transcription hint (e.g. bn, tr, hu); omit for automatic detection",
    )
    ap.add_argument("--max-seconds", type=int, default=30)
    ap.add_argument("--no-speak", action="store_true", help="print answers without Windows speech output")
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
        speaker = Speaker()
    except (RuntimeError, ValueError, VoiceError) as exc:
        print(f"[voice] ERROR: {exc}", file=sys.stderr)
        return 2

    tools = openai_tools(mcp.tools) if mcp else []
    messages = [{"role": "system", "content": mcp.instructions or "You control a robot through the given tools."}] if mcp else []
    room_dialog = RoomDialog()
    print("[voice] READY: say a command; say 'quit' or press Ctrl+C to stop.", file=sys.stderr)
    try:
        while True:
            try:
                audio = recorder.record()
                text = transcriber.transcribe(audio)
                print(f"you> {text}")
            except VoiceError as exc:
                print(f"NAO> {exc}", file=sys.stderr)
                if not args.no_speak:
                    speaker.say(str(exc))
                continue
            if text.casefold() in {"quit", "exit", "stop listening"}:
                response = "Voice conversation stopped."
                print(f"NAO> {response}")
                if not args.no_speak:
                    speaker.say(response)
                break
            if args.dry_run:
                response = f"I heard: {text}"
            elif text.strip().lower().startswith(("/view", "/camera")):
                response = view_turn(mcp, text)
            else:
                instruction, note = room_dialog.resolve(text)
                if instruction is None:
                    response = note
                elif args.mode == "plan":
                    response = " ".join(part for part in (note, plan_turn(mcp, instruction)) if part)
                else:
                    response = " ".join(part for part in (
                        note, run_turn(model, mcp, messages, tools, instruction, memory=True)) if part)
            response = response or "I understood the request, but I have no spoken response."
            print(f"NAO> {response}")
            if not args.no_speak:
                speaker.say(response)
    except KeyboardInterrupt:
        print("\n[voice] STOPPING: no new command was sent.", file=sys.stderr)
    finally:
        if mcp:
            mcp.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
