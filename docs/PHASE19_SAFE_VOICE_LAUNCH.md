# Phase 19 - Safe Voice-Command Launch

Historical implementation record from 2026-11-02, with verification update from 2026-11-25.

## Launch path

- The current Windows entrypoint is `.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq`.
- `-Language bn`, `-Language tr`, or `-Language hu` forwards an ISO-639-1 transcription hint; omitting it keeps automatic detection.
- Webots-backed chat and voice launch refuse to start while this checkout's MCP controller is already running.
- Voice mode requires Webots and routes recognized text through `voice_chat.py`, MCP `plan_and_execute`, validation, and the humanoid safety guard.
- Voice input uses the Windows PC microphone, not the NAO's physical microphone.

## Verification

- Focused voice and Webots-discovery tests pass; the live voice check used one short recording per Bengali, Turkish, and Hungarian, sent to Groq with language hints.
- Turkish and Hungarian transcripts were inaccurate. Bengali transcription returned text, but the original console encoding prevented it from being displayed; console output now escapes unsupported characters.
- A reduced-schema typed Groq tool-call probe selected `wave` for Bengali and Turkish. Hungarian required a clearer prompt, which then selected `wave`.
- Three approved `wave` actions completed in Webots; the NAO remained connected and upright.

## Remaining limitations

- The microphone test verified capture and transcription only; it did not send recognized speech through the full voice-to-robot pipeline.
- Multilingual transcription and spoken-response quality are not established by these samples.
- Native NAO microphone and speaker integration remains unimplemented.
