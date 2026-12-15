# Harness error (kept, not a voice result)

voice_chat.main returned 2 with "[voice] ERROR: fileno": the test redirected stdout/stderr to an in-memory StringIO, and
voice_chat starts the MCP server as a subprocess that needs a real stderr file handle. No audio was transcribed and no
robot tool was called. Fixed in tools/live/voice_e2e_live.py (console redirected to a real file) and rerun.
