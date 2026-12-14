import io
import json
import unittest
from unittest.mock import patch

import voice_chat


class VoiceChatTests(unittest.TestCase):
    def test_console_output_escapes_unsupported_unicode(self):
        buffer = io.BytesIO()
        stream = io.TextIOWrapper(buffer, encoding="cp1252")
        with patch.object(voice_chat.sys, "stdout", stream):
            voice_chat._configure_console_output()
            print("বাংলা")
            stream.flush()
        self.assertIn(b"\\u09", buffer.getvalue())

    def test_empty_transcription_is_explicit_error(self):
        transcriber = object.__new__(voice_chat.Transcriber)
        transcriber.model = "test-transcriber"
        transcriber.url = "https://example.test/audio/transcriptions"
        transcriber.key = "test-key"
        transcriber.timeout = 1
        transcriber.language = None
        with patch("urllib.request.urlopen") as open_url:
            response = open_url.return_value.__enter__.return_value
            response.read.return_value = json.dumps({"text": " "}).encode()
            with self.assertRaises(voice_chat.VoiceError):
                transcriber.transcribe(b"wav")

    def test_transcription_returns_text(self):
        transcriber = object.__new__(voice_chat.Transcriber)
        transcriber.model = "test-transcriber"
        transcriber.url = "https://example.test/audio/transcriptions"
        transcriber.key = "test-key"
        transcriber.timeout = 1
        transcriber.language = None
        with patch("urllib.request.urlopen") as open_url:
            response = open_url.return_value.__enter__.return_value
            response.read.return_value = json.dumps({"text": "go to the kitchen"}).encode()
            self.assertEqual(transcriber.transcribe(b"wav"), "go to the kitchen")
            request = open_url.call_args.args[0]
            self.assertNotIn(b'name="language"', request.data)

    def test_transcription_sends_normalized_language_hint(self):
        for language_hint, expected_language in (("BN", "bn"), ("TR", "tr"), ("HU", "hu")):
            with self.subTest(language=language_hint):
                transcriber = voice_chat.Transcriber(
                    "groq",
                    model="test-transcriber",
                    api_key="test-key",
                    base_url="https://example.test",
                    timeout=1,
                    language=language_hint,
                )
                with patch("urllib.request.urlopen") as open_url:
                    response = open_url.return_value.__enter__.return_value
                    response.read.return_value = json.dumps({"text": "recognized command"}).encode()
                    self.assertEqual(transcriber.transcribe(b"wav"), "recognized command")
                    request = open_url.call_args.args[0]
                    self.assertIn(
                        f'name="language"\r\n\r\n{expected_language}\r\n'.encode(),
                        request.data,
                    )

    def test_invalid_transcription_language_is_rejected(self):
        with self.assertRaisesRegex(voice_chat.VoiceError, "two-letter ISO-639-1"):
            voice_chat.Transcriber("groq", api_key="test-key", language="Bengali")

    def test_speaker_skips_empty_text(self):
        with patch("subprocess.run") as run:
            voice_chat.Speaker().say("   ")
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
