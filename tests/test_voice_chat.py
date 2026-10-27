import json
import unittest
from unittest.mock import patch

import voice_chat


class VoiceChatTests(unittest.TestCase):
    def test_empty_transcription_is_explicit_error(self):
        transcriber = object.__new__(voice_chat.Transcriber)
        transcriber.model = "test-transcriber"
        transcriber.url = "https://example.test/audio/transcriptions"
        transcriber.key = "test-key"
        transcriber.timeout = 1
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
        with patch("urllib.request.urlopen") as open_url:
            response = open_url.return_value.__enter__.return_value
            response.read.return_value = json.dumps({"text": "go to the kitchen"}).encode()
            self.assertEqual(transcriber.transcribe(b"wav"), "go to the kitchen")

    def test_speaker_skips_empty_text(self):
        with patch("subprocess.run") as run:
            voice_chat.Speaker().say("   ")
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
