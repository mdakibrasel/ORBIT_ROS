"""Route argument of tools/live/slot_layout_live.py (no Webots, nothing runs live)."""
import unittest

from tools.live.slot_layout_live import parse_routes


class ParseRoutesTest(unittest.TestCase):
    def test_routes(self):
        self.assertEqual(parse_routes(["1-2", "1-2", "2-3"]), [(1, 2), (1, 2), (2, 3)])
        self.assertEqual(parse_routes([]), [])

    def test_invalid_routes_stop_the_script(self):
        for bad in ("--help", "1-1", "1-5", "12", "1-2-3"):
            with self.assertRaises(SystemExit):
                parse_routes([bad])


if __name__ == "__main__":
    unittest.main()
