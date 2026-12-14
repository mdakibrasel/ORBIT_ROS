import unittest

from orbit_ros.nao.evidence import live_result, validate_live_evidence


class TestEvidenceProvenance(unittest.TestCase):
    def test_live_verified_requires_real_webots_and_poses(self):
        record = live_result(
            "navigation", "go_to_room",
            initial_pose={"x": 4.8, "y": 3.1},
            final_pose={"x": 3.9, "y": 5.8},
            status="LIVE VERIFIED",
            result={"status": "ok"},
            tested_at="2026-11-24T00:00:00Z",
            webots="R2025a",
            world="orbit_house.wbt",
            real_webots=True,
        )
        ok, issues = validate_live_evidence(record)
        self.assertTrue(ok, issues)

    def test_fake_or_mock_cannot_be_live_verified(self):
        record = live_result(
            "navigation", "go_to_room",
            status="LIVE VERIFIED", fake_sim=True, mocks_used=True,
            initial_pose={"x": 0}, final_pose={"x": 1},
        )
        ok, issues = validate_live_evidence(record)
        self.assertFalse(ok)
        self.assertTrue(any("fake_sim" in issue for issue in issues))

    def test_failed_record_is_allowed_without_real_claim(self):
        record = live_result(
            "navigation", "go_to_room",
            status="FAILED", result={"status": "failed"},
            initial_pose={"x": 4.8, "y": 3.1},
            final_pose={"x": 4.8, "y": 3.1},
        )
        ok, issues = validate_live_evidence(record)
        self.assertTrue(ok, issues)


if __name__ == "__main__":
    unittest.main()
