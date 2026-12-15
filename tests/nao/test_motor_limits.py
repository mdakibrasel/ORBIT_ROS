"""Motor commands stay inside the motor limits (fix log #106): the thumb's position sensor reads a rounding error below
its 0 rad limit (RPhalanx7 -2.7e-12 rad, logged live); commanding it or interpolating from it made Webots print a
motor-limit warning every step."""
import types
import unittest

from orbit_ros.nao.humanoid import WebotsNao, set_motor_position


class Motor:
    def __init__(self, name, lo, hi, sensed):
        self.name, self.lo, self.hi, self.sent = name, lo, hi, []
        self.sensor = types.SimpleNamespace(enable=lambda dt: None, getValue=lambda: sensed)
    def getName(self): return self.name
    def getMinPosition(self): return self.lo
    def getMaxPosition(self): return self.hi
    def getMaxVelocity(self): return 7.0
    def getPositionSensor(self): return self.sensor
    def setPosition(self, v): self.sent.append(v)


class TestMotorLimits(unittest.TestCase):
    def test_clamped_to_limits_and_unlimited_motor_untouched(self):
        m = Motor("RPhalanx7", 0.0, 1.0, 0.0)
        set_motor_position(m, -2.7e-12); set_motor_position(m, 1.0000001); set_motor_position(m, 0.5)
        self.assertEqual(m.sent, [0.0, 1.0, 0.5])
        u = Motor("wheel", 0.0, 0.0, 0.0)                        # Webots: min = max = 0 means no limits
        set_motor_position(u, 12.5)
        self.assertEqual(u.sent, [12.5])

    def test_trajectory_from_a_sensor_reading_below_the_limit_never_commands_below_it(self):
        m = Motor("RPhalanx7", 0.0, 1.0, -2.7e-12)
        nao = WebotsNao.__new__(WebotsNao)
        nao.dt = 20
        nao.step = lambda *a: None
        nao.node = types.SimpleNamespace(getOrientation=lambda: [1, 0, 0, 0, 1, 0, 0, 0, 1])
        WebotsNao._trajectory(nao, [m], [(0.2, [0.0])], lambda: False, allow_contact_stop=True)   # closing to the limit
        self.assertTrue(m.sent)
        self.assertGreaterEqual(min(m.sent), 0.0)
        self.assertLessEqual(max(m.sent), 1.0)


if __name__ == "__main__":
    unittest.main()
