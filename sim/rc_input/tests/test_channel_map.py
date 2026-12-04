import struct
import unittest
from pathlib import Path

from rc_input.channel_map import ChannelMap, VehicleInput, axis_to_pwm, rc_packet

MAPS = Path(__file__).resolve().parent.parent / "maps"


class AxisToPwm(unittest.TestCase):
    def test_range(self):
        self.assertEqual(axis_to_pwm(-1.0), 1000)
        self.assertEqual(axis_to_pwm(0.0), 1500)
        self.assertEqual(axis_to_pwm(1.0), 2000)

    def test_clamped(self):
        self.assertEqual(axis_to_pwm(3.0), 2000)
        self.assertEqual(axis_to_pwm(-3.0), 1000)


class CarMap(unittest.TestCase):
    def setUp(self):
        self.map = ChannelMap.load(MAPS / "car.toml")
        self.car = VehicleInput(self.map)

    def test_port_and_unmapped_channels(self):
        self.assertEqual(self.map.sitl_rc_port, 5511)
        pwm = self.car.pwm()
        self.assertEqual(len(pwm), 16)
        self.assertEqual(pwm[1], 0)   # channel 2 unmapped: "no change" for SITL

    def test_rest(self):
        pwm = self.car.pwm()
        self.assertEqual(pwm[0], 1500)   # steering centred
        self.assertEqual(pwm[2], 1500)   # stopped
        self.assertEqual(pwm[7], 1165)   # mode switch position 1

    def test_triggers_and_steering(self):
        self.car.set_gamepad({"right_trigger": 1.0, "left_x": -0.5}, {})
        pwm = self.car.pwm()
        self.assertEqual(pwm[2], 2000)
        self.assertEqual(pwm[0], 1250)
        self.car.set_gamepad({"right_trigger": 0.0, "left_trigger": 1.0}, {})
        self.assertEqual(self.car.pwm()[2], 1000)

    def test_mode_buttons_latch(self):
        self.car.set_gamepad({}, {"b": True})
        self.assertEqual(self.car.pwm()[7], 1295)
        self.car.set_gamepad({}, {"b": False})
        self.assertEqual(self.car.pwm()[7], 1295)

    def test_keyboard_ramps_and_springs_back(self):
        self.car.set_keys({"w"})
        self.car.step_keys(0.15)
        self.assertEqual(self.car.pwm()[2], 1750)   # half way after half the ramp
        self.car.step_keys(1.0)
        self.assertEqual(self.car.pwm()[2], 2000)
        self.car.set_keys(set())
        self.car.step_keys(1.0)
        self.assertEqual(self.car.pwm()[2], 1500)

    def test_keyboard_mode_key(self):
        self.car.set_keys({"3"})
        self.assertEqual(self.car.pwm()[7], 1425)

    def test_status_link(self):
        self.assertEqual((self.map.mavlink_port, self.map.sysid), (5773, 2))
        self.assertEqual(self.map.mode_set, "rover")


class QuadMap(unittest.TestCase):
    def setUp(self):
        self.quad = VehicleInput(ChannelMap.load(MAPS / "quad.toml"))

    def test_mode2_sticks(self):
        # left stick up = more throttle; right stick forward = pitch channel low
        self.quad.set_gamepad({"left_y": -1.0, "right_y": -1.0, "right_x": 1.0, "left_x": 1.0}, {})
        pwm = self.quad.pwm()
        self.assertEqual(pwm[2], 2000)
        self.assertEqual(pwm[1], 1000)
        self.assertEqual(pwm[0], 2000)
        self.assertEqual(pwm[3], 2000)
        self.assertEqual(pwm[4], 1165)   # mode channel 5

    def test_center_holds_mid_throttle_and_keeps_the_mode(self):
        self.quad.center()
        pwm = self.quad.pwm()
        self.assertEqual(pwm[2], 1500)
        self.assertEqual(pwm[4], 1165)

    def test_keyboard_throttle_starts_low_and_holds(self):
        self.assertEqual(self.quad.pwm()[2], 1000)
        self.quad.set_keys({"w"})
        self.quad.step_keys(0.3)
        self.assertEqual(self.quad.pwm()[2], 1500)
        self.quad.set_keys(set())
        self.quad.step_keys(1.0)
        self.assertEqual(self.quad.pwm()[2], 1500)   # throttle holds

    def test_arm_gesture(self):
        # throttle low and yaw right, as on a field transmitter
        self.quad.set_gamepad({"left_y": 1.0, "left_x": 1.0}, {})
        pwm = self.quad.pwm()
        self.assertEqual((pwm[2], pwm[3]), (1000, 2000))

    def test_status_link(self):
        m = ChannelMap.load(MAPS / "quad.toml")
        self.assertEqual((m.mavlink_port, m.mode_set, m.sysid), (5763, "copter", 1))


class Packet(unittest.TestCase):
    def test_layout(self):
        pwm = list(range(1000, 1016))
        data = rc_packet(pwm)
        self.assertEqual(len(data), 32)
        self.assertEqual(list(struct.unpack("<16H", data)), pwm)

    def test_wrong_length(self):
        with self.assertRaises(ValueError):
            rc_packet([1500] * 8)


class BadMaps(unittest.TestCase):
    def write(self, text):
        import tempfile
        f = tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False)
        f.write(text)
        f.close()
        return f.name

    def test_unknown_axis(self):
        path = self.write('vehicle="x"\nsitl_rc_port=1\n[channels]\n1={axis="nope"}\n'
                          '[mode]\nchannel=5\nstart=1165\nbuttons={}\n')
        with self.assertRaises(ValueError):
            ChannelMap.load(path)

    def test_bad_mode_set(self):
        path = self.write('vehicle="x"\nsitl_rc_port=1\nmode_set="plane"\n[channels]\n'
                          '1={axis="left_x"}\n[mode]\nchannel=5\nstart=1165\nbuttons={}\n')
        with self.assertRaises(ValueError):
            ChannelMap.load(path)


if __name__ == "__main__":
    unittest.main()
