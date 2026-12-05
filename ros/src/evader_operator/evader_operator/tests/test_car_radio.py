"""Car RC radio backend tests."""

import socket
import struct
import unittest

from evader_operator.car_radio import RadioCarRcRadio, UdpCarRcRadio, make_car_radio


class UdpBackend(unittest.TestCase):
    """UDP backend reaches a stand-in SITL RC port."""

    def test_sends_sixteen_channels(self) -> None:
        """Sends sixteen channels."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        sock.setblocking(False)
        port = sock.getsockname()[1]
        radio = UdpCarRcRadio("127.0.0.1", port)
        pwm = [1500] * 16
        pwm[2] = 2000
        radio.send(pwm)
        data = sock.recv(64)
        self.assertEqual(struct.unpack("<16H", data)[2], 2000)
        radio.close()
        sock.close()

    def test_factory(self) -> None:
        """Factory."""
        radio = make_car_radio("udp", host="127.0.0.1", port=5511, device="")
        self.assertIsInstance(radio, UdpCarRcRadio)
        radio.close()
        radio = make_car_radio("radio", host="", port=0, device="/dev/ttyUSB0")
        self.assertIsInstance(radio, RadioCarRcRadio)


if __name__ == "__main__":
    unittest.main()
