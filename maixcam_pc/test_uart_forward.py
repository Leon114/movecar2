"""Wire contract checks; no serial device, camera or network is accessed."""
import unittest
from uart_packet import decode_center, encode_center
from uart_forward import SerialForwarder


class WireContractTests(unittest.TestCase):
    def test_original_green_frame_byte_offsets(self):
        golden = bytes.fromhex('66 02 02 01 23 45 67 77 00 00 00 00 00 00 00')
        self.assertEqual(encode_center('green', [0x123, 0x4567]), golden)
        self.assertEqual(decode_center(golden), {'color_id': 2, 'x': 291, 'y': 17767})

    def test_zero_is_a_valid_coordinate(self):
        self.assertEqual(encode_center('green', [0, 0])[:8], bytes.fromhex('66 02 02 00 00 00 00 77'))

    def test_missing_target_never_writes(self):
        bridge = object.__new__(SerialForwarder)
        bridge.color = 'green'
        # No fd is present: attempting I/O would fail this check.
        record = bridge.forward({'detections': {'colors': {'green': None}}}, 320, 240)
        self.assertFalse(record['sent'])
        self.assertEqual(record['bytes'], 0)

    def test_outside_image_rejected_before_io(self):
        bridge = object.__new__(SerialForwarder)
        bridge.color = 'green'
        for value in ([320, 0], [0, 240], [-1, 20], [True, 10], [1.5, 10], [10]):
            with self.subTest(value=value), self.assertRaises(ValueError):
                bridge.forward({'detections': {'colors': {'green': value}}}, 320, 240)

    def test_corrupt_frames_rejected(self):
        for value in (bytes(15), bytes.fromhex('66 02 02 00 01 00 02 76') + bytes(7),
                      bytes.fromhex('66 02 04 00 01 00 02 77') + bytes(7)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                decode_center(value)


if __name__ == '__main__':
    unittest.main()
