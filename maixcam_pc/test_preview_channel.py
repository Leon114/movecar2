import unittest
from preview_channel import PreviewChannel, VERSION, detection_targets


class PreviewChannelTests(unittest.TestCase):
    def test_latest_frame_keeps_its_own_coordinates(self):
        owner = PreviewChannel()
        writer = PreviewChannel(owner.name)
        try:
            writer.publish(bytes([20])*18, 3, 2, 0, (1, 1), 100)
            writer.publish(bytes([40])*18, 3, 2, 7, (2, 0), 200)
            frame = owner.read()
            self.assertEqual((frame.seq, frame.center, frame.rgb), (7, (2, 0), bytes([40])*18))
            self.assertIsNone(owner.read(frame.generation))
            writer.publish(bytes(18), 3, 2, 8, None, 300)
            self.assertIsNone(owner.read().center)
        finally:
            writer.close()
            owner.close()

    def test_disabled_and_in_progress_frames_are_not_displayed(self):
        channel = PreviewChannel(enabled=False)
        try:
            self.assertFalse(channel.publish(bytes(18), 3, 2, 0, None, 100))
            self.assertIsNone(channel.read())
            channel.enabled = True
            channel.publish(bytes(18), 3, 2, 1, None, 200)
            VERSION.pack_into(channel.memory.buf, 8, 5)
            self.assertIsNone(channel.read())
        finally:
            channel.close()

    def test_invalid_frame_does_not_replace_last_valid_frame(self):
        channel = PreviewChannel()
        try:
            channel.publish(bytes(18), 3, 2, 1, (1, 1), 100)
            with self.assertRaises(ValueError):
                channel.publish(bytes(17), 3, 2, 2, (1, 1), 200)
            self.assertEqual(channel.read().seq, 1)
        finally:
            channel.close()

    def test_all_targets_travel_with_their_own_pixels_and_clear_on_next_frame(self):
        owner = PreviewChannel()
        writer = PreviewChannel(owner.name)
        try:
            detections = {'colors': {'red': [0, 0], 'green': [1, 1], 'blue': [2, 0]},
                          'circles': [0, 1, 1, 0, 2, 1]}
            targets = detection_targets(detections)
            writer.publish(bytes([50])*18, 3, 2, 7, (1, 1), 200, targets=targets)
            packet = owner.read()
            self.assertEqual(packet.targets, targets)
            self.assertEqual(packet.center, (1, 1))
            self.assertEqual(packet.rgb, bytes([50])*18)
            writer.publish(bytes(18), 3, 2, 8, None, 300, targets=())
            packet = owner.read(packet.generation)
            self.assertEqual(packet.targets, ())
            self.assertIsNone(packet.center)
        finally:
            writer.close()
            owner.close()


if __name__ == '__main__':
    unittest.main()
