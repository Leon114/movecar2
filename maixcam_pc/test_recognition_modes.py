"""Exercise original algorithms and the window without a camera connection."""
import time
import tkinter as tk
import unittest
from unittest.mock import Mock, patch
from pc_client import Vision, cv2, np
from pc_switch import Switch, MODES
from preview_channel import PreviewChannel, detection_targets


class RecognitionTests(unittest.TestCase):
    def test_original_three_color_functions_on_separate_targets(self):
        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        for x, bgr in ((15, (0, 0, 255)), (115, (0, 255, 0)), (215, (255, 0, 0))):
            cv2.rectangle(frame, (x, 75), (x+60, 165), bgr, -1)
        result = Vision().analyze(frame, 'colors')
        self.assertEqual(result['detections']['colors'],
                         {'red': [45, 120], 'green': [145, 120], 'blue': [245, 120]})
        self.assertNotIn('circles', result['detections'])
        self.assertNotIn('qr', result['detections'])

    def test_combined_mode_runs_both_and_skips_qr(self):
        vision = Vision()
        vision.namespace['color_blocks_position_WL'] = Mock(return_value=(100, 120))
        vision.namespace['color_circle_position'] = Mock(return_value=(20, 50, 80, 50, 140, 50))
        vision.qr = Mock()
        result = vision.analyze(np.zeros((240, 320, 3), dtype=np.uint8), 'colors_circles')
        self.assertEqual(vision.namespace['color_blocks_position_WL'].call_count, 3)
        self.assertEqual(result['detections']['circles'], [20, 50, 80, 50, 140, 50])
        vision.namespace['color_circle_position'].assert_called_once()
        vision.qr.detectAndDecode.assert_not_called()

    def test_ring_algorithm_orders_three_centers_left_to_right(self):
        vision = Vision()
        # Inject Hough candidates to test the original sorting/return contract,
        # not physical target detection accuracy.
        candidates = np.array([[[240, 100, 25], [60, 110, 25], [150, 120, 25]]], dtype=np.float32)
        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        with patch.object(cv2, 'HoughCircles', return_value=candidates):
            self.assertEqual(vision.analyze(frame, 'circles')['detections']['circles'],
                             [60, 110, 150, 120, 240, 100])
        with patch.object(cv2, 'HoughCircles', return_value=candidates[:, :2]):
            self.assertIsNone(vision.analyze(frame, 'circles')['detections']['circles'])
        self.assertIsNone(vision.analyze(frame, 'circles')['detections']['circles'])


class WindowTests(unittest.TestCase):
    def setUp(self):
        self.channel = PreviewChannel()
        self.control = Mock(save_details=False, active=False, state='idle', message='测试', latest=None)
        self.control.read_preview.side_effect = self.channel.read
        self.root = tk.Tk()
        self.root.withdraw()
        self.gui = Switch(self.root, self.control)

    def tearDown(self):
        for callback in self.root.tk.call('after', 'info'):
            self.root.after_cancel(callback)
        self.root.destroy()
        self.channel.close()

    def test_window_starts_each_selected_mode(self):
        for label, mode in MODES.items():
            self.gui.mode.set(label)
            self.gui.start()
            self.assertEqual(self.control.start.call_args.args[2], mode)

    def test_multicolor_and_ring_annotations_have_no_frame_number_and_clear(self):
        detections = {'colors': {'red': [45, 120], 'green': [145, 120], 'blue': [245, 120]},
                      'circles': [60, 180, 150, 180, 240, 180]}
        self.channel.publish(bytes(320*240*3), 320, 240, 12345, (145, 120),
                             time.perf_counter_ns(), targets=detection_targets(detections))
        self.control.latest = {'result': {'detections': detections},
                               'display_fps': 30, 'display_latency_ms': 25}
        self.gui.refresh_preview()
        self.gui.refresh()
        labels = [self.gui.canvas.itemcget(i, 'text') for i in self.gui.canvas.find_withtag('marker')
                  if self.gui.canvas.type(i) == 'text']
        self.assertEqual(len(labels), 6)
        self.assertIn('Blue: (245, 120)', labels)
        self.assertIn('Ring L: (60, 180)', labels)
        visible = ' '.join(labels) + self.gui.preview_caption.get() + self.gui.metrics.get()
        self.assertNotIn('12345', visible)
        self.assertNotIn('frame', visible.lower())
        self.assertIn('30.0 FPS', visible)
        self.assertIn('蓝色 (245, 120)', visible)
        self.channel.publish(bytes(320*240*3), 320, 240, 12346, None,
                             time.perf_counter_ns(), targets=())
        self.gui.refresh_preview()
        labels = [self.gui.canvas.itemcget(i, 'text') for i in self.gui.canvas.find_withtag('marker')
                  if self.gui.canvas.type(i) == 'text']
        self.assertEqual(labels, ['未检出目标'])


if __name__ == '__main__':
    unittest.main()
