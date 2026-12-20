import socket
import threading
import unittest
from app_transport import AppExit, PollingSocket
from protocol import send_json, receive_json, send_json_and_bytes, receive_bytes


class AppTransportTests(unittest.TestCase):
    def test_coalesced_frame_is_compatible_with_existing_reader(self):
        sender, receiver = socket.socketpair()
        with sender, receiver:
            header = {'seq': 1, 'jpeg_bytes': 4}
            send_json_and_bytes(PollingSocket(sender, lambda: True), header, b'jpeg')
            self.assertEqual(receive_json(receiver), header)
            self.assertEqual(receive_bytes(receiver), b'jpeg')

    def test_framed_messages_work_through_wrapper(self):
        sender, receiver = socket.socketpair()
        with sender, receiver:
            wrapped = PollingSocket(receiver, lambda: True)
            thread = threading.Thread(target=lambda: send_json(sender, {'seq': 7, 'stop': True}))
            thread.start()
            self.assertEqual(receive_json(wrapped), {'seq': 7, 'stop': True})
            thread.join()

    def test_exit_cancels_wait_for_pc(self):
        sender, receiver = socket.socketpair()
        with sender, receiver:
            wrapped = PollingSocket(receiver, lambda: False)
            with self.assertRaises(AppExit):
                wrapped.recv(4)

    def test_exit_cancels_upload(self):
        sender, receiver = socket.socketpair()
        with sender, receiver:
            wrapped = PollingSocket(sender, lambda: False)
            with self.assertRaises(AppExit):
                wrapped.sendall(b'frame')


if __name__ == '__main__':
    unittest.main()
