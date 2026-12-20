import contextlib
import io
from pathlib import Path
import unittest

from app_args import parse_app_args


class AppArgsTests(unittest.TestCase):
    config = {'bind': '0.0.0.0', 'port': 9100}

    def test_launcher_empty_parameter(self):
        for argv in ([], [''], ['', '  ', '\t']):
            with self.subTest(argv=argv):
                parsed = parse_app_args(self.config, argv)
                self.assertEqual((parsed.bind, parsed.port), ('0.0.0.0', 9100))
                self.assertEqual(parsed.launcher_empty_args, len(argv))

    def test_explicit_options_with_launcher_parameter(self):
        parsed = parse_app_args(self.config, ['', '--bind', '192.168.137.61',
                                '--port', '9101', '--status-file', '/tmp/status.json'])
        self.assertEqual((parsed.bind, parsed.port), ('192.168.137.61', 9101))
        self.assertEqual(parsed.status_file, Path('/tmp/status.json'))

    def test_invalid_parameters_remain_errors(self):
        for argv in (['--prt', '9100'], ['--port', 'oops'], ['unexpected']):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as caught:
                    parse_app_args(self.config, argv)
                self.assertEqual(caught.exception.code, 2)


if __name__ == '__main__':
    unittest.main()
