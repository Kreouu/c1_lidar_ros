#!/usr/bin/env python3
import importlib.util
import pathlib
import unittest


SCRIPT = pathlib.Path(__file__).parents[1] / "scripts" / "corrected_pose_uart.py"
SPEC = importlib.util.spec_from_file_location("corrected_pose_uart", str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class ProtocolTest(unittest.TestCase):
    def test_format(self):
        self.assertEqual(
            MODULE.format_frame(1.23456, -2.0, 181.0),
            "X:123.456,Y:-200.000,YAW:-179.00\r\n",
        )


if __name__ == "__main__":
    unittest.main()
