"""Check the shipped CAN database without a board or the native USB library."""

import unittest
from pathlib import Path

import cantools


class TestCanDatabase(unittest.TestCase):
    def test_motor_error_keeps_high_bits(self):
        db = cantools.database.load_file(Path(__file__).with_name("odrive-cansimple.dbc"))
        unbalanced_phases = 1 << 35
        for node in range(8):
            msg = db.get_message_by_frame_id((node << 5) | 0x003)
            for error in (0, 1, unbalanced_phases, unbalanced_phases | 1, 1 << 63):
                with self.subTest(node=node, error=error):
                    payload = error.to_bytes(8, "little")
                    self.assertEqual(msg.decode(payload, decode_choices=False)["Motor_Error"], error)
                    self.assertEqual(msg.encode({"Motor_Error": error}), payload)


if __name__ == "__main__":
    unittest.main()
