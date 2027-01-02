import unittest

from opendbc.can import CANPacker, CANParser

DBC = "nissan_leaf_2018_generated"


class TestLeafDBC(unittest.TestCase):
  def parse(self, name, addr, dat, bus):
    parser = CANParser(DBC, [(name, 0)], bus)
    parser.update([(1, [(addr, dat, bus)])])
    return parser.vl[name]

  def test_signed_speed(self):
    for dat, speed, e_pedal in (("0000000000", 0, 0), ("0641000000", 100, 1), ("ff60000000", -10, 0), ("fff1000000", -1, 1)):
      vl = self.parse("EPEDAL_SETTINGS_2F4", 0x2F4, bytes.fromhex(dat), 0)
      self.assertEqual((vl["SIGNED_SPEED"], vl["E_PEDAL_ENABLED"]), (speed, e_pedal))

  def test_sonar_bytes(self):
    side = {"RIGHT_SIDE_1": 1, "RIGHT_SIDE_2": 2, "LEFT_SIDE_1": 4, "LEFT_SIDE_2": 5}
    for end, left, right, side_addr in (("FRONT", 0x304, 0x305, 0x386), ("REAR", 0x307, 0x308, 0x396)):
      for name, addr, size, signals in ((f"SONAR_{end}_1", left, 8, {"LEFT_CORNER": 0, "LEFT_CENTER": 3}),
                                        (f"SONAR_{end}_2", right, 6, {"RIGHT_CORNER": 0, "RIGHT_CENTER": 2}),
                                        (f"SONAR_{end}_SIDE", side_addr, 8, side)):
        vl = self.parse(name, addr, bytes(range(10, 10 + size)), 1)
        self.assertEqual(dict(vl), {f"SONAR_{end}_{sig}": 10 + byte for sig, byte in signals.items()})

  def test_existing_messages_still_pack(self):
    packer = CANPacker(DBC)
    _, dat, _ = packer.make_can_msg("EPEDAL_SETTINGS_2F4", 0, {"E_PEDAL_ENABLED": 1})
    self.assertEqual(dat, bytes.fromhex("0001000000"))


if __name__ == "__main__":
  unittest.main()
