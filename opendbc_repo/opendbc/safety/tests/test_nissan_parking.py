import unittest

from opendbc.can import CANPacker
from opendbc.car.structs import CarParams
from opendbc.car.nissan.nissancan import nissan_checksum
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import make_msg, state_buffer
from opendbc.car.nissan.values import NissanSafetyFlags
from opendbc.sunnypilot.car.nissan.values import NissanSafetyFlagsSP


class TestNissanParkingSafety(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(NissanSafetyFlagsSP.LEAF | NissanSafetyFlagsSP.PPP_INTERLOCK)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, 0)
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)
    self.packer = CANPacker("nissan_leaf_2018_generated")
    self.t = 0

  def tearDown(self):
    # every hook runs on two copies of the safety state and compares them, see common.SafetyTestBase:
    # the PPP state is in the copies, so both must have seen each frame exactly once
    self.assertFalse(self.safety.safety_redundancy_fault)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])

  def msg(self, name, bus, values):
    addr, dat, _ = self.packer.make_can_msg(name, bus, values)
    if addr == 0x169:
      dat = dat[:7] + bytes([nissan_checksum(dat[:7])])
    return libsafety_py.make_CANPacket(addr, bus, dat)

  def parking(self, active, bus=2):
    return self.msg('LKAS', bus, {'PPP_ACTIVE_CANDIDATE': active})

  def rx(self, msg):
    self.t += 10000
    self.safety.set_timer(self.t)
    return self.safety.safety_rx_hook(msg)

  def main(self, on):
    self.rx(self.msg('CRUISE_THROTTLE', 0, {'CRUISE_AVAILABLE': on}))

  def assert_blocked(self):
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for addr, bus in [(0x169, 0), (0x2b1, 0), (0x4cc, 0), (0x239, 2)]:
      self.assertFalse(self.safety.safety_tx_hook(make_msg(bus, addr)))

  def test_startup_and_rearm(self):
    self.main(True)
    self.assert_blocked()
    self.rx(self.parking(False))
    self.safety.set_controls_allowed(True)
    self.rx(self.parking(True))
    self.assert_blocked()
    self.rx(self.parking(False))
    self.main(True)
    self.assert_blocked()
    self.main(False)
    self.assert_blocked()
    self.main(True)
    # MADS may now enable on this physical main rising edge; stock ACC is still off.
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.safety_tx_hook(make_msg(2, 0x239)))

  def test_cruise_and_main_cannot_enable_during_parking(self):
    self.rx(self.parking(True))
    for _ in range(3):
      self.rx(self.msg('CRUISE_STATE', 2, {'CRUISE_ENABLED': False}))
      self.rx(self.msg('CRUISE_STATE', 2, {'CRUISE_ENABLED': True}))
      self.main(False)
      self.main(True)
      self.assert_blocked()
      self.rx(self.parking(True))

  def test_forwarding_order_and_falling_edge(self):
    # Production FDCAN forwards BEFORE safety_rx_hook; exercise that exact order.
    first = self.parking(True)
    self.assertEqual(self.safety.safety_fwd_hook_packet(first), -1)
    self.rx(first)
    next_frame = self.parking(True)
    self.assertEqual(self.safety.safety_fwd_hook_packet(next_frame), 0)
    self.rx(next_frame)
    self.assert_blocked()
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x239), 2)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x2b1), 0)
    inactive = self.parking(False)
    # the EPS latches a fault without LKAS, so the camera keeps sending it until the host is unblocked
    self.assertEqual(self.safety.safety_fwd_hook_packet(inactive), 0)
    self.rx(inactive)
    self.assert_blocked()
    self.assertEqual(self.safety.safety_fwd_hook_packet(self.parking(False)), 0)

  def test_invalid_steering_never_forwarded(self):
    self.rx(self.parking(True))
    for kind in ['checksum', 'length', 'counter']:
      with self.subTest(kind=kind):
        msg = self.parking(True)
        if kind == 'checksum':
          msg[0].data[7] ^= 1
        elif kind == 'length':
          msg[0].data_len_code = 7
        else:
          # Advance beyond the two-missed-frame tolerance.
          for _ in range(3):
            msg = self.parking(True)
        self.assertEqual(self.safety.safety_fwd_hook_packet(msg), -1)

  def test_timeout_and_bad_checksum_require_rearm(self):
    for timeout in [True, False]:
      with self.subTest(timeout=timeout):
        self.setUp()
        self.rx(self.parking(False))
        if timeout:
          self.t += 100001
          self.safety.set_timer(self.t)
          self.assertFalse(self.safety.safety_tx_hook(make_msg(2, 0x239)))
        else:
          msg = self.parking(False)
          msg[0].data[7] ^= 1
          self.rx(msg)
        self.rx(self.parking(False))
        self.assert_blocked()

  def test_small_counter_gaps_and_timeout_with_timer_wrap(self):
    self.rx(self.parking(True))
    for missed in [1, 2]:
      for _ in range(missed):
        self.parking(True)
      msg = self.parking(True)
      self.assertEqual(self.safety.safety_fwd_hook_packet(msg), 0)
      self.rx(msg)
    self.safety.set_timer(0xfffffff0)
    self.safety.safety_rx_hook(self.parking(True))
    self.safety.set_timer(100000)
    self.assertEqual(self.safety.safety_fwd_hook_packet(self.parking(True)), -1)
    self.assert_blocked()

  def test_mads_options_and_duplicate_counter(self):
    for enabled, disengage, pause in [(False, False, False), (True, True, False), (True, False, True)]:
      with self.subTest(mads=(enabled, disengage, pause)):
        self.setUp()
        self.safety.set_mads_params(enabled, disengage, pause)
        self.safety.set_controls_allowed(True)
        self.safety.set_controls_allowed_lateral(True)
        msg = self.parking(True)
        self.rx(msg)
        self.assert_blocked()
        self.assertEqual(self.safety.safety_fwd_hook_packet(msg), -1)
        self.rx(msg)
        self.assertEqual(self.safety.safety_fwd_hook_packet(msg), -1)
        self.rx(self.parking(False))
        self.assert_blocked()

  def test_wrong_bus_and_relay_fault(self):
    self.rx(self.parking(False, bus=0))
    self.main(True)
    self.assert_blocked()
    self.rx(self.parking(True))
    self.safety.set_relay_malfunction(True)
    self.assertEqual(self.safety.safety_fwd_hook_packet(self.parking(True)), -1)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x239), -1)

  # *** dual-copy safety core ***

  def test_steady_stream_counts_each_frame_once(self):
    # a port with the PPP state outside the two copies processed every frame twice, saw a repeated
    # counter on the second pass and latched the fault: the interlock never released
    self.rx(self.parking(False))
    for i in range(300):
      self.rx(self.parking(False))
      if i % 10 == 0:
        self.main(True)
      if i % 100 == 0:
        self.safety.safety_tick()
      self.assertTrue(self.safety.safety_tx_hook(make_msg(2, 0x239)), f"frame {i}")
      self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:], f"frame {i}")
    self.assertFalse(self.safety.safety_a.state.nissan_ppp.rearm)

  def test_counter_jump_and_repeat_in_rx_require_rearm(self):
    for skipped in [0, 3, 15]:
      with self.subTest(skipped=skipped):
        self.setUp()
        self.rx(self.parking(False))
        for _ in range(skipped):
          self.parking(False)
        msg = self.parking(False)
        if skipped == 0:
          self.rx(msg)  # the same frame again: a repeated counter
        self.rx(msg)
        self.assertTrue(self.safety.safety_a.state.nissan_ppp.rearm)
        self.rx(self.parking(False))
        self.assert_blocked()

  def test_timeout_without_rx_requires_rearm(self):
    # the tick doesn't run the interlock, TX and the next RX latch the timeout before deciding
    self.rx(self.parking(False))
    self.assertTrue(self.safety.safety_tx_hook(make_msg(2, 0x239)))
    self.t += 100001
    self.safety.set_timer(self.t)
    self.safety.safety_tick()
    self.assertEqual(self.safety.safety_fwd_hook_packet(make_msg(0, 0x239)), 2)  # blocked host: driver's buttons pass
    self.assertFalse(self.safety.safety_tx_hook(make_msg(2, 0x239)))
    self.assertTrue(self.safety.safety_a.state.nissan_ppp.rearm)
    self.rx(self.parking(False))
    self.assert_blocked()

  def test_no_rearm_while_cruise_engaged(self):
    self.rx(self.parking(True))
    self.rx(self.parking(False))
    self.rx(self.msg('CRUISE_STATE', 2, {'CRUISE_ENABLED': True}))
    for on in [False, True]:
      self.main(on)
      self.rx(self.parking(False))
    self.assert_blocked()
    self.rx(self.msg('CRUISE_STATE', 2, {'CRUISE_ENABLED': False}))
    for on in [False, True]:
      self.main(on)
      self.rx(self.parking(False))
    self.assertTrue(self.safety.safety_tx_hook(make_msg(2, 0x239)))

  def test_blocked_tx_leaves_steering_limit_state(self):
    # the interlock refuses TX before nissan_tx_hook, so a refused command doesn't move the angle limits
    self.safety.set_desired_angle_last(1234)
    self.rx(self.parking(True))
    self.assertFalse(self.safety.safety_tx_hook(self.msg('LKAS', 0, {'DESIRED_ANGLE': 10, 'LKA_ACTIVE': 1})))
    self.assertEqual(self.safety.safety_a.state.desired_angle_last, 1234)

  def test_redundancy_check_covers_ppp_state(self):
    self.rx(self.parking(True))
    # a corrupted copy decides differently, which is flagged and resynchronized from A
    self.safety.safety_b.state.nissan_ppp.active = False
    self.safety.safety_b.state.nissan_ppp.rearm = False
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x169), 0)
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
    self.safety.safety_redundancy_fault = False
    # and the 1Hz tick compares the whole state
    self.safety.safety_b.state.nissan_ppp.main_off_seen = True
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.safety.safety_redundancy_fault = False

  def test_forwarding_of_other_messages(self):
    self.rx(self.parking(True))
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x4cc), 0)  # blocked host: stock HUD passes
    for bus, addr, fwd_bus in [(0, 0x185, 2), (2, 0x30f, 0), (2, 0x239, 0), (1, 0x169, -1)]:
      with self.subTest(bus=bus, addr=addr):
        self.assertEqual(self.safety.safety_fwd_hook(bus, addr), fwd_bus)
        self.assertEqual(self.safety.safety_fwd_hook_packet(make_msg(bus, addr)), fwd_bus)

  def test_forwarding_while_host_in_control(self):
    # the host's LKAS, HUD and CRUISE_THROTTLE replace the stock ones, everything else passes
    self.rx(self.parking(False))
    self.assertTrue(self.safety.safety_tx_hook(make_msg(2, 0x239)))
    for bus, addr, fwd_bus in [(2, 0x169, -1), (2, 0x2b1, -1), (2, 0x4cc, -1), (0, 0x239, -1),
                               (0, 0x185, 2), (2, 0x30f, 0), (2, 0x239, 0), (0, 0x2b1, 2)]:
      with self.subTest(bus=bus, addr=addr):
        self.assertEqual(self.safety.safety_fwd_hook(bus, addr), fwd_bus)

  def test_forwarding_counter_window(self):
    # a PPP frame is forwarded only 1 to 3 counts after the last camera LKAS frame with a valid checksum
    for gap in range(6):
      with self.subTest(gap=gap):
        self.setUp()
        msg = self.parking(True)
        self.rx(msg)
        for _ in range(gap):
          msg = self.parking(True)
        self.assertEqual(self.safety.safety_fwd_hook_packet(msg), 0 if 1 <= gap <= 3 else -1)

  def lkas_source(self):
    # one 100Hz cycle in firmware order: who sends LKAS to the EPS, the camera (stock), the host, or nobody
    frame = self.parking(False)
    stock = self.safety.safety_fwd_hook_packet(frame) == 0
    self.rx(frame)
    host = bool(self.safety.safety_tx_hook(self.msg('LKAS', 0, {'DESIRED_ANGLE': 0})))
    return stock, host

  def test_eps_always_gets_lkas(self):
    # exactly one of the camera and the host sends LKAS: with neither, the EPS faults within 0.1s
    STOCK, HOST = (True, False), (False, True)
    for fault in ['parking', 'timeout', 'checksum', 'counter']:
      with self.subTest(fault=fault):
        self.setUp()
        self.rx(self.parking(False))
        for _ in range(20):
          self.assertEqual(self.lkas_source(), HOST)

        if fault == 'parking':
          self.rx(self.parking(True))
        elif fault == 'timeout':
          self.t += 500000
        elif fault == 'checksum':
          msg = self.parking(False)
          msg[0].data[7] ^= 1
          self.rx(msg)
        else:
          for _ in range(5):
            self.parking(False)
          self.rx(self.parking(False))

        self.lkas_source()  # a single frame may be dropped around the fault
        for _ in range(200):
          self.assertEqual(self.lkas_source(), STOCK)
        # the host takes over from the camera without a gap
        self.main(False)
        self.assertEqual(self.lkas_source(), STOCK)
        self.main(True)
        for _ in range(20):
          self.assertEqual(self.lkas_source(), HOST)

  def test_unexpected_ppp_frame_not_forwarded(self):
    # while blocked without PPP, the first PPP frame waits for rx like on any other PPP start
    self.rx(self.parking(True))
    self.rx(self.parking(False))
    first = self.parking(True)
    self.assertEqual(self.safety.safety_fwd_hook_packet(first), -1)
    self.rx(first)
    self.assertEqual(self.safety.safety_fwd_hook_packet(self.parking(True)), 0)

  def test_other_configs_unaffected(self):
    for param_sp, param in [(NissanSafetyFlagsSP.LEAF, 0),
                            (NissanSafetyFlagsSP.DEFAULT, 0),
                            (NissanSafetyFlagsSP.PPP_INTERLOCK, 0),
                            (NissanSafetyFlagsSP.LEAF | NissanSafetyFlagsSP.PPP_INTERLOCK, NissanSafetyFlags.ALT_EPS_BUS)]:
      with self.subTest(param_sp=param_sp, param=param):
        leaf = bool(param_sp & NissanSafetyFlagsSP.LEAF)  # the Leaf TX list statically blocks CRUISE_THROTTLE
        self.safety.set_current_safety_param_sp(param_sp)
        self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, param)
        self.safety.init_tests()
        self.assertFalse(self.safety.safety_a.setup.nissan_ppp_interlock)
        self.rx(self.parking(True))
        self.assertTrue(self.safety.safety_tx_hook(make_msg(0, 0x2b1)))
        for bus, addr in [(2, 0x169), (2, 0x2b1), (2, 0x4cc)]:
          self.assertEqual(self.safety.safety_fwd_hook(bus, addr), -1)
        self.assertEqual(self.safety.safety_fwd_hook_packet(self.parking(True)), -1)
        self.assertEqual(self.safety.safety_fwd_hook(0, 0x239), -1 if leaf else 2)
        self.assertEqual(self.safety.safety_fwd_hook_packet(make_msg(0, 0x239)), -1 if leaf else 2)

  def test_packet_forwarding_without_hook(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, 0)
    self.assertEqual(self.safety.safety_fwd_hook_packet(make_msg(0, 0x123)), self.safety.safety_fwd_hook(0, 0x123))
    self.assertEqual(self.safety.safety_fwd_hook_packet(make_msg(0, 0x123)), 2)


if __name__ == '__main__':
  unittest.main()
