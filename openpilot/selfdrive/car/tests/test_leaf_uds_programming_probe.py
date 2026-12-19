#!/usr/bin/env python3
"""Desk tests for the EXPERIMENT-ONLY Leaf UDS programming-session probe.

These prove the safety invariants with mock communication only. They never
touch a device or a car. What can only be settled on the car (0x75D's real
answer, session persistence, timeouts, DTCs) is NOT tested here — see
SILENCE_PROBE_IMPL_REPORT.md.
"""
import unittest

from openpilot.selfdrive.car.experiments.leaf_uds_programming_probe import (
  DEFAULT_RESERVATION_EXPIRY_S,
  EXPERIMENT_CONTROLS_START_PERMISSION,
  PROBE_FRAME_DATA,
  PROBE_REQUEST_ADDRESS,
  PROBE_TX_BUS,
  TARGET_RECORDED_FW_IDENTITY,
  GateSnapshot,
  InMemoryReservationStore,
  ProbeSender,
  Reservation,
  controls_start_permission,
  evaluate_gates,
  make_reservation,
)

BOOT = "boot-aaaa"
TARGET_FP = "NISSAN_LEAF"


def good_snapshot(**overrides) -> GateSnapshot:
  base = {
    "safety_mode_is_diagnostic": True,
    "controls_ready": False,
    "panda_configured_ok": True,
    "car_fingerprint_is_target": True,
    "recorded_fw_identity": TARGET_RECORDED_FW_IDENTITY,
    "gear_in_park": True,
    "speed_mps": 0.0,
    "brake_held": True,
    "accel_released": True,
    "acc_not_in_use": True,
    "inputs_fresh": True,
    "target_adas_signals_present": True,
  }
  base.update(overrides)
  return GateSnapshot(**base)


def valid_reservation(created_monotonic=100.0, expiry_s=DEFAULT_RESERVATION_EXPIRY_S,
                      boot_id=BOOT, consumed=False,
                      recorded_fw_identity=TARGET_RECORDED_FW_IDENTITY) -> Reservation:
  return Reservation(boot_id=boot_id, created_monotonic=created_monotonic, expiry_s=expiry_s,
                     target_fingerprint=TARGET_FP, recorded_fw_identity=recorded_fw_identity,
                     consumed=consumed)


class Recorder:
  """Mock can_send that records every frame list it is handed."""
  def __init__(self):
    self.sends: list = []

  def __call__(self, frames):
    self.sends.append(list(frames))

  @property
  def all_frames(self):
    return [f for batch in self.sends for f in batch]


def make_sender(recorder, store, now_mono=110.0, boot_id=BOOT, log_sink=None):
  return ProbeSender(
    can_send=recorder,
    store=store,
    boot_id_fn=lambda: boot_id,
    monotonic_fn=lambda: now_mono,
    log_fn=log_sink,
  )


class TestControlInhibition(unittest.TestCase):
  def test_start_permission_always_false(self):
    self.assertFalse(EXPERIMENT_CONTROLS_START_PERMISSION)
    self.assertFalse(controls_start_permission())


class TestUnarmed(unittest.TestCase):
  def test_no_reservation_never_sends(self):
    rec = Recorder()
    sender = make_sender(rec, InMemoryReservationStore(None))
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(out.reason, "unarmed")
    self.assertEqual(rec.all_frames, [])

  def test_expired_reservation_never_sends(self):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation(created_monotonic=0.0, expiry_s=60.0))
    sender = make_sender(rec, store, now_mono=1000.0)  # 1000 s old >> 60 s
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(out.reason, "reservation_invalid")
    self.assertEqual(rec.all_frames, [])

  def test_wrong_boot_reservation_never_sends(self):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation(boot_id="boot-OTHER"))
    sender = make_sender(rec, store, boot_id=BOOT)
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(out.reason, "reservation_invalid")
    self.assertEqual(rec.all_frames, [])

  def test_already_consumed_reservation_never_sends(self):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation(consumed=True))
    sender = make_sender(rec, store)
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(rec.all_frames, [])

  def test_reservation_with_wrong_fw_identity_never_sends(self):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation(recorded_fw_identity="WRONGFW123"))
    sender = make_sender(rec, store)
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(rec.all_frames, [])


class TestGates(unittest.TestCase):
  def _assert_blocked(self, snapshot, gate_name):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation())
    sender = make_sender(rec, store)
    out = sender.maybe_fire(snapshot)
    self.assertFalse(out.fired)
    self.assertTrue(out.reason.startswith("gate:"), out.reason)
    self.assertIn(gate_name, out.reason)
    self.assertEqual(rec.all_frames, [])

  def test_diagnostic_window_only_not_in_diag_stage(self):
    self._assert_blocked(good_snapshot(safety_mode_is_diagnostic=False), "safety_mode_is_diagnostic")

  def test_diagnostic_window_only_controls_ready(self):
    # Past the boot diagnostic window (controls started) => never fires.
    self._assert_blocked(good_snapshot(controls_ready=True), "controls_ready_is_false")

  def test_panda_config_gate(self):
    self._assert_blocked(good_snapshot(panda_configured_ok=False), "panda_configured_ok")

  def test_fingerprint_gate(self):
    self._assert_blocked(good_snapshot(car_fingerprint_is_target=False), "car_fingerprint_is_target")

  def test_fw_identity_gate(self):
    self._assert_blocked(good_snapshot(recorded_fw_identity="NOPE"), "recorded_fw_identity")

  def test_park_gate(self):
    self._assert_blocked(good_snapshot(gear_in_park=False), "gear_in_park")

  def test_speed_gate(self):
    self._assert_blocked(good_snapshot(speed_mps=2.0), "speed_zero")

  def test_brake_gate(self):
    self._assert_blocked(good_snapshot(brake_held=False), "brake_held")

  def test_accel_gate(self):
    self._assert_blocked(good_snapshot(accel_released=False), "accel_released")

  def test_acc_gate(self):
    self._assert_blocked(good_snapshot(acc_not_in_use=False), "acc_not_in_use")

  def test_freshness_gate(self):
    self._assert_blocked(good_snapshot(inputs_fresh=False), "inputs_fresh")

  def test_adas_signals_present_gate(self):
    self._assert_blocked(good_snapshot(target_adas_signals_present=False), "target_adas_signals_present")

  def test_all_gates_pass_is_firable(self):
    self.assertTrue(evaluate_gates(good_snapshot()).passed)


class TestHappyPathAndAllowlist(unittest.TestCase):
  def test_fires_exactly_the_frozen_frame(self):
    rec = Recorder()
    logs = []
    store = InMemoryReservationStore(valid_reservation())
    sender = make_sender(rec, store, log_sink=lambda e, x: logs.append((e, x)))
    out = sender.maybe_fire(good_snapshot())
    self.assertTrue(out.fired)
    self.assertEqual(out.reason, "fired")
    # Exactly one frame, and it is 10 85 -> 0x75D on bus 0.
    self.assertEqual(len(rec.all_frames), 1)
    frame = rec.all_frames[0]
    self.assertEqual(frame.address, 0x75D)
    self.assertEqual(frame.address, PROBE_REQUEST_ADDRESS)
    self.assertEqual(frame.src, PROBE_TX_BUS)
    self.assertEqual(frame.src, 0)
    self.assertEqual(frame.dat, PROBE_FRAME_DATA)
    # The payload decodes to UDS 10 85 (ISO-TP SF len 2).
    self.assertEqual(frame.dat[0], 0x02)
    self.assertEqual(frame.dat[1], 0x10)
    self.assertEqual(frame.dat[2], 0x85)
    # It was logged for audit.
    self.assertEqual(len(logs), 1)
    self.assertEqual(logs[0][0], "leaf_uds_programming_probe_fire")

  def test_no_api_to_send_any_other_payload_or_address(self):
    # Structural allowlist: the module exposes no way to emit a different frame.
    import openpilot.selfdrive.car.experiments.leaf_uds_programming_probe as mod
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation())
    sender = make_sender(rec, store)
    # No public/callable attribute accepts an address or payload argument.
    self.assertFalse(hasattr(sender, "send"))
    self.assertFalse(hasattr(sender, "send_frame"))
    self.assertFalse(hasattr(sender, "transmit"))
    # _build_probe_frame takes no arguments and is constant.
    import inspect
    sig = inspect.signature(mod._build_probe_frame)
    self.assertEqual(len(sig.parameters), 0)
    f1 = mod._build_probe_frame()
    f2 = mod._build_probe_frame()
    self.assertEqual(f1, f2)
    self.assertEqual(f1.address, 0x75D)
    # No session-return / identity / tester-present / comm-control payload exists.
    for forbidden in (b"\x10\x01", b"\x10\x03", b"\x22\xf1\x88", b"\x3e\x00",
                      b"\x28\x01\x01", b"\x11\x01", b"\x27"):
      self.assertNotIn(forbidden, PROBE_FRAME_DATA[1:])


class TestSingleShot(unittest.TestCase):
  def test_repeated_calls_fire_at_most_once(self):
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation())
    sender = make_sender(rec, store)
    first = sender.maybe_fire(good_snapshot())
    self.assertTrue(first.fired)
    for _ in range(50):
      again = sender.maybe_fire(good_snapshot())
      self.assertFalse(again.fired)
      self.assertEqual(again.reason, "already_fired")
    self.assertEqual(len(rec.all_frames), 1)

  def test_reservation_consumed_before_send_blocks_new_process(self):
    # Simulate a crash right after send: a brand-new sender over the SAME store
    # must not re-fire, because consume() persisted before the send.
    rec = Recorder()
    store = InMemoryReservationStore(valid_reservation())
    sender = make_sender(rec, store)
    self.assertTrue(sender.maybe_fire(good_snapshot()).fired)

    rec2 = Recorder()
    sender2 = make_sender(rec2, store)  # fresh process, same persisted store
    out = sender2.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(rec2.all_frames, [])

  def test_consume_happens_even_if_send_raises(self):
    def boom(_frames):
      raise RuntimeError("sendcan down")
    store = InMemoryReservationStore(valid_reservation())
    sender = ProbeSender(can_send=boom, store=store,
                         boot_id_fn=lambda: BOOT, monotonic_fn=lambda: 110.0)
    with self.assertRaises(RuntimeError):
      sender.maybe_fire(good_snapshot())
    # Reservation is consumed and the latch is set: no retry can re-fire.
    self.assertTrue(store.load().consumed)
    self.assertTrue(sender.fired)
    rec = Recorder()
    sender2 = make_sender(rec, store)
    self.assertFalse(sender2.maybe_fire(good_snapshot()).fired)
    self.assertEqual(rec.all_frames, [])


class TestReservationLifecycle(unittest.TestCase):
  def test_make_reservation_then_fire(self):
    store = InMemoryReservationStore(None)
    self.assertIsNone(store.load())  # default unarmed
    make_reservation(store, TARGET_FP, now_boot_id=BOOT, now_monotonic=100.0)
    rec = Recorder()
    sender = make_sender(rec, store, now_mono=130.0)  # within 60 s window
    self.assertTrue(sender.maybe_fire(good_snapshot()).fired)

  def test_make_reservation_default_not_expired_but_window_bounded(self):
    store = InMemoryReservationStore(None)
    make_reservation(store, TARGET_FP, now_boot_id=BOOT, now_monotonic=100.0)
    rec = Recorder()
    sender = make_sender(rec, store, now_mono=100.0 + DEFAULT_RESERVATION_EXPIRY_S + 1.0)
    out = sender.maybe_fire(good_snapshot())
    self.assertFalse(out.fired)
    self.assertEqual(out.reason, "reservation_invalid")


if __name__ == "__main__":
  unittest.main()
