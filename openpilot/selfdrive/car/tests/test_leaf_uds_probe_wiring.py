#!/usr/bin/env python3
"""Desk tests for the EXPERIMENT-ONLY wiring of the Leaf UDS programming probe
into card's boot diagnostic window.

Mock communication and a mock card flow only. Nothing here touches a device or a
car. What can only be settled on the car is NOT tested (see
SILENCE_PROBE_WIRING_REPORT.md). These tests cover:
  - the ADAS-signal time-window judge (replaces the external boolean),
  - the persistent inhibit (cross-restart, consistent with always-false engage),
  - the card wiring: no send unless armed / in the diagnostic window / gates pass,
  - single-shot across a simulated multi-boot flow,
  - engage start permission stays always false after wiring.
"""
import unittest

from openpilot.selfdrive.car.experiments.leaf_uds_programming_probe import (
  ADAS_SIGNAL_MIN_WINDOW_S,
  ADAS_SIGNAL_MAX_GAP_S,
  PROBE_FRAME_DATA,
  PROBE_REQUEST_ADDRESS,
  PROBE_TX_BUS,
  TARGET_RECORDED_FW_IDENTITY,
  AdasSignalWindow,
  InMemoryInhibitStore,
  InMemoryReservationStore,
  controls_start_permission,
  make_reservation,
)
from openpilot.selfdrive.car.experiments.leaf_uds_probe_wiring import (
  ELM327_SAFETY_MODEL,
  ProbeWiring,
  panda_configured_ok,
  panda_safety_is_diagnostic,
)

BOOT = "boot-wiring"
NISSAN = 14  # SafetyModel.nissan


class FakeClock:
  def __init__(self, t=1000.0):
    self.t = t

  def __call__(self):
    return self.t


class Recorder:
  def __init__(self):
    self.sends = []

  def __call__(self, frames):
    self.sends.append(list(frames))


def good_inputs(**overrides):
  base = {
    "car_fingerprint": "NISSAN_LEAF",
    "controls_ready": False,
    "safety_models": [ELM327_SAFETY_MODEL],
    "controls_allowed_flags": [False],
    "gear_in_park": True,
    "speed_mps": 0.0,
    "brake_held": True,
    "accel_released": True,
    "acc_not_in_use": True,
    "inputs_fresh": True,
    "recorded_fw_identity": TARGET_RECORDED_FW_IDENTITY,
  }
  base.update(overrides)
  return base


def can_batch(ids_buses, nanos=0):
  """Build a can_capnp_to_list-shaped batch: [(nanos, [(addr, dat, src), ...])]."""
  frames = [(addr, b"\x00", bus) for addr, bus in ids_buses]
  return [(nanos, frames)]


def armed_wiring(clock, recorder, inhibit=None, created=None, expiry_s=60.0):
  res_store = InMemoryReservationStore()
  make_reservation(res_store, "NISSAN_LEAF", now_boot_id=BOOT,
                   now_monotonic=created if created is not None else clock.t,
                   expiry_s=expiry_s, inhibit_store=inhibit)
  w = ProbeWiring(recorder, reservation_store=res_store, inhibit_store=inhibit,
                  boot_id_fn=lambda: BOOT, monotonic_fn=clock)
  return w, res_store


def feed_continuous_signals(w, clock, span=None):
  """Feed bus-1 0x1C3 & 0x2B0 so the window judge reports present at clock.t."""
  span = (ADAS_SIGNAL_MIN_WINDOW_S + 0.05) if span is None else span
  start = clock.t
  t = start
  while t <= start + span:
    clock.t = t
    w.observe_can(can_batch([(0x1C3, 1), (0x2B0, 1)]))
    t += ADAS_SIGNAL_MAX_GAP_S / 2.0
  clock.t = start + span


# ----------------------------------------------------------------------------
# ADAS signal time-window judge
# ----------------------------------------------------------------------------

class TestAdasSignalWindow(unittest.TestCase):
  def test_absent_when_nothing_seen(self):
    self.assertFalse(AdasSignalWindow().present(100.0))

  def test_absent_with_only_one_signal(self):
    win = AdasSignalWindow()
    t = 100.0
    while t <= 100.0 + ADAS_SIGNAL_MIN_WINDOW_S + 0.1:
      win.observe(0x1C3, 1, t)
      t += ADAS_SIGNAL_MAX_GAP_S / 2
    self.assertFalse(win.present(t))

  def test_absent_before_min_window_elapsed(self):
    win = AdasSignalWindow()
    win.observe(0x1C3, 1, 100.0)
    win.observe(0x2B0, 1, 100.0)
    # Only a tiny span so far — not yet an established continuity window.
    win.observe(0x1C3, 1, 100.01)
    win.observe(0x2B0, 1, 100.01)
    self.assertFalse(win.present(100.01))

  def test_present_after_continuous_window(self):
    win = AdasSignalWindow()
    t = 100.0
    end = 100.0 + ADAS_SIGNAL_MIN_WINDOW_S + 0.05
    while t <= end:
      win.observe(0x1C3, 1, t)
      win.observe(0x2B0, 1, t)
      t += ADAS_SIGNAL_MAX_GAP_S / 2
    self.assertTrue(win.present(end))

  def test_absent_when_recent_gap_too_large(self):
    win = AdasSignalWindow()
    t = 100.0
    end = 100.0 + ADAS_SIGNAL_MIN_WINDOW_S + 0.05
    while t <= end:
      win.observe(0x1C3, 1, t)
      win.observe(0x2B0, 1, t)
      t += ADAS_SIGNAL_MAX_GAP_S / 2
    # Signals stopped: now is well past the last sighting.
    self.assertFalse(win.present(end + ADAS_SIGNAL_MAX_GAP_S * 3))

  def test_ignores_wrong_bus_and_wrong_id(self):
    win = AdasSignalWindow()
    t = 100.0
    end = 100.0 + ADAS_SIGNAL_MIN_WINDOW_S + 0.05
    while t <= end:
      win.observe(0x1C3, 2, t)   # wrong bus
      win.observe(0x180, 1, t)   # wrong id
      t += ADAS_SIGNAL_MAX_GAP_S / 2
    self.assertFalse(win.present(end))


# ----------------------------------------------------------------------------
# Persistent inhibit
# ----------------------------------------------------------------------------

class TestPersistentInhibit(unittest.TestCase):
  def test_default_not_inhibited(self):
    self.assertFalse(InMemoryInhibitStore().is_inhibited())

  def test_make_reservation_arms_inhibit(self):
    inhibit = InMemoryInhibitStore()
    self.assertFalse(inhibit.is_inhibited())
    make_reservation(InMemoryReservationStore(), "NISSAN_LEAF",
                     now_boot_id=BOOT, now_monotonic=1.0, inhibit_store=inhibit)
    self.assertTrue(inhibit.is_inhibited())

  def test_inhibit_arm_is_idempotent_keeps_first(self):
    inhibit = InMemoryInhibitStore()
    make_reservation(InMemoryReservationStore(), "NISSAN_LEAF",
                     now_boot_id=BOOT, now_monotonic=1.0, inhibit_store=inhibit)
    first = inhibit.load()
    make_reservation(InMemoryReservationStore(), "NISSAN_LEAF",
                     now_boot_id="other", now_monotonic=99.0, inhibit_store=inhibit)
    self.assertEqual(inhibit.load(), first)

  def test_controls_start_permission_false_with_and_without_inhibit(self):
    self.assertFalse(controls_start_permission())
    self.assertFalse(controls_start_permission(InMemoryInhibitStore()))
    inhibit = InMemoryInhibitStore()
    make_reservation(InMemoryReservationStore(), "NISSAN_LEAF",
                     now_boot_id=BOOT, now_monotonic=1.0, inhibit_store=inhibit)
    self.assertFalse(controls_start_permission(inhibit))


# ----------------------------------------------------------------------------
# Diagnostic-stage helpers
# ----------------------------------------------------------------------------

class TestDiagnosticStageHelpers(unittest.TestCase):
  def test_diagnostic_requires_nonempty_all_elm327(self):
    self.assertFalse(panda_safety_is_diagnostic([]))                    # fail-close
    self.assertTrue(panda_safety_is_diagnostic([ELM327_SAFETY_MODEL]))
    self.assertFalse(panda_safety_is_diagnostic([NISSAN]))
    self.assertFalse(panda_safety_is_diagnostic([ELM327_SAFETY_MODEL, NISSAN]))

  def test_panda_configured_ok_requires_no_controls_allowed(self):
    self.assertTrue(panda_configured_ok([False]))
    self.assertFalse(panda_configured_ok([True]))
    self.assertFalse(panda_configured_ok([False, True]))


# ----------------------------------------------------------------------------
# Wiring: fire conditions
# ----------------------------------------------------------------------------

class TestWiringFire(unittest.TestCase):
  def test_unarmed_never_sends(self):
    clock, rec = FakeClock(), Recorder()
    w = ProbeWiring(rec, reservation_store=InMemoryReservationStore(),
                    inhibit_store=InMemoryInhibitStore(),
                    boot_id_fn=lambda: BOOT, monotonic_fn=clock)
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs())
    self.assertFalse(out.fired)
    self.assertEqual(rec.sends, [])

  def test_fail_close_recorded_fw_identity_blank_blocks(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    # Default card wiring passes "" for the 0x75D identity (not read at startup).
    out = w.maybe_fire(**good_inputs(recorded_fw_identity=""))
    self.assertFalse(out.fired)
    self.assertIn("recorded_fw_identity", out.reason)
    self.assertEqual(rec.sends, [])

  def test_fires_exactly_frozen_frame_when_all_conditions_met(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec, inhibit=InMemoryInhibitStore())
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs())
    self.assertTrue(out.fired)
    self.assertEqual(len(rec.sends), 1)
    self.assertEqual(len(rec.sends[0]), 1)
    frame = rec.sends[0][0]
    self.assertEqual(frame.address, PROBE_REQUEST_ADDRESS)
    self.assertEqual(frame.src, PROBE_TX_BUS)
    self.assertEqual(frame.dat, PROBE_FRAME_DATA)

  def test_no_fire_without_signal_window(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    # No signals fed → target_adas_signals_present is False (fail-close).
    out = w.maybe_fire(**good_inputs())
    self.assertFalse(out.fired)
    self.assertIn("target_adas_signals_present", out.reason)
    self.assertEqual(rec.sends, [])

  def test_no_fire_when_controls_ready(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs(controls_ready=True))
    self.assertFalse(out.fired)
    self.assertEqual(rec.sends, [])

  def test_no_fire_outside_diagnostic_safety_mode(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs(safety_models=[NISSAN]))
    self.assertFalse(out.fired)
    self.assertEqual(rec.sends, [])

  def test_no_fire_with_no_panda_state(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs(safety_models=[], controls_allowed_flags=[]))
    self.assertFalse(out.fired)
    self.assertEqual(rec.sends, [])

  def test_no_fire_when_not_parked(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs(gear_in_park=False))
    self.assertFalse(out.fired)
    self.assertEqual(rec.sends, [])


# ----------------------------------------------------------------------------
# Wiring: single-shot across a simulated multi-boot flow
# ----------------------------------------------------------------------------

class TestWiringSingleShot(unittest.TestCase):
  def test_repeated_calls_in_one_boot_fire_at_most_once(self):
    clock, rec = FakeClock(), Recorder()
    w, _ = armed_wiring(clock, rec)
    feed_continuous_signals(w, clock)
    for _ in range(40):
      w.maybe_fire(**good_inputs())
    self.assertEqual(len(rec.sends), 1)

  def test_consumed_reservation_blocks_next_boot(self):
    clock, rec = FakeClock(), Recorder()
    # Boot 1: arm, fire once.
    res_store = InMemoryReservationStore()
    make_reservation(res_store, "NISSAN_LEAF", now_boot_id=BOOT,
                     now_monotonic=clock.t, expiry_s=60.0)
    w1 = ProbeWiring(rec, reservation_store=res_store,
                     boot_id_fn=lambda: BOOT, monotonic_fn=clock)
    feed_continuous_signals(w1, clock)
    self.assertTrue(w1.maybe_fire(**good_inputs()).fired)
    self.assertEqual(len(rec.sends), 1)

    # Boot 2: fresh wiring + fresh signal window, SAME persisted (consumed)
    # reservation, same boot id. Must NOT fire again.
    clock2, rec2 = FakeClock(2000.0), Recorder()
    w2 = ProbeWiring(rec2, reservation_store=res_store,
                     boot_id_fn=lambda: BOOT, monotonic_fn=clock2)
    feed_continuous_signals(w2, clock2)
    out = w2.maybe_fire(**good_inputs())
    self.assertFalse(out.fired)
    self.assertEqual(rec2.sends, [])

  def test_wiring_controls_start_permission_always_false(self):
    clock, rec = FakeClock(), Recorder()
    inhibit = InMemoryInhibitStore()
    w, _ = armed_wiring(clock, rec, inhibit=inhibit)
    self.assertFalse(w.controls_start_permission())
    feed_continuous_signals(w, clock)
    self.assertTrue(w.maybe_fire(**good_inputs()).fired)
    # Still false after a successful fire (and with the inhibit now armed).
    self.assertFalse(w.controls_start_permission())


if __name__ == "__main__":
  unittest.main()
