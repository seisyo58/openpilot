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
  - engage start permission stays always false after wiring,
  - the probe-specific 0x75D ``22 F1 88`` identity query (blocker B.3): ISO-TP
    reassembly with realistic 0x77D frames, fail-closed parsing, diagnostic-stage
    gating of the query, and the end-to-end identity -> gate -> single fire path.
"""
import sys
import time
import unittest
from pathlib import Path

# opendbc lives in opendbc_repo/ (on device it is symlinked onto PYTHONPATH).
try:
  import opendbc.car.isotp_parallel_query  # noqa: F401
except ImportError:
  sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "opendbc_repo"))
from opendbc.car.can_definitions import CanData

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
  safety_model_value,
)
from openpilot.selfdrive.car.experiments.leaf_uds_fw_identity import (
  IDENTITY_REQUEST_ADDRESS,
  IDENTITY_RESPONSE_ADDRESS,
  IDENTITY_TOTAL_TIMEOUT_S,
  _isotp_query,
  parse_identity_response,
  query_identity,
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


# ----------------------------------------------------------------------------
# 0x75D identity query (blocker B.3)
# ----------------------------------------------------------------------------

def h(x: str) -> bytes:
  return bytes.fromhex(x.replace(" ", ""))


# Expected TX frames of the identity query (opendbc ISO-TP: 0x00 TX padding,
# flow control block size 0, STmin 10 ms).
ID_REQ_SF = h("03 22 F1 88 00 00 00 00")
ID_FC = h("30 00 0A 00 00 00 00 00")

# Realistic 0x77D answers. "284E76WK2E" -> 62 F1 88 + 10 ASCII = 13 bytes:
# first frame (6 data bytes) + one consecutive frame (7 data bytes, exactly full).
MATCH_FF = h("10 0D 62 F1 88 32 38 34")
MATCH_CF1 = h("21 45 37 36 57 4B 32 45")
# A longer identity "284E76WK2E-X1" (16 bytes): FF + CF1 + CF2 with 0xCC padding.
LONG_FF = h("10 10 62 F1 88 32 38 34")
LONG_CF1 = h("21 45 37 36 57 4B 32 45")
LONG_CF2 = h("22 2D 58 31 CC CC CC CC")
# Same-length different identity "284E76WK2F".
OTHER_CF1 = h("21 45 37 36 57 4B 32 46")
# Negative responses, single frame, 0xCC padded.
NRC_31_SF = h("03 7F 22 31 CC CC CC CC")  # requestOutOfRange
NRC_78_SF = h("03 7F 22 78 CC CC CC CC")  # responsePending (must NOT extend the wait)
# Wrong DID echo (F1 87) with otherwise realistic framing.
WRONG_DID_FF = h("10 0D 62 F1 87 32 38 34")
# Non-ASCII byte inside the identity body.
NONASCII_CF1 = h("21 45 37 36 57 4B 32 CC")
# Positive SF with no body.
EMPTY_BODY_SF = h("03 62 F1 88 CC CC CC CC")
# Two-byte positive SF (DID truncated).
SHORT_SF = h("02 62 F1 CC CC CC CC CC")

FAST = {"response_timeout_s": 0.05, "total_timeout_s": 0.3}


def fast_query(can_send, can_recv, **_kw):
  return _isotp_query(can_send, can_recv, **FAST)


class FakeIsoTpBus:
  """Card's can_send/can_recv backed by a scripted 0x75D ECU.

  ``on_request``: frames the ECU emits after the ``22 F1 88`` single frame.
  ``on_fc``: frames it emits after a flow-control frame.
  Frames are given as bytes (sent from ``rx_addr`` on ``rx_bus``) or as
  ``(addr, bytes, bus)`` tuples for off-address / off-bus noise.
  Every transmitted frame — identity query AND probe — is recorded in ``sent``.
  """

  def __init__(self, on_request=(), on_fc=(), rx_addr=IDENTITY_RESPONSE_ADDRESS, rx_bus=0, stream=None):
    self.on_request = list(on_request)
    self.on_fc = list(on_fc)
    self.rx_addr = rx_addr
    self.rx_bus = rx_bus
    self.stream = stream  # optional callable producing one frame per recv (pathological ECU)
    self.sent: list[tuple[int, bytes, int]] = []
    self.pending: list[CanData] = []

  def _frame(self, f):
    if isinstance(f, tuple):
      return CanData(*f)
    return CanData(self.rx_addr, f, self.rx_bus)

  def can_send(self, msgs):
    for m in msgs:
      addr, dat, bus = m[0], bytes(m[1]), m[2]
      self.sent.append((addr, dat, bus))
      if addr == IDENTITY_REQUEST_ADDRESS and bus == 0 and dat[:4] == h("03 22 F1 88"):
        self.pending += [self._frame(f) for f in self.on_request]
      elif addr == IDENTITY_REQUEST_ADDRESS and bus == 0 and dat[0] == 0x30:
        self.pending += [self._frame(f) for f in self.on_fc]

  def can_recv(self, wait_for_one=False):
    if self.stream is not None:
      f = self.stream()
      if f is not None:
        self.pending.append(self._frame(f))
    out = [list(self.pending)] if self.pending else []
    self.pending = []
    return out

  def identity_frames(self):
    return [f for f in self.sent if f[0] == IDENTITY_REQUEST_ADDRESS and f[1] != PROBE_FRAME_DATA]

  def probe_frames(self):
    return [f for f in self.sent if f == (PROBE_REQUEST_ADDRESS, PROBE_FRAME_DATA, PROBE_TX_BUS)]


def match_bus():
  return FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[MATCH_CF1])


class TestIdentityIsoTpParsing(unittest.TestCase):
  """Real opendbc ISO-TP reassembly over a scripted bus + strict validation."""

  def run_query(self, bus):
    return query_identity(bus.can_send, bus.can_recv, query_fn=fast_query)

  def test_first_plus_consecutive_frame_match(self):
    bus = match_bus()
    res = self.run_query(bus)
    self.assertEqual(res.identity, "284E76WK2E")
    self.assertEqual(res.identity, TARGET_RECORDED_FW_IDENTITY)
    self.assertEqual(res.reason, "ok")
    # Only the read request and one flow control, both to 0x75D on bus 0.
    self.assertEqual(bus.sent, [(0x75D, ID_REQ_SF, 0), (0x75D, ID_FC, 0)])

  def test_two_consecutive_frames_with_cc_padding_pass_through_as_is(self):
    bus = FakeIsoTpBus(on_request=[LONG_FF], on_fc=[LONG_CF1, LONG_CF2])
    res = self.run_query(bus)
    self.assertEqual(res.identity, "284E76WK2E-X1")  # padding stripped by ISO-TP length
    self.assertNotEqual(res.identity, TARGET_RECORDED_FW_IDENTITY)

  def test_different_identity_passes_through(self):
    res = self.run_query(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[OTHER_CF1]))
    self.assertEqual(res, ("284E76WK2F", "ok"))

  def test_negative_response_is_empty(self):
    bus = FakeIsoTpBus(on_request=[NRC_31_SF])
    res = self.run_query(bus)
    self.assertEqual(res.identity, "")
    self.assertEqual(res.reason, "negative_response:0x31")
    self.assertEqual(bus.sent, [(0x75D, ID_REQ_SF, 0)])  # no FC for a single frame

  def test_response_pending_is_negative_and_does_not_extend_wait(self):
    t0 = time.monotonic()
    res = self.run_query(FakeIsoTpBus(on_request=[NRC_78_SF]))
    self.assertEqual(res.identity, "")
    self.assertTrue(res.reason.startswith("negative_response"))
    self.assertLess(time.monotonic() - t0, 0.25)

  def test_wrong_did_is_empty(self):
    res = self.run_query(FakeIsoTpBus(on_request=[WRONG_DID_FF], on_fc=[MATCH_CF1]))
    self.assertEqual(res, ("", "wrong_did"))

  def test_non_ascii_is_empty(self):
    res = self.run_query(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[NONASCII_CF1]))
    self.assertEqual(res, ("", "non_ascii"))

  def test_empty_body_and_short_are_empty(self):
    self.assertEqual(self.run_query(FakeIsoTpBus(on_request=[EMPTY_BODY_SF])), ("", "short_response"))
    self.assertEqual(self.run_query(FakeIsoTpBus(on_request=[SHORT_SF])), ("", "short_response"))

  def test_no_answer_is_empty(self):
    bus = FakeIsoTpBus()
    res = self.run_query(bus)
    self.assertEqual(res, ("", "no_answer"))
    self.assertEqual(bus.sent, [(0x75D, ID_REQ_SF, 0)])

  def test_missing_consecutive_frame_times_out_empty(self):
    res = self.run_query(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[]))
    self.assertEqual(res, ("", "no_answer"))

  def test_bad_consecutive_index_is_empty(self):
    res = self.run_query(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[h("22 45 37 36 57 4B 32 45")]))
    self.assertEqual(res.identity, "")

  def test_malformed_first_frame_is_empty(self):
    # FF announcing 5 bytes (must be >= 8) — invalid ISO-TP.
    res = self.run_query(FakeIsoTpBus(on_request=[h("10 05 62 F1 88 32 38 34")], on_fc=[MATCH_CF1]))
    self.assertEqual(res.identity, "")

  def test_answer_on_wrong_bus_is_ignored(self):
    bus = FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[MATCH_CF1], rx_bus=1)
    self.assertEqual(self.run_query(bus), ("", "no_answer"))
    self.assertEqual(bus.sent, [(0x75D, ID_REQ_SF, 0)])  # never saw a FF -> no FC

  def test_answer_on_wrong_address_is_ignored(self):
    for addr in (0x765, 0x77E, 0x727):
      bus = FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[MATCH_CF1], rx_addr=addr)
      self.assertEqual(self.run_query(bus), ("", "no_answer"), hex(addr))

  def test_noise_on_other_ids_does_not_disturb_match(self):
    noise = [(0x77D, MATCH_FF, 1), (0x727, h("03 7F 22 11 00 00 00 00"), 0), (0x1C3, h("00" * 8), 1)]
    bus = FakeIsoTpBus(on_request=noise + [MATCH_FF], on_fc=[MATCH_CF1])
    self.assertEqual(self.run_query(bus).identity, "284E76WK2E")

  def test_query_error_is_empty(self):
    def boom(*_a, **_k):
      raise RuntimeError("socket gone")
    self.assertEqual(query_identity(None, None, query_fn=boom), ("", "query_error:RuntimeError"))

  def test_default_bounds_cap_endless_responder(self):
    # Pathological ECU: FF announcing 4095 bytes, then valid CFs forever. Each CF
    # extends the per-response timeout, so only the hard total timeout ends it.
    idx = [0]

    def stream():
      if idx[0] == 0:
        return None
      f = bytes([0x20 | (idx[0] & 0xF)]) + b"A" * 7
      idx[0] += 1
      time.sleep(0.005)
      return f

    bus = FakeIsoTpBus(on_request=[h("1F FF 62 F1 88 41 41 41")], stream=stream)
    orig_send = bus.can_send

    def send(msgs):
      orig_send(msgs)
      if any(bytes(m[1])[0] == 0x30 for m in msgs):
        idx[0] = 1
    bus.can_send = send
    t0 = time.monotonic()
    res = query_identity(bus.can_send, bus.can_recv)  # production bounds
    elapsed = time.monotonic() - t0
    self.assertEqual(res.identity, "")
    self.assertLess(elapsed, IDENTITY_TOTAL_TIMEOUT_S + 0.5)

  def test_default_bounds_no_answer(self):
    bus = FakeIsoTpBus()
    t0 = time.monotonic()
    self.assertEqual(query_identity(bus.can_send, bus.can_recv), ("", "no_answer"))
    self.assertLess(time.monotonic() - t0, IDENTITY_TOTAL_TIMEOUT_S + 0.5)

  def test_parse_identity_response_direct(self):
    self.assertEqual(parse_identity_response(h("62 F1 88") + b"284E76WK2E"), ("284E76WK2E", "ok"))
    self.assertEqual(parse_identity_response(None).identity, "")
    self.assertEqual(parse_identity_response(b"").identity, "")
    self.assertEqual(parse_identity_response(h("7F 22")).identity, "")
    self.assertEqual(parse_identity_response(h("62 F1 88") + b"A" * 33), ("", "too_long"))
    self.assertEqual(parse_identity_response(h("50 85 00 32")), ("", "unexpected_service"))
    self.assertEqual(parse_identity_response(h("62 F1 88 00 32")), ("", "non_ascii"))


class TestSafetyModelValue(unittest.TestCase):
  def test_int_and_garbage(self):
    self.assertEqual(safety_model_value(3), 3)
    self.assertEqual(safety_model_value("elm327"), -1)
    self.assertEqual(safety_model_value(None), -1)

  def test_real_capnp_enum(self):
    # Regression: int(capnp enum) raises TypeError; the wiring must use .raw.
    try:
      from openpilot.cereal import log
    except Exception as e:  # pragma: no cover
      self.skipTest(f"cereal unavailable: {e}")
    m = log.Event.new_message()
    m.init('pandaStates', 2)
    m.pandaStates[0].safetyModel = 'elm327'
    m.pandaStates[1].safetyModel = 'nissan'
    with log.Event.from_bytes(m.to_bytes()) as r:
      models = [ps.safetyModel for ps in r.pandaStates]
      with self.assertRaises(TypeError):
        int(models[0])
      self.assertEqual([safety_model_value(x) for x in models], [ELM327_SAFETY_MODEL, NISSAN])
      self.assertFalse(panda_safety_is_diagnostic(models))
      self.assertTrue(panda_safety_is_diagnostic(models[:1]))


def query_kwargs(bus, **overrides):
  base = {
    "can_send": bus.can_send,
    "can_recv": bus.can_recv,
    "car_fingerprint": "NISSAN_LEAF",
    "passive": False,
    "controls_ready_fn": lambda: False,
    "panda_states_fn": lambda: ([ELM327_SAFETY_MODEL], [False]),
    "query_fn": fast_query,
  }
  base.update(overrides)
  return base


def armed_wiring_on_bus(clock, bus, **kw):
  """Armed wiring whose probe sender transmits on the SAME fake bus (like card)."""
  return armed_wiring(clock, bus.can_send, **kw)


class TestIdentityQueryGating(unittest.TestCase):
  """The 22 F1 88 query is issued only in the diagnostic stage, only when armed."""

  def assert_no_query(self, w, bus, reason):
    self.assertEqual(w.recorded_fw_identity, "")
    self.assertEqual(w.identity_query_reason, "skipped:" + reason)
    self.assertEqual(bus.sent, [])

  def test_queries_when_all_conditions_met(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    self.assertEqual(w.maybe_query_identity(**query_kwargs(bus)), "284E76WK2E")
    self.assertEqual(bus.identity_frames(), [(0x75D, ID_REQ_SF, 0), (0x75D, ID_FC, 0)])

  def test_unarmed_sends_nothing_and_skips_panda_read(self):
    clock, bus = FakeClock(), match_bus()
    w = ProbeWiring(bus.can_send, reservation_store=InMemoryReservationStore(),
                    inhibit_store=InMemoryInhibitStore(), boot_id_fn=lambda: BOOT, monotonic_fn=clock)
    called = []
    w.maybe_query_identity(**query_kwargs(bus, panda_states_fn=lambda: called.append(1) or ([3], [False])))
    self.assert_no_query(w, bus, "unarmed")
    self.assertEqual(called, [])

  def test_expired_or_consumed_reservation_sends_nothing(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus, created=clock.t - 61.0)
    w.maybe_query_identity(**query_kwargs(bus))
    self.assert_no_query(w, bus, "unarmed")

    clock, bus = FakeClock(), match_bus()
    w, store = armed_wiring_on_bus(clock, bus)
    store.consume(store.load())
    w.maybe_query_identity(**query_kwargs(bus))
    self.assert_no_query(w, bus, "unarmed")

  def test_not_after_controls_ready(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus, controls_ready_fn=lambda: True))
    self.assert_no_query(w, bus, "controls_ready")

  def test_controls_ready_recheck_just_before_tx(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    answers = iter([False, True])
    w.maybe_query_identity(**query_kwargs(bus, controls_ready_fn=lambda: next(answers)))
    self.assert_no_query(w, bus, "controls_ready")

  def test_not_when_safety_mode_not_elm327(self):
    for models in ([NISSAN], [ELM327_SAFETY_MODEL, NISSAN], [], [0]):
      clock, bus = FakeClock(), match_bus()
      w, _ = armed_wiring_on_bus(clock, bus)
      w.maybe_query_identity(**query_kwargs(bus, panda_states_fn=lambda m=models: (m, [False] * len(m))))
      self.assert_no_query(w, bus, "not_diagnostic_safety")

  def test_not_when_controls_allowed(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus, panda_states_fn=lambda: ([ELM327_SAFETY_MODEL], [True])))
    self.assert_no_query(w, bus, "controls_allowed")

  def test_not_for_other_car_or_passive(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus, car_fingerprint="NISSAN_ROGUE"))
    self.assert_no_query(w, bus, "not_target_car")

    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus, passive=True))
    self.assert_no_query(w, bus, "passive")

  def test_panda_read_error_fails_closed(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)

    def boom():
      raise RuntimeError("no pandaStates")
    w.maybe_query_identity(**query_kwargs(bus, panda_states_fn=boom))
    self.assert_no_query(w, bus, "error:RuntimeError")

  def test_query_attempted_at_most_once_per_process(self):
    clock, bus = FakeClock(), FakeIsoTpBus()  # ECU silent
    w, _ = armed_wiring_on_bus(clock, bus)
    self.assertEqual(w.maybe_query_identity(**query_kwargs(bus)), "")
    bus.on_request, bus.on_fc = [MATCH_FF], [MATCH_CF1]
    self.assertEqual(w.maybe_query_identity(**query_kwargs(bus)), "")
    self.assertEqual(bus.identity_frames(), [(0x75D, ID_REQ_SF, 0)])


class TestIdentityToFire(unittest.TestCase):
  """End to end: identity query result -> recorded_fw_identity gate -> fire."""

  def run_flow(self, bus, fire_calls=5):
    clock = FakeClock()
    w, store = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus))
    feed_continuous_signals(w, clock)
    outcomes = [w.maybe_fire(**good_inputs(recorded_fw_identity=w.recorded_fw_identity))
                for _ in range(fire_calls)]
    return w, store, outcomes

  def test_identity_match_enables_fire_exactly_once(self):
    bus = match_bus()
    w, store, outcomes = self.run_flow(bus)
    self.assertEqual(w.recorded_fw_identity, TARGET_RECORDED_FW_IDENTITY)
    self.assertEqual(outcomes[0].reason, "fired")
    self.assertTrue(all(o.reason == "already_fired" for o in outcomes[1:]))
    self.assertEqual(len(bus.probe_frames()), 1)
    # Everything that ever went on the wire: identity SF + FC, then the frozen probe frame.
    self.assertEqual(bus.sent, [(0x75D, ID_REQ_SF, 0), (0x75D, ID_FC, 0),
                                (PROBE_REQUEST_ADDRESS, PROBE_FRAME_DATA, PROBE_TX_BUS)])
    self.assertTrue(store.load().consumed)

  def assert_no_fire(self, bus, expected_identity):
    w, store, outcomes = self.run_flow(bus)
    self.assertEqual(w.recorded_fw_identity, expected_identity)
    self.assertTrue(all(o.reason == "gate:recorded_fw_identity" for o in outcomes), outcomes)
    self.assertEqual(bus.probe_frames(), [])
    self.assertFalse(store.load().consumed)

  def test_mismatch_identity_no_fire(self):
    self.assert_no_fire(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[OTHER_CF1]), "284E76WK2F")
    self.assert_no_fire(FakeIsoTpBus(on_request=[LONG_FF], on_fc=[LONG_CF1, LONG_CF2]), "284E76WK2E-X1")

  def test_timeout_no_answer_no_fire(self):
    self.assert_no_fire(FakeIsoTpBus(), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[]), "")

  def test_negative_response_no_fire(self):
    self.assert_no_fire(FakeIsoTpBus(on_request=[NRC_31_SF]), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[NRC_78_SF]), "")

  def test_wrong_did_and_parse_failures_no_fire(self):
    self.assert_no_fire(FakeIsoTpBus(on_request=[WRONG_DID_FF], on_fc=[MATCH_CF1]), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[NONASCII_CF1]), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[SHORT_SF]), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[h("10 05 62 F1 88 32 38 34")], on_fc=[MATCH_CF1]), "")

  def test_unexpected_bus_or_address_no_fire(self):
    self.assert_no_fire(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[MATCH_CF1], rx_bus=1), "")
    self.assert_no_fire(FakeIsoTpBus(on_request=[MATCH_FF], on_fc=[MATCH_CF1], rx_addr=0x765), "")

  def test_match_but_after_controls_ready_never_queries_nor_fires(self):
    clock, bus = FakeClock(), match_bus()
    w, _ = armed_wiring_on_bus(clock, bus)
    w.maybe_query_identity(**query_kwargs(bus, controls_ready_fn=lambda: True))
    feed_continuous_signals(w, clock)
    out = w.maybe_fire(**good_inputs(recorded_fw_identity=w.recorded_fw_identity, controls_ready=True))
    self.assertFalse(out.fired)
    self.assertEqual(bus.sent, [])

  def test_controls_start_permission_still_false_after_identity_match(self):
    bus = match_bus()
    w, _, _ = self.run_flow(bus)
    self.assertFalse(w.controls_start_permission())


class TestCardWiringSource(unittest.TestCase):
  """card.py cannot be imported here (heavy runtime); pin the wiring textually."""

  def setUp(self):
    self.src = (Path(__file__).resolve().parents[1] / "card.py").read_text()

  def test_identity_passed_from_query_not_blank(self):
    self.assertIn("recorded_fw_identity=self.leaf_probe.recorded_fw_identity", self.src)
    self.assertNotIn('recorded_fw_identity=""', self.src)

  def test_no_int_on_capnp_safety_model(self):
    self.assertNotIn("int(ps.safetyModel)", self.src)

  def test_identity_query_hooked_once_in_init_only(self):
    self.assertEqual(self.src.count("self.leaf_probe_identity_step()"), 1)
    init_body = self.src.split("def __init__", 1)[1].split("\n  def ", 1)[0]
    self.assertIn("self.leaf_probe_identity_step()", init_body)
    self.assertIn("if CI is None and not REPLAY:", init_body)


if __name__ == "__main__":
  unittest.main()
