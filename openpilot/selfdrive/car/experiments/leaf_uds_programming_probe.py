#!/usr/bin/env python3
"""
EXPERIMENT BUILD ONLY — Leaf ZE1 UDS programming-session single-shot probe.

Purpose
-------
Emit EXACTLY ONE CAN frame — UDS ``10 85`` (startDiagnosticSession, programming
mode) to the ADAS diagnostic address ``0x75D`` on bus 0 — during the boot-time
fingerprint diagnostic window, under a one-time operator reservation, so the
operator can observe on-car whether the ADAS unit answers ``50 85`` / ``7F 10 xx``
/ nothing and whether the ADAS-origin frames go quiet.

This module is a reconstruction of a lost ``session_probe.py`` design (the
original source is gone — see SILENCE_TEST1_REPORT.md). It is deliberately
NARROWER than the lost sender: the lost sender could emit several diagnostic
frames (``22 F1 88`` / ``10 01`` / ``10 03`` / ``10 01`` + flow control, up to 5
frames). This one can emit ONE frozen frame and nothing else.

Hard safety invariants (enforced structurally in code below, proven by tests):

1. ALLOWLIST — the only frame this module can put on the wire is ``10 85`` to
   ``0x75D`` on bus 0. There is NO parameter, anywhere, for address, bus or
   payload. The frame is a frozen module constant built by ``_build_probe_frame``
   from literals only. No other diagnostic command (session return ``10 01``,
   identity read ``22 F1 xx``, TesterPresent ``3E xx``, CommunicationControl
   ``28 xx``, ECUReset ``11 xx``, …) and no other address is reachable — there is
   no code path that constructs any other frame.

2. SINGLE-SHOT — at most one frame for the lifetime of the process AND across
   processes. The reservation is consumed (persisted) BEFORE the send, so a
   crash/retry cannot re-fire; an in-process latch blocks repeat calls.

3. NO SEND WHEN UNARMED — default state is unarmed (no reservation). Unarmed,
   expired, wrong-boot, consumed, or any failed gate => nothing is sent.

4. DIAGNOSTIC-WINDOW ONLY — fires only while the panda is in the boot diagnostic
   stage (ELM327 safety mode, relay closed, controls NOT ready). Outside that
   window it never fires.

5. CONTROL INHIBITION — on this experiment build normal control (engage) start
   permission is ALWAYS false.

Nothing here connects to a comma device, opens a socket, or sends on its own.
``maybe_fire`` sends only through the ``can_send`` callable injected by the
owner (card's own sendcan, in the real integration) and only when every
invariant above holds.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass, asdict
from typing import NamedTuple
from collections.abc import Callable


# ----------------------------------------------------------------------------
# Frozen allowlist — THE single permitted frame. Literals only.
# ----------------------------------------------------------------------------

# ADAS diagnostic server (request address). Answers appear on 0x77D.
PROBE_REQUEST_ADDRESS = 0x75D
PROBE_RESPONSE_ADDRESS = 0x77D
# Bus 0: with the harness relay closed in the diagnostic stage this reaches the
# ADAS-side wire (SILENCE_DESK_REPORT A.3 / route 67). Which side 0x75D sits on
# with the relay OPEN is unconfirmed, but the probe fires only relay-closed.
PROBE_TX_BUS = 0

# UDS startDiagnosticSession / programming session.
PROBE_UDS_SERVICE = 0x10
PROBE_UDS_SUBFUNCTION = 0x85

# ISO-TP single frame: PCI(0x02 = SF, len 2) + service + subfunction + padding.
# Padding byte 0x00 is a PLACEHOLDER (unconfirmed — the lost sender's request
# padding byte is unknown; this car's 0x77D responses pad with 0xCC).
_PROBE_PCI_SINGLE_FRAME_LEN2 = 0x02
PROBE_FRAME_DATA = bytes((
  _PROBE_PCI_SINGLE_FRAME_LEN2,
  PROBE_UDS_SERVICE,
  PROBE_UDS_SUBFUNCTION,
  0x00, 0x00, 0x00, 0x00, 0x00,
))

# Experiment build: normal control start permission is ALWAYS false (req. 4).
EXPERIMENT_CONTROLS_START_PERMISSION = False

# Recorded FW identity this probe is pinned to (route 66/67 — 0x75D 22 F1 88).
TARGET_RECORDED_FW_IDENTITY = "284E76WK2E"

# Reservation validity window. 60 s matches the lost design's "one-time, 60 s
# boot reservation" (SILENCE_TEST1 §Phase0, leaf_session_probe_ready.md).
DEFAULT_RESERVATION_EXPIRY_S = 60.0

# Default on-device reservation path (only used by the real integration; tests
# inject an in-memory store and never touch disk).
DEFAULT_RESERVATION_PATH = "/data/leaf-uds-programming-probe/reservation.json"

# Default on-device persistent-inhibit path. Created when a reservation is armed
# (leaf_session_probe_ready.md: 「起動前に永続抑止ファイルを作り」). It survives
# process restarts and is NEVER removed by this code — only an operator removes
# it, by hand, after confirming on-car recovery. On this experiment build engage
# permission is already always false, so the inhibit can only CONFIRM denial; it
# can never grant permission (see controls_start_permission).
DEFAULT_INHIBIT_PATH = "/data/leaf-uds-programming-probe/inhibit.json"

# --- ADAS signal time-window (0x1C3 / 0x2B0 continuity) -----------------------
# The target ADAS frames live on bus 1 at 100 Hz (SILENCE_DESK_REPORT A.1).
ADAS_SIGNAL_IDS = (0x1C3, 0x2B0)
ADAS_SIGNAL_BUS = 1
# PLACEHOLDER thresholds (lost source's exact numbers unknown — recorded as such
# in the report). Basis: the plan required the two signals continuing at
# 「事前20Hz以上」 → 50 ms period floor, and SILENCE_DESK_REPORT A.1 says a
# silence/continuity detector threshold must sit ABOVE the 21-23 ms logging floor;
# 50 ms clears both. The continuous-observation span 「約0.2秒」 is from
# leaf_uds_session_probe_plan.md step 4.
ADAS_SIGNAL_MAX_GAP_S = 0.05
ADAS_SIGNAL_MIN_WINDOW_S = 0.2


class ProbeFrame(NamedTuple):
  """A CAN frame to transmit. Deliberately the ONLY shape this module emits."""
  address: int
  dat: bytes
  src: int


def _build_probe_frame() -> ProbeFrame:
  """Build the one and only permitted frame, from module literals only.

  There is intentionally no argument. Callers cannot influence address, bus or
  payload. This is the structural allowlist: the single source of truth.
  """
  return ProbeFrame(PROBE_REQUEST_ADDRESS, PROBE_FRAME_DATA, PROBE_TX_BUS)


def controls_start_permission(inhibit_store: InhibitStore | None = None) -> bool:
  """Normal-control (engage) start permission on the experiment build.

  Always false (req. 4). Provided so the owning build can wire its engage gate
  to this and have the inhibition be a single, testable source of truth.

  An optional persistent-inhibit store can only ever make the answer MORE
  restrictive: ``base AND NOT inhibited``. Because the base is already false,
  the result stays false. This is what keeps the persistent-inhibit mechanism
  (leaf_session_probe_ready.md 「永続抑止」) CONSISTENT with this branch's
  always-false rule — the inhibit never grants permission, only confirms denial.
  """
  permitted = EXPERIMENT_CONTROLS_START_PERMISSION
  if inhibit_store is not None and inhibit_store.is_inhibited():
    permitted = False
  return permitted


# ----------------------------------------------------------------------------
# Gates — reconstructed from the lost design where the documents allow it.
# ----------------------------------------------------------------------------

@dataclass(frozen=True)
class GateSnapshot:
  """A snapshot of everything the fire gates inspect.

  The owner builds this from live CAN / panda / car state. Pure data so the
  gates are fully unit-testable without a device.

  Thresholds marked PLACEHOLDER are test values — the lost source's exact
  numbers are unconfirmed (recorded as such in the report).
  """
  # Diagnostic-window gates
  safety_mode_is_diagnostic: bool    # panda in ELM327 diag safety mode, relay closed
  controls_ready: bool               # ControlsReady — MUST be False to fire
  panda_configured_ok: bool          # observed Panda config matches diagnostic stage
  # Vehicle identity gates
  car_fingerprint_is_target: bool    # recognized car is the target Leaf
  recorded_fw_identity: str          # recorded 0x75D FW id; must equal target
  # Standstill / operator gates
  gear_in_park: bool
  speed_mps: float                   # must be ~0
  brake_held: bool
  accel_released: bool
  acc_not_in_use: bool
  # Freshness / precondition gates
  inputs_fresh: bool                 # gear/speed/pedal inputs are fresh
  target_adas_signals_present: bool  # 0x1C3 & 0x2B0 seen continuing before fire

  # PLACEHOLDER thresholds (unconfirmed vs lost source):
  speed_zero_threshold_mps: float = 0.1


# Which gates are reconstructed from which document — mirrored in the report.
GATE_PROVENANCE = {
  "safety_mode_is_diagnostic": "leaf_session_probe_implementation.md (CI.init..ControlsReady diag stage)",
  "controls_ready_is_false": "leaf_session_probe_ready.md (ControlsReady未設定)",
  "panda_configured_ok": "leaf_session_probe_ready.md (観測したPanda設定)",
  "car_fingerprint_is_target": "leaf_session_probe_implementation.md (対象車種)",
  "recorded_fw_identity": "leaf_uds_session_probe_ready.md (識別値284E76WK2E)",
  "gear_in_park": "leaf_uds_session_probe_plan.md step1 (Pレンジ)",
  "speed_zero": "leaf_uds_session_probe_plan.md step1 (速度0)",
  "brake_held": "leaf_uds_session_probe_plan.md step1 (ブレーキ保持)",
  "accel_released": "leaf_uds_session_probe_plan.md step1 (アクセルOFF)",
  "acc_not_in_use": "leaf_uds_session_probe_plan.md step1 (ACC OFF)",
  "inputs_fresh": "leaf_session_probe_implementation.md (入力鮮度)",
  "target_adas_signals_present": "leaf_session_probe_implementation.md (対象2信号が継続)",
}


@dataclass(frozen=True)
class GateResult:
  passed: bool
  failures: tuple[str, ...]


def evaluate_gates(s: GateSnapshot) -> GateResult:
  """Return which fire gates failed. All must pass to fire.

  Diagnostic-window-only (req) is enforced here: safety_mode_is_diagnostic AND
  NOT controls_ready. Outside the boot diagnostic stage these fail and the probe
  never fires.
  """
  failures: list[str] = []
  if not s.safety_mode_is_diagnostic:
    failures.append("safety_mode_is_diagnostic")
  if s.controls_ready:
    failures.append("controls_ready_is_false")
  if not s.panda_configured_ok:
    failures.append("panda_configured_ok")
  if not s.car_fingerprint_is_target:
    failures.append("car_fingerprint_is_target")
  if s.recorded_fw_identity != TARGET_RECORDED_FW_IDENTITY:
    failures.append("recorded_fw_identity")
  if not s.gear_in_park:
    failures.append("gear_in_park")
  if abs(s.speed_mps) > s.speed_zero_threshold_mps:
    failures.append("speed_zero")
  if not s.brake_held:
    failures.append("brake_held")
  if not s.accel_released:
    failures.append("accel_released")
  if not s.acc_not_in_use:
    failures.append("acc_not_in_use")
  if not s.inputs_fresh:
    failures.append("inputs_fresh")
  if not s.target_adas_signals_present:
    failures.append("target_adas_signals_present")
  return GateResult(passed=len(failures) == 0, failures=tuple(failures))


# ----------------------------------------------------------------------------
# ADAS signal time-window judge — replaces the external boolean for
# ``target_adas_signals_present`` with a continuity check on 0x1C3 / 0x2B0.
# ----------------------------------------------------------------------------

class AdasSignalWindow:
  """Judge ``target_adas_signals_present`` from observed CAN timing.

  Both 0x1C3 and 0x2B0 on bus 1 must be CONTINUING: each seen within
  ``max_gap_s`` of ``now`` AND with an established span of at least
  ``min_window_s`` between its first and most-recent sighting. This replaces the
  earlier design's plain boolean input (SILENCE_PROBE_IMPL_REPORT §3) with the
  time-window logic the plan called for (「対象2信号が事前から継続」).

  Thresholds are PLACEHOLDER values (see module constants); the lost source's
  exact numbers are unconfirmed and are recorded as such in the report.
  """

  def __init__(self, max_gap_s: float = ADAS_SIGNAL_MAX_GAP_S,
               min_window_s: float = ADAS_SIGNAL_MIN_WINDOW_S):
    self._max_gap_s = max_gap_s
    self._min_window_s = min_window_s
    self._first_seen: dict[int, float] = {}
    self._last_seen: dict[int, float] = {}

  def observe(self, address: int, bus: int, now_monotonic: float) -> None:
    """Record one observation of ``address`` on ``bus`` at ``now_monotonic``."""
    if bus != ADAS_SIGNAL_BUS or address not in ADAS_SIGNAL_IDS:
      return
    if address not in self._first_seen:
      self._first_seen[address] = now_monotonic
    self._last_seen[address] = now_monotonic

  def present(self, now_monotonic: float) -> bool:
    """True iff both target signals are currently continuing (fail-close)."""
    for address in ADAS_SIGNAL_IDS:
      first = self._first_seen.get(address)
      last = self._last_seen.get(address)
      if first is None or last is None:
        return False
      if now_monotonic - last > self._max_gap_s:
        return False
      if last - first < self._min_window_s:
        return False
    return True


# ----------------------------------------------------------------------------
# Reservation — one-time, boot-scoped, expiring.
# ----------------------------------------------------------------------------

@dataclass
class Reservation:
  boot_id: str
  created_monotonic: float
  expiry_s: float
  target_fingerprint: str
  recorded_fw_identity: str
  consumed: bool = False

  def is_firable(self, now_boot_id: str, now_monotonic: float) -> bool:
    if self.consumed:
      return False
    if self.boot_id != now_boot_id:
      # A reservation from a previous boot never fires (monotonic clock reset).
      return False
    age = now_monotonic - self.created_monotonic
    if age < 0:
      return False
    if age > self.expiry_s:
      return False
    return True


def read_boot_id() -> str:
  try:
    with open("/proc/sys/kernel/random/boot_id") as f:
      return f.read().strip()
  except OSError:
    return ""


class ReservationStore:
  """Abstract reservation storage. The real store is file-backed; tests use an
  in-memory subclass. ``consume`` must durably persist the consumed state."""

  def load(self) -> Reservation | None:
    raise NotImplementedError

  def save(self, res: Reservation) -> None:
    raise NotImplementedError

  def consume(self, res: Reservation) -> None:
    """Mark the reservation consumed and persist BEFORE any send happens."""
    res.consumed = True
    self.save(res)


class FileReservationStore(ReservationStore):
  def __init__(self, path: str = DEFAULT_RESERVATION_PATH):
    self.path = path

  def load(self) -> Reservation | None:
    try:
      with open(self.path) as f:
        data = json.load(f)
    except (OSError, ValueError):
      return None
    try:
      return Reservation(**data)
    except TypeError:
      return None

  def save(self, res: Reservation) -> None:
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    tmp = self.path + ".tmp"
    with open(tmp, "w") as f:
      json.dump(asdict(res), f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, self.path)


class InMemoryReservationStore(ReservationStore):
  def __init__(self, res: Reservation | None = None):
    self._res = res

  def load(self) -> Reservation | None:
    return self._res

  def save(self, res: Reservation) -> None:
    self._res = res


# ----------------------------------------------------------------------------
# Persistent inhibit — cross-restart record that recovery is unconfirmed.
# ----------------------------------------------------------------------------

@dataclass
class InhibitRecord:
  boot_id: str
  created_monotonic: float
  reason: str = "leaf-uds-programming-probe armed; on-car recovery unconfirmed"


class InhibitStore:
  """Abstract persistent-inhibit storage.

  ``arm`` writes a durable record; ``is_inhibited`` reports whether one exists.
  There is deliberately NO disarm method: once armed, only an operator removes
  the record by hand after confirming on-car recovery (leaf_session_probe_ready.md
  「復帰を再開する目的だけで抑止ファイルを削除しない」). The inhibit never grants
  control permission — see controls_start_permission — so it stays consistent
  with this branch's always-false engage rule while still surviving restarts.
  """

  def arm(self, record: InhibitRecord) -> None:
    raise NotImplementedError

  def load(self) -> InhibitRecord | None:
    raise NotImplementedError

  def is_inhibited(self) -> bool:
    return self.load() is not None


class FileInhibitStore(InhibitStore):
  def __init__(self, path: str = DEFAULT_INHIBIT_PATH):
    self.path = path

  def load(self) -> InhibitRecord | None:
    try:
      with open(self.path) as f:
        data = json.load(f)
    except (OSError, ValueError):
      return None
    try:
      return InhibitRecord(**data)
    except TypeError:
      return None

  def arm(self, record: InhibitRecord) -> None:
    # Do not overwrite an existing inhibit (keeps the earliest record).
    if self.is_inhibited():
      return
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    tmp = self.path + ".tmp"
    with open(tmp, "w") as f:
      json.dump(asdict(record), f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, self.path)


class InMemoryInhibitStore(InhibitStore):
  def __init__(self, record: InhibitRecord | None = None):
    self._record = record

  def load(self) -> InhibitRecord | None:
    return self._record

  def arm(self, record: InhibitRecord) -> None:
    if self._record is None:
      self._record = record


def make_reservation(store: ReservationStore, target_fingerprint: str,
                     now_boot_id: str | None = None,
                     now_monotonic: float | None = None,
                     expiry_s: float = DEFAULT_RESERVATION_EXPIRY_S,
                     recorded_fw_identity: str = TARGET_RECORDED_FW_IDENTITY,
                     inhibit_store: InhibitStore | None = None) -> Reservation:
  """Operator action: arm the one-time reservation.

  Called only after the operator has confirmed, in the car, P / parking brake /
  footbrake held / power state (SILENCE_TEST1 Phase 0 trigger). Default state is
  UNARMED (no reservation); this is the only way a reservation comes to exist.

  If an ``inhibit_store`` is given, the persistent inhibit is armed BEFORE the
  reservation is saved (leaf_session_probe_ready.md 「起動前に永続抑止ファイルを
  作り」), so a cross-restart record exists even if the probe never fires.
  """
  if now_boot_id is None:
    now_boot_id = read_boot_id()
  if now_monotonic is None:
    now_monotonic = time.monotonic()
  if inhibit_store is not None:
    inhibit_store.arm(InhibitRecord(boot_id=now_boot_id, created_monotonic=now_monotonic))
  res = Reservation(
    boot_id=now_boot_id,
    created_monotonic=now_monotonic,
    expiry_s=expiry_s,
    target_fingerprint=target_fingerprint,
    recorded_fw_identity=recorded_fw_identity,
    consumed=False,
  )
  store.save(res)
  return res


# ----------------------------------------------------------------------------
# Fire outcome + sender.
# ----------------------------------------------------------------------------

class FireOutcome(NamedTuple):
  fired: bool
  reason: str  # "fired", "already_fired", "unarmed", "reservation_invalid", "gate:<name>,..."


LogFn = Callable[[str, dict], None]


class ProbeSender:
  """Owns the single-shot fire logic. Sends ONLY via the injected ``can_send``.

  In the real integration the owner is card, in the boot diagnostic stage, and
  ``can_send`` is card's own sendcan (so the frame and its timestamp land in the
  normal rlog/sendcan recording — req. 5, auditable). No separate TX process is
  added (leaf_session_probe_implementation.md).
  """

  def __init__(self, can_send: Callable[[list[ProbeFrame]], None],
               store: ReservationStore,
               boot_id_fn: Callable[[], str] = read_boot_id,
               monotonic_fn: Callable[[], float] = time.monotonic,
               log_fn: LogFn | None = None):
    self._can_send = can_send
    self._store = store
    self._boot_id_fn = boot_id_fn
    self._monotonic_fn = monotonic_fn
    self._log_fn = log_fn
    self._lifetime_fired = False  # in-process single-shot latch

  @property
  def fired(self) -> bool:
    return self._lifetime_fired

  def _log(self, event: str, extra: dict) -> None:
    if self._log_fn is not None:
      self._log_fn(event, extra)

  def maybe_fire(self, snapshot: GateSnapshot) -> FireOutcome:
    """Fire the single frame iff armed, valid, in-window and all gates pass.

    Idempotent and single-shot: at most one send across all calls and processes.
    """
    # In-process latch: never fire twice even if called repeatedly.
    if self._lifetime_fired:
      return FireOutcome(False, "already_fired")

    res = self._store.load()
    if res is None:
      return FireOutcome(False, "unarmed")

    now_boot = self._boot_id_fn()
    now_mono = self._monotonic_fn()
    if not res.is_firable(now_boot, now_mono):
      return FireOutcome(False, "reservation_invalid")

    # Reservation also pins the recorded FW identity; mismatch never fires.
    if res.recorded_fw_identity != TARGET_RECORDED_FW_IDENTITY:
      return FireOutcome(False, "reservation_invalid")

    gates = evaluate_gates(snapshot)
    if not gates.passed:
      return FireOutcome(False, "gate:" + ",".join(gates.failures))

    # ----- Commit point. Consume BEFORE sending so a crash/retry cannot re-fire.
    self._lifetime_fired = True
    self._store.consume(res)

    frame = _build_probe_frame()
    # Defense-in-depth: refuse to emit anything that is not the frozen frame.
    assert frame.address == PROBE_REQUEST_ADDRESS
    assert frame.src == PROBE_TX_BUS
    assert frame.dat == PROBE_FRAME_DATA

    self._log("leaf_uds_programming_probe_fire", {
      "t_monotonic": now_mono,
      "boot_id": now_boot,
      "address": PROBE_REQUEST_ADDRESS,
      "bus": PROBE_TX_BUS,
      "data_hex": PROBE_FRAME_DATA.hex(),
      "expected_response_address": PROBE_RESPONSE_ADDRESS,
    })
    self._can_send([frame])
    return FireOutcome(True, "fired")
