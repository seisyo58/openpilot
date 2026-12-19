#!/usr/bin/env python3
"""
EXPERIMENT BUILD ONLY — wiring of the single-shot Leaf UDS programming-session
probe into card's boot diagnostic window.

This module is the glue between card (which owns ``sendcan`` and the CAN feed)
and the frozen single-shot sender in ``leaf_uds_programming_probe``. It is kept
dependency-light (standard library + the sibling probe module only) so it is
unit-testable WITHOUT importing the heavy openpilot runtime.

Where it is called (see card.py)
--------------------------------
card calls :meth:`ProbeWiring.observe_can` every CAN cycle, and
:meth:`ProbeWiring.maybe_fire` ONLY while card is still in the boot diagnostic
stage — before ``ControlsReady`` is set (pandad only switches the panda from
ELM327 to the ``nissan`` safety mode after ControlsReady, panda_safety.cc). After ControlsReady the probe is
structurally dead (the in-process latch plus the ``controls_ready`` gate both
block it), so it is unreachable from the normal control flow.

Fail-close inputs
-----------------
The gate snapshot is built ONLY from sources that card actually has in the
diagnostic stage. Anything card cannot obtain there is NOT filled optimistically
— it is left at a value that FAILS the gate:

- ``recorded_fw_identity``: the standard Nissan FW query does NOT address 0x75D
  (SILENCE_DESK_REPORT A.3 — the FW table has only 0x707/0x740/0x742/0x743/0x7E0).
  The identity is instead read by a separate, probe-specific, read-only
  ``22 F1 88`` query to 0x75D (``leaf_uds_fw_identity``), run at most once by
  :meth:`ProbeWiring.maybe_query_identity` at the end of ``Car.__init__`` — i.e.
  after car recognition is complete and before ControlsReady (panda still ELM327,
  relay closed). It runs ONLY when a firable reservation exists, the car is a
  target Leaf, ControlsReady is false and every panda reports ELM327 with
  controlsAllowed false. Any failure leaves the identity at ``""`` (gate fails).
"""
from __future__ import annotations

import time
from collections.abc import Callable, Iterable, Sequence

from openpilot.selfdrive.car.experiments.leaf_uds_fw_identity import query_identity
from openpilot.selfdrive.car.experiments.leaf_uds_programming_probe import (
  ADAS_SIGNAL_BUS,
  ADAS_SIGNAL_IDS,
  AdasSignalWindow,
  FileInhibitStore,
  FileReservationStore,
  FireOutcome,
  GateSnapshot,
  InhibitStore,
  LogFn,
  ProbeFrame,
  ProbeSender,
  ReservationStore,
  TARGET_RECORDED_FW_IDENTITY,
  controls_start_permission,
  read_boot_id,
)

# cereal SafetyModel.elm327 enum value (opendbc car.capnp). The boot diagnostic
# stage runs the panda in ELM327 (selfdrive/pandad/panda_safety.cc).
ELM327_SAFETY_MODEL = 3

# Target Leaf platforms (opendbc nissan values.py).
LEAF_TARGET_FINGERPRINTS = frozenset({"NISSAN_LEAF", "NISSAN_LEAF_IC"})


def safety_model_value(model) -> int:
  """Numeric SafetyModel from an int or a pycapnp enum; -1 if not convertible.

  pycapnp ``_DynamicEnum`` does NOT support ``int()`` (TypeError) — its numeric
  value is ``.raw``. -1 never equals ELM327, so a conversion failure fails closed.
  """
  if isinstance(model, int):
    return model
  raw = getattr(model, "raw", None)
  if isinstance(raw, int):
    return raw
  return -1


def panda_safety_is_diagnostic(safety_models: Iterable) -> bool:
  """True iff at least one panda state is present and ALL are in ELM327.

  Fail-close: an empty set (no panda state yet) is NOT diagnostic.
  """
  models = list(safety_models)
  if not models:
    return False
  return all(safety_model_value(m) == ELM327_SAFETY_MODEL for m in models)


def panda_configured_ok(controls_allowed_flags: Iterable[bool]) -> bool:
  """True iff no panda reports controlsAllowed (consistent with the diag stage)."""
  return not any(bool(c) for c in controls_allowed_flags)


class ProbeWiring:
  """Owns the probe sender, the ADAS-signal window and the stores for card.

  card constructs ONE of these and drives it:
    - ``observe_can(can_list)`` every CAN cycle (feeds the ADAS signal window);
    - ``maybe_fire(...)`` while still in the diagnostic stage.

  The sender's own invariants (single-shot, reservation, gates, diagnostic
  window) are unchanged; this class only assembles the snapshot and forwards
  CAN timing.
  """

  def __init__(self, can_send: Callable[[list[ProbeFrame]], None], *,
               reservation_store: ReservationStore | None = None,
               inhibit_store: InhibitStore | None = None,
               boot_id_fn: Callable[[], str] = read_boot_id,
               monotonic_fn: Callable[[], float] = time.monotonic,
               log_fn: LogFn | None = None):
    self._reservation_store = reservation_store or FileReservationStore()
    self._inhibit_store = inhibit_store or FileInhibitStore()
    self._monotonic_fn = monotonic_fn
    self._boot_id_fn = boot_id_fn
    self._log_fn = log_fn
    self._signal_window = AdasSignalWindow()
    # 0x75D identity: "" until a successful query (fail-closed default).
    self._recorded_fw_identity = ""
    self._identity_query_done = False  # at most one query attempt per process
    self.identity_query_reason = "not_attempted"
    self._sender = ProbeSender(can_send, self._reservation_store,
                               boot_id_fn=boot_id_fn, monotonic_fn=monotonic_fn,
                               log_fn=log_fn)

  @property
  def fired(self) -> bool:
    return self._sender.fired

  @property
  def recorded_fw_identity(self) -> str:
    """0x75D identity read this boot, or "" (fail-closed) if not read / failed."""
    return self._recorded_fw_identity

  def reservation_firable_now(self) -> bool:
    """True iff a reservation exists that the sender could still honour now.

    Same checks the sender applies (unconsumed, this boot, unexpired, pinned to
    the target identity). Used only to decide whether the identity query is worth
    issuing; the sender re-checks everything at fire time.
    """
    try:
      res = self._reservation_store.load()
      if res is None:
        return False
      if res.recorded_fw_identity != TARGET_RECORDED_FW_IDENTITY:
        return False
      return res.is_firable(self._boot_id_fn(), self._monotonic_fn())
    except Exception:
      return False

  def maybe_query_identity(self, *, can_send: Callable, can_recv: Callable,
                           car_fingerprint: str, passive: bool,
                           controls_ready_fn: Callable[[], bool],
                           panda_states_fn: Callable[[], tuple[list, list[bool]]],
                           query_fn: Callable[..., bytes | None] | None = None) -> str:
    """Issue the read-only ``22 F1 88`` → 0x75D query once, in the diagnostic stage.

    Order: cheap checks first, then the (bounded) panda-state read, then the
    (bounded) query. The query is NOT issued unless ALL of these hold:
      - not already attempted in this process;
      - car is not passive and is a target Leaf;
      - a firable reservation exists (otherwise the identity could not matter —
        so an unarmed boot sends nothing new);
      - ControlsReady is false;
      - at least one panda state, ALL in ELM327 (relay closed), none with
        controlsAllowed.
    Returns the identity ("" on any skip/failure). Never raises.
    """
    if self._identity_query_done:
      return self._recorded_fw_identity
    self._identity_query_done = True

    reason = self._identity_query_skip_reason(car_fingerprint, passive, controls_ready_fn, panda_states_fn)
    if reason is not None:
      self.identity_query_reason = "skipped:" + reason
      return self._recorded_fw_identity

    result = query_identity(can_send, can_recv, query_fn=query_fn)
    self._recorded_fw_identity = result.identity
    self.identity_query_reason = result.reason
    self._log("leaf_uds_fw_identity_query", {
      "address": 0x75D, "bus": 0, "identity": result.identity, "reason": result.reason,
      "matches_target": result.identity == TARGET_RECORDED_FW_IDENTITY,
    })
    return self._recorded_fw_identity

  def _identity_query_skip_reason(self, car_fingerprint, passive, controls_ready_fn, panda_states_fn) -> str | None:
    try:
      if passive:
        return "passive"
      if car_fingerprint not in LEAF_TARGET_FINGERPRINTS:
        return "not_target_car"
      if not self.reservation_firable_now():
        return "unarmed"
      if controls_ready_fn():
        return "controls_ready"
      safety_models, controls_allowed_flags = panda_states_fn()
      if not panda_safety_is_diagnostic(safety_models):
        return "not_diagnostic_safety"
      if not panda_configured_ok(controls_allowed_flags):
        return "controls_allowed"
      # Re-check right before transmitting: ControlsReady must still be false.
      if controls_ready_fn():
        return "controls_ready"
    except Exception as e:
      return f"error:{type(e).__name__}"
    return None

  def _log(self, event: str, extra: dict) -> None:
    if self._log_fn is not None:
      try:
        self._log_fn(event, extra)
      except Exception:
        pass

  def controls_start_permission(self) -> bool:
    """Canonical engage permission for card, consulting the persistent inhibit.

    Always false on this experiment build (the inhibit can only confirm denial).
    """
    return controls_start_permission(self._inhibit_store)

  def observe_can(self, can_list: Iterable[tuple[int, Sequence]]) -> None:
    """Feed the ADAS-signal window from a card CAN batch.

    ``can_list`` matches ``can_capnp_to_list`` output exactly: an iterable of
    ``(nanos, [(address, dat, src), ...])``. Only bus-1 0x1C3/0x2B0 frames
    advance the window; everything else is ignored.
    """
    now = self._monotonic_fn()
    for _nanos, frames in can_list:
      for frame in frames:
        address, _dat, src = frame[0], frame[1], frame[2]
        if src == ADAS_SIGNAL_BUS and address in ADAS_SIGNAL_IDS:
          self._signal_window.observe(address, src, now)

  def maybe_fire(self, *, car_fingerprint: str, controls_ready: bool,
                 safety_models: Iterable, controls_allowed_flags: Iterable[bool],
                 gear_in_park: bool, speed_mps: float, brake_held: bool,
                 accel_released: bool, acc_not_in_use: bool, inputs_fresh: bool,
                 recorded_fw_identity: str = "") -> FireOutcome:
    """Build the gate snapshot from diagnostic-stage sources and try to fire.

    ``recorded_fw_identity`` defaults to "" (fail-close); card passes
    :attr:`recorded_fw_identity` (the result of :meth:`maybe_query_identity`,
    "" unless the 0x75D query succeeded). ``target_adas_signals_present`` comes
    from the time-window judge, not an external boolean.
    """
    snapshot = GateSnapshot(
      safety_mode_is_diagnostic=panda_safety_is_diagnostic(safety_models),
      controls_ready=controls_ready,
      panda_configured_ok=panda_configured_ok(controls_allowed_flags),
      car_fingerprint_is_target=car_fingerprint in LEAF_TARGET_FINGERPRINTS,
      recorded_fw_identity=recorded_fw_identity,
      gear_in_park=gear_in_park,
      speed_mps=speed_mps,
      brake_held=brake_held,
      accel_released=accel_released,
      acc_not_in_use=acc_not_in_use,
      inputs_fresh=inputs_fresh,
      target_adas_signals_present=self._signal_window.present(self._monotonic_fn()),
    )
    return self._sender.maybe_fire(snapshot)
