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
stage — before ``ControlsReady`` is set and before ``CI.init`` switches the
panda to the ``nissan`` safety mode. After ControlsReady the probe is
structurally dead (the in-process latch plus the ``controls_ready`` gate both
block it), so it is unreachable from the normal control flow.

Fail-close inputs
-----------------
The gate snapshot is built ONLY from sources that card actually has in the
diagnostic stage. Anything card cannot obtain there is NOT filled optimistically
— it is left at a value that FAILS the gate:

- ``recorded_fw_identity``: the standard Nissan FW query does NOT address 0x75D
  (SILENCE_DESK_REPORT A.3 — the FW table has only 0x707/0x740/0x742/0x743/0x7E0),
  so card has no 0x75D ``22 F1 88`` identity at normal startup. It is therefore
  passed as ``""`` → the ``recorded_fw_identity`` gate never passes with this
  wiring alone. Making it satisfiable would require adding a 0x75D identity read
  to startup (SILENCE_DESK_REPORT B.3); that is deliberately NOT added here
  (out of scope; would be speculative). Documented in SILENCE_PROBE_WIRING_REPORT.
"""
from __future__ import annotations

import time
from collections.abc import Callable, Iterable, Sequence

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
  controls_start_permission,
  read_boot_id,
)

# cereal SafetyModel.elm327 enum value (opendbc car.capnp). The boot diagnostic
# stage runs the panda in ELM327 (selfdrive/pandad/panda_safety.cc).
ELM327_SAFETY_MODEL = 3

# Target Leaf platforms (opendbc nissan values.py).
LEAF_TARGET_FINGERPRINTS = frozenset({"NISSAN_LEAF", "NISSAN_LEAF_IC"})


def panda_safety_is_diagnostic(safety_models: Iterable[int]) -> bool:
  """True iff at least one panda state is present and ALL are in ELM327.

  Fail-close: an empty set (no panda state yet) is NOT diagnostic.
  """
  models = list(safety_models)
  if not models:
    return False
  return all(int(m) == ELM327_SAFETY_MODEL for m in models)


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
    self._signal_window = AdasSignalWindow()
    self._sender = ProbeSender(can_send, self._reservation_store,
                               boot_id_fn=boot_id_fn, monotonic_fn=monotonic_fn,
                               log_fn=log_fn)

  @property
  def fired(self) -> bool:
    return self._sender.fired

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
                 safety_models: Iterable[int], controls_allowed_flags: Iterable[bool],
                 gear_in_park: bool, speed_mps: float, brake_held: bool,
                 accel_released: bool, acc_not_in_use: bool, inputs_fresh: bool,
                 recorded_fw_identity: str = "") -> FireOutcome:
    """Build the gate snapshot from diagnostic-stage sources and try to fire.

    ``recorded_fw_identity`` defaults to "" (fail-close): card does not read the
    0x75D identity at standard startup. ``target_adas_signals_present`` comes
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
