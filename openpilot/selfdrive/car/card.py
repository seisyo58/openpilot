#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

# EXPERIMENT BUILD ONLY — Leaf UDS programming-session single-shot probe (10 85 → 0x75D).
# Fires at most once in the boot diagnostic window; normal control start is always inhibited.
from openpilot.selfdrive.car.experiments.leaf_uds_probe_wiring import ProbeWiring, safety_model_value

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    # EXPERIMENT BUILD ONLY — single-shot UDS programming-session probe. Sends ONLY
    # through card's own sendcan (self.can_callbacks[1]); no separate TX process.
    # Default is UNARMED (no reservation file) → it never sends unless an operator
    # has armed it. See selfdrive/car/experiments/leaf_uds_programming_probe.py.
    self.leaf_probe = ProbeWiring(self.can_callbacks[1], log_fn=self._leaf_probe_log)
    self.leaf_probe_outcome: str = "not_attempted"

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    # EXPERIMENT BUILD ONLY — read-only 0x75D identity read (22 F1 88) for the
    # probe's recorded_fw_identity gate. Runs here, AFTER get_car has fixed CP (car
    # recognition cannot depend on it) and BEFORE ControlsReady (pandad keeps the
    # panda in ELM327, relay closed, until ControlsReady). Issued at most once and
    # only when a firable reservation exists, the car is a target Leaf, ControlsReady
    # is false and all pandas report ELM327; bounded (~1 s pandaStates wait + ~1 s
    # query). Any failure leaves the identity "" (gate fails, no fire).
    if CI is None and not REPLAY:
      self.leaf_probe_identity_step()

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # EXPERIMENT BUILD ONLY — feed the probe's ADAS-signal continuity window.
    # Read-only: this only records timing of bus-1 0x1C3/0x2B0; it sends nothing.
    self.leaf_probe.observe_can(can_list)

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    CS_SP = convert_to_capnp(CS_SP)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # EXPERIMENT BUILD ONLY — normal control (engage) start is always inhibited
      # (controls_start_permission() is the single canonical source, always false,
      # and the persistent inhibit can only confirm that). So no control actuator
      # frame is ever emitted on this build: ACC/AEB/stock LKAS are unusable, as
      # documented in SILENCE_PROBE_IMPL_REPORT §5. The engage path thus follows
      # the canonical permission. (The probe's own 10 85 frame, when armed, goes
      # out via its injected sendcan in the boot diagnostic window, not here.)
      if self.leaf_probe.controls_start_permission():
        # send car controls over can
        now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
        self.last_actuators_output, can_sends = self.CI.apply(CC, CC_SP, now_nanos)
        self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def _leaf_probe_log(self, event: str, extra: dict) -> None:
    cloudlog.warning(f"{event}: {extra}")

  def _leaf_probe_read_panda_states(self, timeout_s: float = 1.0) -> tuple[list, list[bool]]:
    """EXPERIMENT BUILD ONLY — bounded read of one pandaStates message.

    Uses a throwaway SubMaster so card's own SubMaster state is untouched.
    Returns ([], []) if none arrives in time (fail-closed: not diagnostic).
    """
    sm = messaging.SubMaster(['pandaStates'])
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
      sm.update(100)
      if sm.updated['pandaStates']:
        panda_states = sm['pandaStates']
        return ([safety_model_value(ps.safetyModel) for ps in panda_states],
                [bool(ps.controlsAllowed) for ps in panda_states])
    return [], []

  def leaf_probe_identity_step(self) -> None:
    """EXPERIMENT BUILD ONLY — one bounded, read-only 0x75D 22 F1 88 identity read.

    All gating lives in ProbeWiring.maybe_query_identity; never raises.
    """
    try:
      self.leaf_probe.maybe_query_identity(
        can_send=self.can_callbacks[1],
        can_recv=self.can_callbacks[0],
        car_fingerprint=self.CP.carFingerprint,
        passive=self.CP.passive,
        controls_ready_fn=lambda: self.params.get_bool("ControlsReady"),
        panda_states_fn=self._leaf_probe_read_panda_states,
      )
    except Exception:
      cloudlog.exception("leaf_uds_fw_identity_query: unexpected error (identity left empty)")
    reason, identity = self.leaf_probe.identity_query_reason, self.leaf_probe.recorded_fw_identity
    cloudlog.warning(f"leaf_uds_fw_identity_query: reason={reason} identity={identity!r}")

  def leaf_probe_step(self, CS: car.CarState):
    """EXPERIMENT BUILD ONLY — try the single-shot probe in the boot diagnostic window.

    Called only while card is still in the boot diagnostic stage: before
    ControlsReady is set (``not self.initialized_prev`` — ControlsReady is set in
    controls_update on the first initialized step) and thus while the panda is
    still in ELM327 (relay closed). After ControlsReady this method is not called,
    and the probe's own ``controls_ready`` gate plus its lifetime latch make it
    structurally unreachable from the normal control flow regardless.

    Every gate input is taken ONLY from sources available in the diagnostic stage.
    ``recorded_fw_identity`` is the result of the one-shot 0x75D ``22 F1 88`` read
    done at the end of __init__ (leaf_probe_identity_step); it is "" unless that
    read succeeded (fail-close). See the wiring module.
    """
    if self.leaf_probe.fired or self.initialized_prev:
      return
    panda_states = self.sm['pandaStates']
    outcome = self.leaf_probe.maybe_fire(
      car_fingerprint=self.CP.carFingerprint,
      controls_ready=self.params.get_bool("ControlsReady"),
      # capnp enums are not int()-convertible; use .raw (unconvertible -> -1, fail-closed)
      safety_models=[safety_model_value(ps.safetyModel) for ps in panda_states],
      controls_allowed_flags=[bool(ps.controlsAllowed) for ps in panda_states],
      gear_in_park=CS.gearShifter == car.CarState.GearShifter.park,
      speed_mps=float(CS.vEgo),
      brake_held=bool(CS.brakePressed),
      accel_released=not bool(CS.gasPressed),
      acc_not_in_use=not bool(CS.cruiseState.enabled),
      inputs_fresh=bool(CS.canValid),
      recorded_fw_identity=self.leaf_probe.recorded_fw_identity,  # "" unless 0x75D read succeeded
    )
    self.leaf_probe_outcome = outcome.reason

  def step(self):
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    # EXPERIMENT BUILD ONLY — probe attempt, confined to the boot diagnostic window.
    if not self.CP.passive:
      self.leaf_probe_step(CS)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
