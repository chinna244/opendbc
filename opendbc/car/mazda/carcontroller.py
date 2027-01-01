from collections import deque
from types import SimpleNamespace

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, clip, interp, rate_limit, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import eps_model, mazdacan
from opendbc.car.mazda.angle import AngleSender
from opendbc.car.mazda.auto_hold import AutoHoldPress
from opendbc.car.mazda.turn_signal import LEFT, RIGHT
from opendbc.car.mazda.can_filter import CanFilterSession
from opendbc.car.mazda.longitudinal import AccelShaper, GasTapStop, LeadIcon, StandstillHold
from opendbc.car.mazda.filter_fallback import FilterFallback
from opendbc.car.mazda.radar_fallback import FallbackState, RadarFallback
from opendbc.car.mazda.radar_session import RadarSessionManager, RadarSessionState
from opendbc.car.mazda.values import CarControllerParams, Buttons, MazdaFlags, radar_race, radar_teardown

from opendbc.sunnypilot.car.mazda.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.mazda.mads import MadsCarController
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP
from opendbc.sunnypilot.car.stock_ecu import StockEcuState

VisualAlert = structs.CarControl.HUDControl.VisualAlert
ButtonType = structs.CarState.ButtonEvent.Type
# The alert frame's cadence.
HUD_ALERT_FRAMES = 50
# Radar teardown: the stand-in radar frames go to both consumers; panda does not forward locally generated frames.
LONG_BUSES = (0, 2)
CANCEL_SETTLE_FRAMES = int(CarControllerParams.CANCEL_SETTLE_T / DT_CTRL)
# The dash hands-on-wheel frame waits this long after lateral or cruise comes on: the driver is
# on the button, and the EPS-standby banner (1.8 s) can outlive the block that raised it.
DASH_STEER_WARNING_QUIET_FRAMES = int(2.0 / DT_CTRL)

# The driver asking for alpha long: until RES is pressed with the main switch on, before the car's
# own cruise has run since main came on, the stock radar, and its AEB, stays in its default
# session. SET+/SET- start the car's cruise; once it has run, RES is its resume (it remembers a speed).
ALPHA_LONG_REQUEST_BUTTONS = (ButtonType.resumeCruise,)
# The press may arm stock MRCC ~80 ms later: let that engagement show before the takeover gate opens.
CRUISE_REQUEST_SETTLE_FRAMES = int(1.0 / DT_CTRL)
# The main switch turned off after a takeover hands the radar, and its AEB, back. The takeover
# holds at least this long first, so a quick off/on never alternates radar sessions.
RADAR_HANDBACK_HOLD_FRAMES = int(5.0 / DT_CTRL)
# Back from a hand-back the radar withholds SET for ~12 s (route 0000012b, twice 11.9 s). Bounded,
# since the same bit also drops for other reasons (a cancel, the brake).
RADAR_WARMUP_MAX_FRAMES = int(20.0 / DT_CTRL)
# Back from a hand-back, the radar's cruise needs ~12 s (11.9 s twice, route 0000012b). Whether its
# AEB is back sooner is unknown, and no other module reports it (routes 0000012b/c: no bit outside
# the radar's own frames follows its mode), so AEB counts as off for that long. Off when it may be
# on is the safe error; the reverse is not.
RADAR_RESTART_FRAMES = int(12.0 / DT_CTRL)
# The first takeover runs moving. Once the radar refused one, a takeover starts only at a real stop:
# one shorter than this (creeping traffic) would be cut short by the next roll, turning AEB off and
# back on for nothing. Standing still since start counts.
TAKEOVER_STOP_FRAMES = int(2.0 / DT_CTRL)


def stock_ecu_driver_view(status: StockEcuState, session: RadarSessionState, *, stock_cruise_engaged: bool,
                          main_on: bool, radar_warming: bool, stock_radar_live: bool) -> StockEcuState:
  """What the driver is told about the radar, from the session manager's own status. First match wins:

    radar the car's, its own cruise engaged, and no
      hand-back standing (RESTORED is the lifecycle's
      answer; main is off for the driver's)          -> STOCK_CRUISE_ON  chimes on its edges, SET silent
    manager would say park-to-take-over, and
      main on, radar still refusing SET (warm-up)    -> RESTORING        "Wait ~12 s", refuse sound
      stock radar heard                              -> NOT_NEEDED       SET silent: it works on the car
    anything else                                    -> the manager's status unchanged
  """
  if session == RadarSessionState.STOCK and stock_cruise_engaged and status != StockEcuState.RESTORED:
    return StockEcuState.STOCK_CRUISE_ON
  if status == StockEcuState.PARK_TO_TAKE_OVER:
    if main_on and radar_warming:
      return StockEcuState.RESTORING
    if stock_radar_live:
      return StockEcuState.NOT_NEEDED
  return status


class DashSteerWarning:
  """When the steerRequired alert also reaches the car's own dash.

  The device alert is the primary channel and is never touched here. The dash frame (the
  hands-on-wheel code in CAM_LANEINFO, see mazdacan.create_alert_command) mirrors the alert
  only while openpilot is steering, which keeps it off the dash at a standstill and through an
  EPS block; never inside the quiet window after lateral or cruise comes on; and, once the
  driver cancels or touches the brake while the alert is up, not again until the alert clears.
  The cluster chimes on the frame, so each rule is one chime less at a moment the driver is
  already acting.
  """

  def __init__(self):
    self.lat_active_prev = False
    self.enabled_prev = False
    self.brake_prev = False
    self.quiet_until = 0
    self.held = False

  def update(self, frame: int, steer_required: bool, lat_active: bool, enabled: bool, brake_pressed: bool) -> bool:
    if (lat_active and not self.lat_active_prev) or (enabled and not self.enabled_prev):
      self.quiet_until = frame + DASH_STEER_WARNING_QUIET_FRAMES
    if steer_required and ((self.enabled_prev and not enabled) or brake_pressed != self.brake_prev):
      self.held = True
    if not steer_required:
      self.held = False
    self.lat_active_prev, self.enabled_prev, self.brake_prev = lat_active, enabled, brake_pressed
    return steer_required and lat_active and not self.held and frame >= self.quiet_until
LongCtrlState = structs.CarControl.Actuators.LongControlState


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface, MadsCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    MadsCarController.__init__(self)
    self.params = CarControllerParams(CP)
    # apply_driver_steer_torque_limits' view of the params, with this frame's request steps
    self.request_limits = SimpleNamespace(STEER_DELTA_UP=self.params.STEER_DELTA_UP, STEER_DELTA_DOWN=self.params.STEER_DELTA_DOWN,
                                          STEER_DRIVER_ALLOWANCE=self.params.STEER_DRIVER_ALLOWANCE,
                                          STEER_DRIVER_FACTOR=self.params.STEER_DRIVER_FACTOR,
                                          STEER_DRIVER_MULTIPLIER=self.params.STEER_DRIVER_MULTIPLIER)
    self.apply_torque_last = 0
    # the torque the last request commands, settled: the slew's reference. Faded only while the
    # request is making up the fade-in, so a block's fade-out never shrinks the command itself.
    self.command_last = 0.
    self.fade = eps_model.FadeEstimate(DT_CTRL)
    self.driver_torque_samples: deque[float] = deque(maxlen=self.params.STEER_DRIVER_SAMPLES)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.cancel_counter = 0
    self.long_counter = 0
    self.accel_shaper = AccelShaper(race=radar_race(CP))
    self.standstill_hold = StandstillHold(commit_stop=not radar_teardown(CP))
    self.gas_tap_stop = GasTapStop()
    self.accel_last = 0.
    self.dash_steer_warning = DashSteerWarning()
    # Radar teardown (MazdaFlags.RADAR_TEARDOWN): the radar's UDS session and the frames that stand in for it.
    self.radar_teardown = radar_teardown(CP)
    self.radar_race = radar_race(CP)
    self.race_white_requested = (False, False)  # the white wheel, lane keep on for the EPS
    # the race before the panda has measured the PCM's read: the driver's view of it, and the requests sent
    self.race_ecu_state = StockEcuState.NOT_NEEDED
    self.race_read_requests = 0
    self.quit_hold_orphan_frames = 0
    self.g46l = bool(CP.flags & MazdaFlags.G46L_RADAR)
    self.radar_counter = 0
    self.radar_session = RadarSessionManager()
    # fork: the Smart CAN Filter keeps the radar online in place of the UDS takeover (MazdaFlagsSP.CAN_FILTER)
    self.can_filter = CanFilterSession() if self.radar_teardown and CP_SP.flags & MazdaFlagsSP.CAN_FILTER else None
    # fork: the race handing over to the teardown on a radar fault (MazdaFlagsSP.RADAR_FALLBACK)
    self.radar_fallback = RadarFallback() if self.radar_race and CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK else None
    # fork: likewise the filter when its board drops out. can_filter is None while the teardown runs in its place, the board's
    # session itself stays here
    self.filter_board = self.can_filter
    if self.can_filter is not None and CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK:
      self.radar_fallback = FilterFallback()
    self.radar_cut_off_prev = False
    self.radar_only_cut_off = False  # radar_restart_frames runs for a radar that was cut off, not asked to go silent
    self.auto_hold = AutoHoldPress() if CP_SP.flags & MazdaFlagsSP.AUTO_HOLD else None
    self.cruise_requested = False  # latched for the drive on the first SET/RES press
    # nothing asked for yet: no "remain parked" banner before the first controls frame either
    self.radar_session.status = StockEcuState.PARK_TO_TAKE_OVER
    self.cruise_off_handback = False  # the driver's hand-back: main off after a takeover
    self.radar_silenced_frames = 0
    self.radar_session_prev = RadarSessionState.STOCK
    self.handback_by_driver = False  # the hand-back in flight is the driver's main-off one
    self.main_on = True  # until the first frame says otherwise
    self.main_seen_on = False  # main has been on this drive: only then can a request exist to withdraw
    self.car_cruise_used = False  # the car's own cruise has run since main came on: RES is its resume
    self.radar_off_prev = False  # the radar left its default session last frame (programming sent or held)
    self.radar_warmup_frames = 0  # the stock radar, back from a hand-back, does not allow SET yet
    self.stock_radar_live = True  # until the first frame says otherwise
    self.stock_cruise_engaged = False
    self.radar_restart_frames = 0  # back from a hand-back, its AEB not yet counted as on
    self.cruise_request_frames = 0
    self.standstill_frames = TAKEOVER_STOP_FRAMES  # standing still since start is a real stop
    self.lead_icon = LeadIcon()
    self.dash_warning_on_bus = False
    # The angle EPS (angle.py): 0x243 carries M1 angle frames only, never a torque request.
    self.angle_sender = AngleSender() if CP.flags & MazdaFlags.ANGLE_EPS else None

  def enter_radar_fallback(self) -> None:
    """fork: the radar was silenced from the race, or behind a lost filter board: the teardown's code from this frame."""
    self.can_filter = None
    self.radar_teardown, self.radar_race = True, False
    self.accel_shaper.set_race(False)
    self.standstill_hold.commit_stop = False
    self.gas_tap_stop = GasTapStop()
    self.radar_session.adopt_silenced()
    self.radar_session_prev = RadarSessionState.SILENCED
    self.radar_off_prev = True
    self.radar_silenced_frames = 0
    self.radar_restart_frames = self.radar_warmup_frames = 0
    self.cruise_requested = True
    self.cruise_request_frames = 0
    self.car_cruise_used = self.cruise_off_handback = self.handback_by_driver = self.main_seen_on = False

  def leave_radar_fallback(self) -> None:
    """fork: stock traffic is back after the driver's hand-back: the race again."""
    self.radar_teardown, self.radar_race = False, True
    self.accel_shaper.set_race(True)
    self.standstill_hold.commit_stop = True
    self.radar_session.adopt_stock()
    self.radar_fallback.radar_back()

  def leave_filter_fallback(self) -> None:
    """fork: the radar silenced behind a lost filter board is heard again (filter_fallback.py)."""
    self.can_filter = self.filter_board
    self.radar_session.adopt_stock()
    self.radar_session_prev = RadarSessionState.STOCK
    self.radar_off_prev = False
    self.radar_silenced_frames = self.radar_warmup_frames = 0
    self.radar_restart_frames = RADAR_RESTART_FRAMES
    self.radar_only_cut_off = False

  def update(self, CC, CC_SP, CS, now_nanos):
    CS.update_mads_feedback(CC, CC_SP)
    CS.steer_wanted = CC.latActive  # fork: carstate.update_steer_dropout
    can_sends = []

    apply_torque = 0

    self.driver_torque_samples.append(CS.out.steeringTorque)
    if CS.lkas_rejected:
      # The panda reports every 0x243 it refused back on the can stream (src 192). A rejection
      # zeroes its rate-limit reference, so a controller that keeps ramping is refused on every
      # later frame and the EPS loses its stream: LKAS_FAULT about 0.6 s in, the camera fault
      # 5.3 s after that, neither clearing before the next ignition cycle. Only a command
      # within one step of zero is accepted next, so the ramp restarts there. A nonzero stream
      # refused because the panda's lateral is not armed becomes a one-step sawtooth instead of
      # a blind ramp to the rail; the camera's own 0x243 is forwarded meanwhile. See
      # docs/zoompilot/mazda-lateral.md, "LKAS_FAULT".
      self.apply_torque_last = 0
      self.command_last = 0.

    speed_kph = CS.eps_speed * CV.MS_TO_KPH
    fade = self.fade.update(not CS.lkas_blocked)
    # Through the fade-in after each re-arm the EPS scales its output down; the request makes that
    # up. Not through the fade-out: that is the EPS letting go.
    boosting = CC.latActive and not CS.lkas_blocked and 0. < fade < 1.
    if CC.latActive:
      # The delivered torque wanted, inside the EPS's ceiling and at its slew, so the command
      # never asks for what the EPS will not apply or leads what it does. eps_model.py.
      ceiling = eps_model.ceiling(speed_kph)
      delivered = float(clip(CC.actuators.torque * self.params.STEER_MAX, -ceiling, ceiling))

      # Yield a share of the command to a driver pushing against it.
      driver_opposing = -np.sign(delivered) * CS.out.steeringTorque
      delivered *= float(interp(driver_opposing, self.params.STEER_OVERRIDE_BP, self.params.STEER_OVERRIDE_V))
      delivered = rate_limit(delivered, self.command_last, -self.params.EPS_SLEW, self.params.EPS_SLEW)

      # Never boosted past the map's knee: above it the request moves 3.6 counts per delivered
      # count and the panda's 10 a frame could not come back down as the fade rises, overshooting.
      if boosting:
        top = max(eps_model.linear_limit(speed_kph), abs(delivered))
        delivered = float(clip(delivered / fade, -top, top))
      new_torque = int(round(eps_model.request_for(delivered, speed_kph)))

      # Use the worst sample plus margin to stay inside panda's fresher driver-torque envelope.
      if new_torque >= 0:
        driver_torque = min(self.driver_torque_samples) - self.params.STEER_DRIVER_MARGIN
      else:
        driver_torque = max(self.driver_torque_samples) + self.params.STEER_DRIVER_MARGIN

      # the request's step: wider where it crosses the map's flat zone, as the panda allows
      self.request_limits.STEER_DELTA_UP, self.request_limits.STEER_DELTA_DOWN = self.params.request_deltas(self.apply_torque_last)
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, driver_torque,
                                                      self.request_limits, self.params.EPS_STEER_MAX)

    # Exactly zero until the EPS first applies torque: its start-up check faults on anything else.
    if CS.steer_startup_hold:
      apply_torque = 0
    # an angle EPS gets zero torque from this side, whatever the request above came to
    if self.angle_sender is not None:
      apply_torque = 0

    self.quit_hold_orphan_frames = self.quit_hold_orphan_frames + 1 if CS.quit_hold_orphan else 0
    # fork: a car left in its own cruise by a lost filter board is not openpilot's to see in cruiseState (filter_fallback.py)
    filter_cancel = self.radar_fallback is not None and self.radar_fallback.cancel_wanted
    fallback_presses = self.radar_fallback is not None and (self.radar_fallback.episode or self.radar_fallback.restoring_speed)

    # RES releases the standstill hold, which stock MRCC owns under stock longitudinal and the radar
    # race (there the panda keeps the radar's command while it holds). openpilot's own hold is released
    # in-protocol, and takes RES only to restart an i-stopped engine (StandstillHold).
    # fork: never while the driver's cancel, a radar fallback, a radar-quit hold's cancel or the MRCC cleanup has the buttons
    restarting_engine = self.standstill_hold.restarting_engine and not (CS.cancel_button == 1 or fallback_presses or filter_cancel or
                                                                       CS.quit_hold_orphan or self.mrcc_undo_pending)
    resume = (CC.cruiseControl.resume and not self.radar_teardown) or restarting_engine

    # Under the radar teardown, do not cancel a stock MRCC engagement while the stock radar still owns the bus.
    stock_mrcc_owns_cruise = self.radar_teardown and not CS.radar_was_silenced
    # Under the race a disengage of openpilot's own (a fault, a lockout) does not cancel while the cruise
    # brake is on: the radar takes the PCM back and finishes the stop, where a cancel left the car coasting.
    braking_through = (self.radar_race or filter_cancel) and CS.friction_braking
    if (CC.cruiseControl.cancel or filter_cancel) and not stock_mrcc_owns_cruise and not braking_through:
      # A CANCEL landing with cruise already off is the stock main-off. The car answers its own
      # cancels (brake, the wheel button) 60 to 90 ms after openpilot disengages on them, and the
      # request falls with cruise; upstream waited 70 ms for the brake only. Wait it out for all.
      self.cancel_counter = self.cancel_counter + 1
      if self.frame % 10 == 0 and self.cancel_counter >= CANCEL_SETTLE_FRAMES:
        # Cancel Stock ACC if it's enabled while OP is disengaged
        # Send at a rate of 10hz until we sync with stock ACC state
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    else:
      self.cancel_counter = 0
      if resume and self.frame % 5 == 0:
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))
      # The PCM still in cruise after a radar-quit hold, with no radar behind it: the panda's CRZ_ENDED did not take
      elif self.quit_hold_orphan_frames >= CANCEL_SETTLE_FRAMES and self.frame % 10 == 0:
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))

    can_sends.extend(self.update_mrcc_cleanup(CC, CC_SP, CS, self.handback_active))
    can_sends.extend(self.update_camera_tja(CC, CS))

    if self.auto_hold is not None:
      can_sends.extend(self.auto_hold.update(CS))

    if CS.turn_signal is not None:
      change_side = None
      if CC_SP.zoompilot.laneChanging and CC.leftBlinker != CC.rightBlinker:
        change_side = LEFT if CC.leftBlinker else RIGHT
      can_sends.extend(CS.turn_signal.update(CC.latActive, change_side))

    if self.radar_fallback is not None:
      can_sends.extend(self.radar_fallback.update(CC, CS, self.packer, self.CP, self.frame, self.accel_last, self.mrcc_undo_pending))

    self.apply_torque_last = apply_torque
    settled = eps_model.steady_delivered(apply_torque, speed_kph)
    self.command_last = settled * fade if boosting else settled

    if self.radar_teardown:
      can_sends.extend(self.update_teardown(CC, CC_SP, CS))
    elif self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.update_longitudinal(CC, CC_SP, CS))

    can_sends.extend(self.update_hud(CC, CC_SP, CS))

    # send steering command
    if self.angle_sender is None:
      can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                        self.frame, apply_torque, CS.cam_lkas))
    else:
      mode, angle_target = self.angle_sender.update(CC.latActive, CC.actuators.steeringAngleDeg, CS.sas_deg,
                                                    CS.eps_speed, CS.angle_fb, CS.angle_drive_rejected > 0)
      can_sends.append(mazdacan.create_angle_control(self.packer, self.frame, mode, angle_target))

    # Suppress ICBM while cancel/resume is active or the MRCC cleanup owns CRZ_BTNS:
    # the wheel's press pattern owns the counter stream until release. Under a radar-quit hold the car still steps its set
    # speed on a press (route 00000076 t+214 to t+230.6), so ICBM goes on.
    icbm_suppress = (CC.cruiseControl.cancel or filter_cancel or CC.cruiseControl.resume or restarting_engine or CS.cancel_button == 1 or
                     self.mrcc_undo_pending or CS.tja_button == 1 or CS.quit_hold_orphan or fallback_presses)
    if not icbm_suppress:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CC_SP, CS, self.packer, self.frame, self.last_button_frame))

    new_actuators = CC.actuators.as_builder()
    # what the EPS applies for this request, settled, with its fade
    new_actuators.torque = settled * fade / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.angle_sender is not None:
      # the angle EPS closes its own loop: what it delivers (0x241), on the same scale, while it steers, so the
      # torque bar's rail (EPS_CEILING_LOOKUP / STEER_MAX) shows the share of its ceiling in use
      new_actuators.torque = CS.lkas_effective / self.params.STEER_MAX if self.angle_sender.drive else 0.
      # the angle sent, in openpilot's frame (0x082's, the plan's): in DRIVE the target on the wire, in STANDBY the wheel
      new_actuators.steeringAngleDeg = self.angle_sender.output_deg
    # Report the command sent on the wire after clipping, holds, slew, and overrides.
    new_actuators.accel = self.accel_last

    self.frame += 1
    return new_actuators, can_sends

  def update_hud(self, CC, CC_SP, CS):
    """The alert frame at 2 Hz, mirroring the camera's own HUD state.

    The hands-on-wheel warning is the steerRequired alert above the LKAS speed floor on a car
    with the head-up display, as DashSteerWarning lets it through. The MADS white wheel rides
    the same frame.
    """
    visual_alert = CC.hudControl.visualAlert
    steer_required = visual_alert == VisualAlert.steerRequired
    # TODO: find a way to silence audible warnings so we can add more hud alerts
    steer_required = steer_required and CS.lkas_allowed_speed and CS.hud_fitted
    steer_required = self.dash_steer_warning.update(self.frame, steer_required, CC.latActive, CC.enabled,
                                                    CS.out.brakePressed)
    white = self.update_white_hud(CC, CC_SP, CS, self.handback_active)

    # Preserve the normal 2 Hz cadence; the exception is the immediate withdraw of anything
    # the last frame asserted.
    withdraw_now = (self.mads_white_hud_on_bus and not white) or (self.dash_warning_on_bus and not steer_required)
    if self.frame % HUD_ALERT_FRAMES == 0 or withdraw_now:
      alert = mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, visual_alert == VisualAlert.ldw, steer_required)
      self.dash_warning_on_bus = steer_required
      return [self.white_hud_frame(CS, alert, white)]
    return []

  @property
  def handback_active(self) -> bool:
    """The radar teardown's ordered hand-back is under way or done (MADS cleanup and the white wheel wait it out)."""
    return self.radar_teardown and self.radar_session.handback_active

  @property
  def stock_ecu_state(self):
    """The stock ECU transition contract (opendbc/sunnypilot/car/stock_ecu.py): card reads this one
    name and nothing brand-specific. NOT_NEEDED unless the radar teardown silences the radar, or the radar
    race still has the PCM's read to measure (update_longitudinal)."""
    if not self.radar_teardown:
      return self.race_ecu_state
    if self.can_filter is not None:
      # fork: the board's mode and its release, not the radar's session
      if self.filter_bridging:
        return StockEcuState.READY
      return self.can_filter.stock_ecu_state
    return stock_ecu_driver_view(self.radar_session.status, self.radar_session.state,
                                 stock_cruise_engaged=self.stock_cruise_engaged, main_on=self.main_on,
                                 radar_warming=self.radar_warmup_frames > 0, stock_radar_live=self.stock_radar_live)

  @property
  def filter_bridging(self) -> bool:
    """fork: openpilot goes on past a lost filter board (filter_fallback.py)."""
    return self.can_filter is not None and self.radar_fallback is not None and self.radar_fallback.bridging

  @property
  def alpha_long_requested(self) -> bool:
    """The driver asked for alpha long (RES), main is on, and the radar is not held yet, with the
    takeover waiting for a stop (the radar refused a moving one): card publishes it for the
    "alpha long at the next stop" line. It stays up through a takeover that a roll cuts short,
    so one request is announced once."""
    return self.radar_teardown and self.can_filter is None and self.cruise_requested and self.main_on and \
           not self.radar_session.moving_open and \
           self.radar_session.state != RadarSessionState.SILENCED and not self.radar_session.silencing_failed

  @property
  def stock_ecu_off(self) -> bool:
    """The radar's own functions, AEB with them, off or not yet counted as back: programming
    requested, silenced, mid hand-back, or within RADAR_RESTART_FRAMES of one. card publishes it
    for the UI's AEB-off marker and the "AEB on" line."""
    if self.can_filter is not None:
      return self.radar_restart_frames > 0 or (self.radar_fallback is not None and self.radar_fallback.cut_off)
    if not (self.radar_teardown or self.radar_fallback is not None):
      return False
    return self.radar_off_prev or self.radar_restart_frames > 0

  @property
  def radar_fallback_alert(self) -> str:
    """fork: what the race's fallback tells the driver; card publishes it."""
    return str(self.radar_fallback.alert) if self.radar_fallback is not None else "none"

  @property
  def stock_ecu_lost(self) -> bool:
    """fork: the Smart CAN Filter lost (or never confirmed) ownership for the drive. card publishes it for the loss
    alert: under the filter a loss is a quiet cruise drop, not a fault (carstate keeps MADS lateral)."""
    return self.can_filter is not None and self.can_filter.lost and (self.radar_fallback is None or self.radar_fallback.given_up)

  def _track_radar_session(self, session_state: RadarSessionState, CS, CC_SP) -> None:
    """Per-frame bookkeeping after the session manager ran: what carstate is told, and the timers
    that follow a hand-back (SET warm-up, AEB restart) and a takeover (the hand-back hold)."""
    entered_handback = session_state == RadarSessionState.HANDBACK and self.radar_session_prev != RadarSessionState.HANDBACK
    restored = self.radar_session_prev == RadarSessionState.HANDBACK and session_state == RadarSessionState.STOCK
    rs = self.radar_session
    radar_off = session_state in (RadarSessionState.SILENCED, RadarSessionState.HANDBACK) or \
                (session_state == RadarSessionState.SILENCING and rs.programming_sent)
    if entered_handback:
      self.handback_by_driver = self.cruise_off_handback and not CC_SP.stockEcuHandBack
    # A driver's hand-back the radar never answered is no cruise fault: main is off, engagement
    # stays blocked without the owned radar, and the fault would take MADS lateral with it.
    rs.handback_by_driver = self.handback_by_driver
    # A completed hand-back is still in force only for the lifecycle's standing request; the
    # driver's leaves a stock radar, and the main-off HUD, as on a car never taken over.
    rs.handback_active = session_state == RadarSessionState.HANDBACK or (rs.handback_completed and CC_SP.stockEcuHandBack)
    if restored:
      CS.radar_was_silenced = False  # stock traffic restored: the radar is the car's again
      self.radar_warmup_frames = RADAR_WARMUP_MAX_FRAMES
    else:
      if CS.stock_set_allowed or CC_SP.stockEcuHandBack or session_state != RadarSessionState.STOCK:
        self.radar_warmup_frames = 0
      else:
        self.radar_warmup_frames = max(self.radar_warmup_frames - 1, 0)
    # Any return to the default session restarts AEB: the driver's or lifecycle's hand-back, or the
    # radar's own recovery, even one re-taken on the same frame. Counted only in STOCK and held
    # otherwise, so a re-take not yet programmed leaves it as it was: no "AEB on" while restarting.
    if self.radar_off_prev and not radar_off:
      self.radar_restart_frames = RADAR_RESTART_FRAMES
    elif session_state == RadarSessionState.STOCK:
      self.radar_restart_frames = max(self.radar_restart_frames - 1, 0)
    self.radar_off_prev = radar_off
    self.radar_session_prev = session_state
    self.radar_silenced_frames = self.radar_silenced_frames + 1 if session_state == RadarSessionState.SILENCED else 0

  @property
  def stock_ecu_silenced(self) -> bool:
    """Whether that state is about a silenced ECU, which a hand-back has to bring back. The race silences nothing."""
    return self.radar_teardown

  def update_teardown(self, CC, CC_SP, CS):
    """Radar teardown: silence the radar over UDS (radar_session.py) and stand in for it on both sides
    of the harness: CRZ_INFO with openpilot's accel and the standstill bits, CRZ_CTRL with the
    engagement, gap and lead the dash shows, and the radar's static and empty track frames."""
    can_sends = []

    bus_healthy = CS.radar_bus_healthy
    if self.can_filter is not None:
      # fork: the radar stays online behind the Smart CAN Filter: no UDS takeover and no stand-in radar frames. Our
      # cruise frames run only while the board confirms its mode; the lifecycle's hand-back releases it.
      can_sends.extend(self.can_filter.update(CS.can_filter_age, CS.cruise_enabled, CC_SP.stockEcuHandBack))
      session_state = RadarSessionState.STOCK
      if self.filter_bridging and CC_SP.stockEcuHandBack:
        self.radar_fallback.give_up("hand-back")
      radar_master = self.can_filter.control_active or (self.filter_bridging and self.radar_fallback.standing_in)
      self.radar_restart_frames = max(self.radar_restart_frames - 1, 0)
      cut_off = self.radar_fallback is not None and self.radar_fallback.cut_off
      if self.radar_cut_off_prev and not cut_off:
        self.radar_only_cut_off = self.radar_restart_frames == 0
        self.radar_restart_frames = RADAR_RESTART_FRAMES
      # A radar that restarted withholds SET for that long: one that allows it in a frame of this read had stayed on.
      if self.radar_only_cut_off and CS.stock_radar_seen and CS.stock_radar_silent_frames == 0 and CS.stock_set_allowed:
        self.radar_restart_frames, self.radar_only_cut_off = 0, False
      self.radar_cut_off_prev = cut_off
    else:
      if self.filter_board is not None:
        can_sends.extend(self.filter_board.update(CS.can_filter_age, CS.cruise_enabled))  # its mode stays off
      # Start takeover only after the FSC boot check and any stock engagement have ended.
      stock_radar_alive = CS.stock_radar_alive
      stock_engaged = stock_radar_alive and CS.cruise_enabled
      # Main on withdraws the hand-back; the next takeover waits for a new SET/RES press and a stop.
      self.main_on = CS.cruise_available
      self.stock_radar_live = stock_radar_alive
      self.stock_cruise_engaged = stock_engaged
      # The car's own cruise running is the driver choosing it: a pending request goes, and until
      # main goes off RES belongs to it (the car remembers its speed), not to alpha long.
      self.car_cruise_used = CS.cruise_available and (self.car_cruise_used or stock_engaged)
      if (self.car_cruise_used or stock_engaged) and self.radar_session.state != RadarSessionState.SILENCED:
        self.cruise_requested = False  # also mid-takeover: the car's cruise at a stop aborts it
        self.cruise_request_frames = 0
      if CS.cruise_available:
        self.cruise_off_handback = False
        self.main_seen_on = True
      elif self.main_seen_on and self.radar_session.state != RadarSessionState.SILENCED:
        # main off with the radar not yet held: the request goes with it. A takeover in progress is
        # abandoned (the manager's own abort, a hand-back if programming was sent) and none follows
        # at the next stop. A held radar is the 5 s hold's, below.
        self.cruise_requested = False
        self.cruise_request_frames = 0
      elif self.radar_silenced_frames > RADAR_HANDBACK_HOLD_FRAMES and not self.cruise_off_handback and \
           not (self.radar_fallback is not None and self.radar_fallback.car_dropped_main):
        self.cruise_off_handback = True
        self.cruise_requested = False
        self.cruise_request_frames = 0
      # A press while the radar is being handed back or restarting is the driver reaching for stock
      # cruise (route 0000012c, three times), not a request for the radar again.
      radar_returning = self.radar_session.state == RadarSessionState.HANDBACK or \
                        (self.radar_warmup_frames > 0 and not CS.stock_set_allowed)
      self.cruise_requested |= CS.cruise_available and not radar_returning and not self.car_cruise_used and \
                               not self.radar_session.silencing_failed and \
                               any(be.pressed and be.type in ALPHA_LONG_REQUEST_BUTTONS for be in CS.out.buttonEvents)
      self.cruise_request_frames = self.cruise_request_frames + 1 if self.cruise_requested else 0
      gate_passed = CS.fsc_settled and self.cruise_request_frames > CRUISE_REQUEST_SETTLE_FRAMES
      self.standstill_frames = self.standstill_frames + 1 if CS.out.standstill else 0
      # carstate's guard from the previous frame is the ownership the engagement path sees
      session_state = self.radar_session.update(gate_passed, stock_radar_alive, CC_SP.stockEcuHandBack or self.cruise_off_handback,
                                                standstill=self.standstill_frames >= TAKEOVER_STOP_FRAMES,
                                                session_refused=CS.radar_session_refused,
                                                stock_radar_gone=CS.stock_radar_gone,
                                                bus_healthy=bus_healthy and CS.out.canValid,
                                                frame=self.frame,
                                                stock_engaged=stock_engaged, owned=CS.radar_owned,
                                                cruise_requested=self.cruise_requested)
      if self.radar_session.silencing_failed:
        # the radar refused or never answered: no takeover is retried this drive, so nothing pends
        self.cruise_requested = False
        self.cruise_request_frames = 0
      # Continue synthetic radar frames through hand-back to avoid a camera-visible gap.
      radar_master = self.radar_session.replacement_active
      self._track_radar_session(session_state, CS, CC_SP)
      if self.radar_fallback is not None and self.filter_board is None and session_state == RadarSessionState.STOCK and not CC_SP.stockEcuHandBack:
        CS.leave_radar_fallback()
        self.leave_radar_fallback()

      if self.radar_session.diagnostic_message is not None:
        can_sends.append(self.radar_session.diagnostic_message)

    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    # Engaged bits follow CC.enabled. Gas is an override, not a disengagement.
    owned = (self.can_filter.control_active or self.filter_bridging) if self.can_filter is not None else self.radar_session.control_active
    control_ready = owned and bus_healthy and CS.out.canValid
    long_engaged = CC.enabled and control_ready
    long_active = CC.longActive and control_ready
    sm = self.standstill_hold
    sm.update(long_engaged, stopping, CS.out.standstill, CC.actuators.accel, CS.body_hold,
              gas_pressed=CS.out.gasPressed, v_ego=CS.out.vEgo, i_stopped=CS.i_stopped)

    accel = self.accel_shaper.update(long_active, CC.actuators.accel, self.accel_last, sm, CS.out.standstill,
                                     CS.body_hold, CS.out.vEgoRaw, CS.gear_box, CS.out.aEgo,
                                     CC.hudControl.leadVisible, CS.out.gasPressed, long_engaged,
                                     CS.out.steeringAngleDeg, CC.hudControl.setSpeed, CS.friction_braking)
    self.accel_last = accel
    lead_shown = self.lead_icon.update(CC.hudControl.leadVisible)

    # fork: a radar cut off by a dead filter board sends the camera none of these either
    radar_frames = self.can_filter is None or (self.filter_bridging and self.radar_fallback.radar_absent)
    if radar_master and radar_frames and self.frame % CarControllerParams.RADAR_STEP == 0:
      for bus in LONG_BUSES:
        can_sends.extend(mazdacan.create_radar_frames(bus, self.radar_counter, g46l=self.g46l))
      self.radar_counter += 1

    if radar_master and self.frame % CarControllerParams.LONG_STEP == 0:
      # Preserve the driver's main-switch state through restoration without advertising
      # openpilot engagement. CarState's public availability is already revoked.
      acc_available = CS.cruise_available if session_state == RadarSessionState.HANDBACK and bus_healthy else \
                      CS.out.cruiseState.available and control_ready
      # Mirror the driver's distance setting on the dash; stock shows 2 bars by default.
      # leadDistanceBars counts up, 1 closest to 3 farthest, and DISTANCE_SETTING counts down
      # from 4 bars, so the cluster lights 5 - DISTANCE_SETTING bars.
      bars = int(CC.hudControl.leadDistanceBars) or 2
      gap = (5 - bars) if (long_engaged or acc_available) else 0
      acc_active_2 = sm.acc_active_2 if long_engaged else False
      # Show the vision lead on the dash with stock's distance bucket: 3 behind a stopped lead,
      # 2 while following. The tracks stay empty.
      lead_distance = (3 if CS.out.standstill else 2) if lead_shown else 0
      # The lane-line state the stock radar copies from 0x440 into CRZ_CTRL; our 0x440 carries the camera's.
      lane_info = None
      if CS.cam_laneinfo_live:
        visible, not_visible, lane_lines = (int(CS.cam_laneinfo[s]) for s in ("LINE_VISIBLE", "LINE_NOT_VISIBLE", "LANE_LINES"))
        lane_info = (visible, not_visible, lane_lines)
      # Both set is lane keep on with a camera that cannot see. The EPS leaves its lane-keep-off standby on "visible" or
      # "not visible" alone, never on both, so the car is told "not visible". Both clear (switched off) goes through.
      blind_on = lane_info is not None and visible and not_visible and not CS.out.invalidLkasSetting
      for bus in LONG_BUSES:
        can_sends.append(mazdacan.create_acc_command(self.packer, bus, self.long_counter, accel,
                                                     long_active=long_engaged, acc_available=acc_available,
                                                     brake_pressed=CS.out.brakePressed,
                                                     stopping=sm.stop_bits, resume_unlatching=sm.resume_unlatching))
        # The cruise frame is ours under alpha long, so it also carries the white wheel while openpilot steers
        # (MADS) with cruise on, engaged or not, when the camera frame's white state stays off (it fails closed on
        # any cruise). The camera frame itself is untouched, and the car's own cruise never sees this frame.
        cruise_on = long_engaged or CS.out.cruiseState.available
        lkas_white = bus == 0 and (self.mads_white_hud_on_bus or (cruise_on and CC_SP.mads.active))
        can_sends.append(mazdacan.create_crz_ctrl(self.packer, bus, long_engaged, acc_available, gap, acc_active_2,
                                                  lead_distance=lead_distance, hbc_request=CS.hbc_request,
                                                  hands_off=self.dash_warning_on_bus, lkas_white=lkas_white,
                                                  lane_info=(0, 1, lane_lines) if blind_on and bus == 0 else lane_info))
      self.long_counter += 1

    return can_sends

  def update_longitudinal(self, CC, CC_SP, CS):
    """openpilot's request for the panda's race slot (mazda_race.h, mazda_race_build).

    Sent only while the radar is controlling and openpilot longitudinal is active: otherwise the
    request ages out in the panda within three radar frames and the radar's own command goes
    through. The shaper starts each takeover from the radar's command. At a stop the request also
    carries the standstill bits (StandstillHold): the radar asks the body to hold only at a stop it
    planned itself, and it then owns the hold (CS.radar_hold). The radar's release pulse is not a
    hold. It answers our own release with one, and treating that as the radar taking the stop back
    restarted StandstillHold at a standstill, which held again and sent STOPPING into the launch
    (route f0ffadc70bb6477d/00000003 t+965 and t+1061).

    The driver's gas does not end it. Stock MRCC keeps sending its plan through a press and the PCM
    lets the pedal win: it drives the larger of the two demands and drops its brake request while
    the driver's is larger (PX2G FUN_092da3bc, FUN_092fdc34). Handing the PCM to the radar for the
    press instead swapped its command on every flicker of the pedal (route 7c735af5fce56485/00000260
    t+320.9). So through an override the request is the plan's, as the radar's is, but braking no
    harder than the radar's and not at all while it does not brake, as the panda enforces
    (mazda_race.h, mazda_race_build): stock's envelope on any PCM.

    The dash keeps the radar's own lead. openpilot's went out as a copy behind each radar CRZ_CTRL until
    2026-12-22 and blinked: the frame has no counter to race, and the cluster takes whichever came last.
    """
    # The panda times its bus hold to where this PCM reads the radar's frame, and measures that at the start of
    # every drive: stopped with the cruise off, a few seconds (card sets both flags off the panda's own report).
    # A car with no read from an earlier drive to race on meanwhile leaves longitudinal to the radar until then:
    # a race timed to the wrong read is lost, and a lost race is a cruise fault.
    # A car whose race failed its trial keeps the radar's cruise for the rest of the drive (CarControlSP.raceOff,
    # which card sets with the read requests cleared): to the driver and the UI, longitudinal handed back.
    read_needed = CC_SP.raceReadNeeded
    self.race_ecu_state = StockEcuState.HANDED_BACK if CC_SP.raceOff else \
                          StockEcuState.NOT_NEEDED if not read_needed else \
                          StockEcuState.STOCK_CRUISE_ON if CS.radar_acc_active else \
                          StockEcuState.STARTING if CS.out.standstill else StockEcuState.PARK_TO_TAKE_OVER
    long_active = CC.enabled and CS.radar_acc_active and not read_needed and not CC_SP.raceOff  # engaged, through a gas override too
    accel_req = CC.actuators.accel
    if CC.cruiseControl.override:
      accel_req = max(CC_SP.zoompilot.planAccel, min(CS.radar_accel, 0.))
    # A stop after a gas tap at a stop goes out at the stop command, through the radar's hold too (GasTapStop).
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    gas_tap_stop = self.gas_tap_stop.update(long_active, stopping, accel_req, CS.out.gasPressed, CS.out.vEgo,
                                            CS.out.standstill, CS.friction_braking, CC_SP.zoompilot.planSpeedAhead)
    if gas_tap_stop:
      accel_req = min(accel_req, self.CP.stopAccel)
    # Until the DSC brakes again the request carries no stop bits: under STOPPING it took 0.6 to 2.6 s to start
    # braking a car that was already rolling, and 0.35 s without (GAS_TAP_ARM_FRAMES). They go back in at
    # stock's speed for them, with the brake on.
    brake_first = self.gas_tap_stop.brake_first
    on_radar = not long_active or (CS.radar_hold and not gas_tap_stop)
    if on_radar:
      # The PCM is on the radar's command; ours picks up from it.
      self.accel_last = float(clip(CS.radar_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)) \
                        if CS.radar_acc_active else 0.
    sm = self.standstill_hold
    sm.update(long_active, stopping or gas_tap_stop, CS.out.standstill,
              accel_req, CS.body_hold, gas_pressed=CS.out.gasPressed, v_ego=CS.out.vEgo,
              radar_hold=CS.radar_hold, i_stopped=CS.i_stopped)
    accel = self.accel_shaper.update(long_active, accel_req, self.accel_last, sm, CS.out.standstill,
                                     CS.body_hold, CS.out.vEgoRaw, CS.gear_box, CS.out.aEgo,
                                     CC.hudControl.leadVisible, CS.out.gasPressed, long_active,
                                     CS.out.steeringAngleDeg, CC.hudControl.setSpeed, CS.friction_braking,
                                     override=bool(CC.cruiseControl.override))
    if not on_radar:
      self.accel_last = accel

    can_sends = []
    # fork: the white wheel. The live radar sets it in its own CRZ_CTRL from our TJA=2 frame (update_white_hud). The panda's
    # copy carries it only while that frame does, so the radar's frames and the copies agree and the dash does not
    # flicker (mazda_shadow_build ORs it in only while lateral is allowed). A change goes out at once.
    lkas_white = self.mads_white_hud_on_bus
    if self.radar_race:
      self.radar_restart_frames = max(self.radar_restart_frames - 1, 0)  # fork: back from the fallback, its AEB restarting
    # The radar repeats the camera's line bits to the EPS, which a camera that cannot see keeps in its lane-keep-off standby
    # (create_crz_ctrl's caller). The panda's copy says "not visible" instead, asked for only while the EPS is in a standby.
    lane_keep_on = bool(CS.cam_laneinfo_live and CS.lkas_blocked and not CS.out.invalidLkasSetting and
                        CS.cam_laneinfo["LINE_VISIBLE"] and CS.cam_laneinfo["LINE_NOT_VISIBLE"])
    request = (lkas_white, lane_keep_on)
    request_changed = request != self.race_white_requested
    # fork: not once the radar was asked to go silent: past its answer this frame would reach the car as sent, cruise bits clear
    asked = self.radar_fallback is not None and self.radar_fallback.state != FallbackState.IDLE
    if self.radar_race and not asked and ((any(request) and self.frame % CarControllerParams.WHITE_STEP == 0) or request_changed):
      can_sends.append(mazdacan.create_white_request(self.packer, lkas_white, lane_keep_on))
      self.race_white_requested = request
    if long_active and self.frame % CarControllerParams.LONG_STEP == 0:
      # Under the radar's hold the panda takes our accel only with our stop bits beside it (mazda_race_build).
      can_sends.append(mazdacan.create_accel_request(self.packer, self.long_counter, accel,
                                                     stopping=sm.stop_bits or (gas_tap_stop and CS.radar_hold),
                                                     resume_unlatching=sm.resume_unlatching and not brake_first,
                                                     brake_first=brake_first and not asked))
      self.long_counter += 1
    elif CC_SP.raceReadMeasure and not CS.radar_acc_active and CS.out.standstill and self.frame % CarControllerParams.LONG_STEP == 0:
      can_sends.append(mazdacan.create_read_request(self.packer, self.long_counter, mazdacan.race_read_wave(self.race_read_requests)))
      self.race_read_requests += 1
      self.long_counter += 1
    return can_sends
