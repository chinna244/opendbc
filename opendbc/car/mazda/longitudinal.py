"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.mazda.values import CarControllerParams

# Stock body-latched releases use a RESUME_UNLATCHING pulse of 9 wire frames, the latched-family mode.
RESUME_UNLATCH_LATCHED_FRAMES = int(0.18 / DT_CTRL)
# Retry one unanswered body-latched release after this, the body still holding, then return control to the plan.
RESUME_REPULSE_FRAMES = int(1.0 / DT_CTRL)
# Bring an i-stopped engine back for at most this long per release.
ENGINE_RESTART_FRAMES = int(2.0 / DT_CTRL)
# Debounce movement requests before releasing a standstill hold.
RELEASE_DEBOUNCE_FRAMES = int(0.2 / DT_CTRL)
# A plan above RELEASE_FIRM_ACCEL is a firm request to move and fills the debounce in
# RELEASE_FIRM_FRAMES instead. Of 26
# standstill blips across 683 alpha-long segments, all but one peaked at or under 0.25; that one
# (0.47) lasted 1.4 s and the debounce releases it anyway. Real launches ramp through 0.3 at a
# median 0.3 s, so this mainly speeds step requests.
RELEASE_FIRM_ACCEL = 0.3  # m/s^2
RELEASE_FIRM_FRAMES = int(0.05 / DT_CTRL)
# Arriving at a stop, the e2e plan drifts up to +0.11 for up to 0.4 s before its shouldStop lands,
# always starting within 0.2 s of standstill. For RELEASE_SETTLE_FRAMES of standstill a hold opens
# only above RELEASE_ACCEL; after that any sustained positive plan is a request to move, since a
# gentle drive-off behind a creeping lead can peak at +0.11 (routes 4a3fe2b0e8aec968/0000006e,
# 00000100 t+613). Keying this off longControlState instead releases on three arrival blips.
RELEASE_SETTLE_FRAMES = int(1.0 / DT_CTRL)
RELEASE_ACCEL = 0.25  # m/s^2
# Under this the stop is the body's to make, as stock MRCC makes it: its radar raises STOPPING at
# 0.49-0.55 m/s. openpilot's own stopping state starts at 0.3 m/s, and below about that the PCM
# cannot brake a crawl, so the car coasted at 0.3 m/s on -1.0 until the body took the hold
# (route 7c735af5fce56485/00000224 t+922). Under it a braking plan holds, and a hold already
# asserted stays until the plan or driver asks to move: openpilot leaving its stopping state
# while still rolling dropped STOPPING, the body let go (HOLD_STATE 5) and the car crept on
# (00000224 t+925.7, 0000025e t+1881.8).
STOP_SPEED = 0.5  # m/s
# A gas tap at a stop releases the brake, and the car creeps on idle torque until the DSC has it again. The DSC
# only takes a request under about -0.4 m/s2, 0.35 s after the PCM asks (535 brake requests, routes 185-207).
# openpilot's stopping ramp restarts from zero after the press, rolling past 0.3 m/s ends its stopping state, and
# the radar's own stop then starts over from -0.24: the brake came back 1.75 s after the release with the car at
# 0.9 m/s, 2 m closer to a stopped lead (route 00000207 t+276.6, 000001a8 t+138.5). So a stop asked for within
# GAS_TAP_ARM_FRAMES of a press at a stop is asked for at the stop command at once, until the brake holds the car.
# The size of the request is not what keeps the DSC waiting, though: at -1.0 with the stop bits it still took 2.0
# and 2.6 s (route 00000209 t+568, t+610). It is the stop bits. Of the brake requests made under 1.5 m/s with the
# brake off (routes 185 on), the DSC started in 0.33-0.39 s without them (19 of 19, down to -0.21, five after a
# gas tap) and in 0.64-2.62 s or not at all with them and the car rolling (8 of 8, two without any gas); stock
# MRCC splits the same way. The PCM keeps the engine off fuel cut until the DSC reports braking, so the car idles
# on meanwhile. The Mazda 6's ADVICS DSC has a separate stopping state for the cruise brake; the CX-5's is not
# read. So the stop bits stay out until the DSC brakes (carcontroller, mazdacan.create_accel_request).
GAS_TAP_ARM_FRAMES = int(0.3 / DT_CTRL)
# Idle creep tops out at 0.9 m/s. Faster than this the car was driven off, and the plan has it.
GAS_TAP_STOP_SPEED = 1.0  # m/s
# The stop bits stay out no longer than this: a DSC that has not started by then gets them as before.
BRAKE_FIRST_FRAMES = int(1.5 / DT_CTRL)
# The still-stopped breakaway ramp gives up after this.
BREAKAWAY_FRAMES = int(3.0 / DT_CTRL)
# Frames the brake release may hold the command above the plan.
BRAKE_RELEASE_FRAMES = int(CarControllerParams.ACCEL_BRAKE_RELEASE_T / DT_CTRL)
BRAKE_RELEASE_FRAMES_RACE = int(CarControllerParams.ACCEL_BRAKE_RELEASE_T_RACE / DT_CTRL)
# The dash lead icon: leadVisible toggles 2.3 times a minute while moving, half its runs
# under 0.6 s, mostly on a marginal lead past 100 m. Showing it after 0.5 s and dropping it after
# 1.0 s leaves under one change a minute (routes 25e-2c1, 4a3fe2b0e8aec968/0000006e).
LEAD_SHOW_FRAMES = int(0.5 / DT_CTRL)
LEAD_HIDE_FRAMES = int(1.0 / DT_CTRL)


class LeadIcon:
  """The dash lead icon: leadVisible once it has held long enough to stop it flickering."""

  def __init__(self):
    self.shown = False
    self.frames = 0

  def update(self, lead_visible: bool) -> bool:
    self.frames = self.frames + 1 if lead_visible != self.shown else 0
    if self.frames >= (LEAD_SHOW_FRAMES if lead_visible else LEAD_HIDE_FRAMES):
      self.shown = lead_visible
      self.frames = 0
    return self.shown


class GasTapStop:
  """The stop taken back after the driver taps the gas at a stop, at the stop command and not a ramp to it.

  Active from a stop the plan asks for just after a press at a stop until the brake holds the car
  again, the plan stops braking, the driver presses again, or the car is past idle creep. It brakes
  first: no stop bits until the DSC brakes and the car is under the stop speed, or BRAKE_FIRST_FRAMES.

  fork: only while the plan means to stay stopped, its speed ahead (CarControlZP.planSpeedAhead) under
  STOP_SPEED. A stop the plan asks for on its way to a launch stays the plan's: on our drives a tap then
  a brief ease to -0.3 before the plan's own launch would have been held at the stop command for 1.3 s
  (route 0000006a t=414.7, plan 2.6 m/s ahead), and four launches got a 20-50 ms stop blip (2.4-2.6 m/s
  ahead); the creep it is for planned 0.06 m/s ahead (route 00000184, lead 3.5 m).
  """

  def __init__(self):
    self.active = False
    self.brake_first = False
    self.frames_since_gas = GAS_TAP_ARM_FRAMES + 1
    self.brake_first_frames = 0

  def update(self, long_engaged: bool, stopping: bool, plan_accel: float, gas_pressed: bool, v_ego: float,
             standstill: bool, friction_braking: bool, plan_speed_ahead: float = 0.) -> bool:
    brake_holds = standstill and friction_braking
    stays_stopped = plan_speed_ahead < STOP_SPEED
    was_active = self.active
    self.active = False
    if not long_engaged:
      self.frames_since_gas = GAS_TAP_ARM_FRAMES + 1
    elif gas_pressed:
      # only a press that leaves the car at a stop
      self.frames_since_gas = 0 if v_ego < STOP_SPEED else GAS_TAP_ARM_FRAMES + 1
    elif was_active:
      self.active = (stopping or plan_accel < 0.) and v_ego < GAS_TAP_STOP_SPEED and not brake_holds and stays_stopped
    elif self.frames_since_gas <= GAS_TAP_ARM_FRAMES:
      self.frames_since_gas += 1
      self.active = stopping and v_ego < STOP_SPEED and not brake_holds and stays_stopped
    if was_active and not self.active:
      self.frames_since_gas = GAS_TAP_ARM_FRAMES + 1  # once per press
    self.brake_first_frames = self.brake_first_frames + 1 if self.active else 0
    self.brake_first = self.active and self.brake_first_frames <= BRAKE_FIRST_FRAMES and \
                       not (friction_braking and v_ego < STOP_SPEED)
    return self.active


class StandstillHold:
  """Hold the car until the plan or driver requests movement.

  The plan supplies the hold command. It relaxes when the body ECU takes brake ownership,
  matching the stock stop-and-go sequence. Under the radar race the live radar never asks for the
  hold at a stop it did not plan, and without STOPPING the body gives the stop up about 2.7 s in
  and the car drops out of cruise (route 98673c0899e64dff/00000189, 2026-12-09). So openpilot's
  request carries the stop bits and the panda puts them in the race frame (mazda_race_build).

  Below STOP_SPEED the stop is committed: a braking plan holds, and a hold already asserted stays
  through openpilot's state flapping until the plan or the driver asks to move.

  At a stop the radar did plan, its STOPPING owns the hold (radar_hold) and this one stands by:
  no bits, no pulse, only the plan's release debounce keeps running. The stop is then held or
  released on the frame the radar lets go, instead of being held again for a fresh debounce
  while the plan already asks to move.

  A latched release with the engine off (i-stop) also asks the controller for RES (restarting_engine)
  and holds the pulse until the engine runs, as stock does (docs/zoompilot/mazda-longitudinal.md, i-stop).
  """

  def __init__(self, commit_stop: bool = True):
    # Taking the stop itself from STOP_SPEED down is the race's; the radar teardown only keeps a hold it already has.
    self.commit_stop = commit_stop
    self._reset()

  def _reset(self):
    self.holding = False
    self.car_has_hold = False
    self.unlatch_frames = 0
    self.release_frames = 0
    self.latched_release = False
    self.just_released = False
    self.latched_frames = 0  # frames waiting for the body ECU to release its hold
    self.repulsed = False
    self.standstill_frames = 0
    self.restarting_engine = False
    self.restart_frames = 0

  def update(self, long_engaged: bool, stopping: bool, standstill: bool,
             plan_accel: float, body_hold: bool, gas_pressed: bool, v_ego: float, radar_hold: bool = False,
             i_stopped: bool = False) -> None:
    self.just_released = False
    if not long_engaged:
      self._reset()
      return

    was_holding = self.holding
    self.standstill_frames = self.standstill_frames + 1 if standstill else 0
    # Debounce plan movement requests: opening a hold just after arriving takes RELEASE_ACCEL,
    # otherwise any positive plan. A firm plan fills the debounce faster, except inside a running
    # pulse, where the full debounce outlasts the pulse so a second release cannot fire within it.
    # Driver throttle releases the hold immediately.
    settling = self.standstill_frames <= RELEASE_SETTLE_FRAMES
    # Arriving under the radar's hold settles like arriving under our own.
    release_accel = RELEASE_ACCEL if (was_holding or radar_hold) and settling else 0.
    firm = plan_accel > RELEASE_FIRM_ACCEL and self.unlatch_frames == 0
    step = RELEASE_DEBOUNCE_FRAMES // RELEASE_FIRM_FRAMES if firm else 1
    self.release_frames = self.release_frames + step if plan_accel > release_accel else 0
    plan_wants_go = self.release_frames >= RELEASE_DEBOUNCE_FRAMES
    if radar_hold:
      # The radar's hold: its bits and command are on the wire, and ending it is the radar's.
      standstill_frames, release_frames = self.standstill_frames, self.release_frames
      self._reset()
      self.standstill_frames, self.release_frames = standstill_frames, release_frames
      return
    # Keep STOPPING off once the plan or driver requests acceleration.
    release = gas_pressed or plan_wants_go
    # A hold already on outlasts openpilot's stopping state (it ends at 0.3 m/s) on every radar method while the plan still
    # brakes: a last slow roll read as standstill, then as 0.34 m/s, dropped the brake at a red light (route 00000074 t+628).
    committed = v_ego < STOP_SPEED and ((was_holding and plan_accel < 0.) or
                                        (self.commit_stop and (was_holding or plan_accel < 0.)))
    self.holding = not release and (stopping or standstill or committed)

    if self.unlatch_frames > 0:
      self.unlatch_frames -= 1
    # Send one unlatch pulse per plan-driven body-latched release. Throttle releases use none.
    if was_holding and not self.holding and standstill and not gas_pressed and self.unlatch_frames == 0:
      # The previous frame records whether the body owned a hold that must be unlatched.
      self.latched_release = self.car_has_hold
      if self.latched_release:
        self.unlatch_frames = RESUME_UNLATCH_LATCHED_FRAMES
      self.just_released = True
      self.latched_frames = 0
      self.repulsed = False
      self.restart_frames = 0

    releasing = self.latched_release and not self.holding and standstill and not gas_pressed
    # Not only while the body holds: a CX-9's lets go on the pulse before the engine is back.
    self.restarting_engine = releasing and i_stopped and self.restart_frames < ENGINE_RESTART_FRAMES
    if self.restarting_engine:
      self.restart_frames += 1
      self.unlatch_frames = RESUME_UNLATCH_LATCHED_FRAMES
    elif self.holding and i_stopped:
      # The plan stopped again before the engine was back: take the pulse down before the body answers it.
      self.unlatch_frames = 0

    # Retry one unanswered body-latched release so a positive plan cannot remain blocked. An engine that is
    # off is why the body does not answer, so the wait starts once it runs.
    if releasing and body_hold and not i_stopped:
      self.latched_frames += 1
      if self.latched_frames >= RESUME_REPULSE_FRAMES and not self.repulsed and self.unlatch_frames == 0:
        self.unlatch_frames = RESUME_UNLATCH_LATCHED_FRAMES
        self.repulsed = True
    else:
      self.latched_frames = 0

    # Body ownership is valid only while the controller still requests a hold.
    self.car_has_hold = self.holding and standstill and body_hold

  @property
  def acc_active_2(self) -> bool:
    # Radar teardown's CRZ_CTRL: stock clears ACC_ACTIVE_2 when the command relaxes.
    return not self.car_has_hold

  @property
  def stop_bits(self) -> bool:
    # Keep STOPPING and RESUME_UNLATCHING mutually exclusive, including during a re-hold.
    return self.holding and not self.car_has_hold and self.unlatch_frames == 0

  @property
  def resume_unlatching(self) -> bool:
    return self.unlatch_frames > 0


class AccelShaper:
  """openpilot's accel request between the plan and the panda's race slot, shaped like stock MRCC's.

  A hold's release ramps up from the relaxed command, with a bounded breakaway while the car is
  still stopped. Otherwise the plan is slew-limited, and positive commands are capped by a
  ceiling and build rate keyed on speed and lift at stock's rate. A plan that is done braking
  walks the command up until the DSC lets go, because until then the PCM keeps the engine at fuel
  cut and the car coasts whatever the command says. Under the race that walk stops at the DSC's
  release point for the speed, and the command drops back to the plan the frame the DSC lets go, since
  the PCM gives the engine its torque back at once. The standstill hold's own commands come last.
  accel_last is the command the PCM had the frame before: ours while racing, the radar's otherwise,
  so a takeover starts from where the radar left the car.
  """

  def __init__(self, race: bool = False):
    self.set_race(race)
    self.release_ramp: float | None = None
    self.breakaway_frames = 0
    self.gear = 0  # last forward gear seen
    self.upshift_hold_frames = 0
    self.kick_frames = 0  # frames this gear's cap has held back a catch-up ask
    self.kick_from = 0  # the gear whose cap is lifted for one deliberate downshift, 0 for none
    self.kick_cooldown = 0  # frames left after an upshift into 4th or above before any kick
    self.kick_dropped = False  # the current kick has dropped a gear
    self.kick_cooldown_firm = False  # the cooldown began at the upshift ending a kick that dropped a gear: no bypass
    self.shifting = False  # mid-shift: the gear read is the one it is leaving
    self.long_active_last = False
    self.handover_frames = 0  # frames left of a rolling return from a gas override
    self.baseline = 0.  # the command the shaper would have sent without the handover climb
    self.handover_climb = False  # still climbing to the pull of that return
    self.handover_pull = 0.  # m/s2 the car was pulling at that return
    self.liftoff_frames = 0  # frames left of a rolling return from a gas override with the brake built gently
    self.gas_off_frames = 0  # frames since the gas was last pressed
    self.gas_override = False  # engaged, with the gas holding control off since it was last active
    self.launch = False  # op pulling away from a stop or a straight crawl, not yet at LAUNCH_SPEED, no brake request since
    self.straight = True  # the wheel within LAUNCH_STEER_MAX
    self.kick_lead = True  # a lead shown at the last kick update
    self.kick_light = False  # the current kick started only under the no-lead rules
    self.kick_frames_full = 0  # frames the kick conditions held under the rules a lead shown keeps
    self.sixth_lead_frames = 0  # frames 6th's cap has held back the no-lead ask with a lead shown
    self.brake_release_frames = 0  # frames of the current brake release attempt
    # Race: the command the brake release lifted last frame, which the plan's own shaping continues from.
    self.brake_release_base: float | None = None

  def set_race(self, race: bool) -> None:
    """fork: also mid-drive, when the race hands over to the teardown (radar_fallback.py). The command's history stays."""
    self.race = race
    # The brake release's ceiling: by speed under the race, the teardown's fixed one at any speed.
    self.brake_release_top = (CarControllerParams.ACCEL_BRAKE_RELEASE_BP, CarControllerParams.ACCEL_BRAKE_RELEASE_V) if race else \
                             ([0.], [CarControllerParams.ACCEL_BRAKE_RELEASE_MAX])
    self.brake_release_bound = BRAKE_RELEASE_FRAMES_RACE if race else BRAKE_RELEASE_FRAMES

  def _update_gear(self, gear_box: int, v_ego: float) -> None:
    if self.upshift_hold_frames > 0:
      self.upshift_hold_frames -= 1
    if self.kick_cooldown > 0:
      self.kick_cooldown -= 1
    self.shifting = gear_box == 15
    if not 1 <= gear_box <= 6:
      if gear_box != 15:  # mid-shift keeps the gear it left
        self.gear, self.kick_from = 0, 0
      return
    if gear_box != self.gear:
      self.kick_frames = 0
      if self.gear and gear_box > self.gear:
        ends_a_dropped_kick = bool(self.kick_from) and self.kick_dropped and gear_box >= self.kick_from
        if gear_box >= self.kick_from:
          self.kick_from = 0  # back up in the gear it kicked from
        if gear_box >= 4:
          self.kick_cooldown = CarControllerParams.KICK_COOLDOWN_FRAMES
          self.kick_cooldown_firm = ends_a_dropped_kick
      elif self.kick_from and gear_box < self.gear:
        self.kick_dropped = True
    if self.gear and gear_box > self.gear and gear_box >= CarControllerParams.UPSHIFT_HOLD_MIN_GEAR and \
       v_ego < CarControllerParams.UPSHIFT_HOLD_SPEED:
      self.upshift_hold_frames = CarControllerParams.UPSHIFT_HOLD_FRAMES
    elif gear_box < self.gear:
      self.upshift_hold_frames = 0
    self.gear = gear_box

  def _gear_cap(self, gear: int, v_ego: float) -> float | None:
    """The push this gear takes without kicking down, None where stock's ceiling is the only limit."""
    P = CarControllerParams
    if gear == 4:
      # In 4th: stay under the push that kicks it down to 3rd, a lighter one over city speed.
      return P.FOURTH_GEAR_ACCEL if v_ego < P.FOURTH_GEAR_SPEED else P.FOURTH_GEAR_HIGH_ACCEL
    if gear == 5:
      # In 5th: stay under the push that drops it to 4th and back, a lighter one at low rpm.
      return P.FIFTH_GEAR_LOW_ACCEL if v_ego < P.FIFTH_GEAR_LOW_SPEED else P.FIFTH_GEAR_ACCEL
    if gear == 6:
      # Settled in 6th: stay under the push that drops it to 5th.
      return P.SIXTH_GEAR_ACCEL
    if gear == 0 and v_ego >= P.FOURTH_GEAR_SPEED:
      # Gear unknown at speed: the push no gear here kicks down at.
      return P.FIFTH_GEAR_ACCEL
    return None

  @staticmethod
  def _kick_push(gear: int, v_ego: float) -> float:
    """The push while kicked from this gear: stock's ceiling, under the kick's own limit."""
    P = CarControllerParams
    return min(float(np.interp(v_ego, P.ACCEL_CEILING_BP, P.ACCEL_CEILING_V)), P.KICK_ACCEL.get(gear, P.ACCEL_MAX))

  def _update_kick(self, long_active: bool, plan_accel: float, v_ego: float, v_set: float,
                   lead_visible: bool = True) -> None:
    P = CarControllerParams
    self.kick_lead = lead_visible
    cap = self._gear_cap(self.gear, v_ego)
    # only where dropping a gear gives a real push over this gear's cap
    holding = cap is not None and self.gear >= 4 and self._kick_push(self.gear, v_ego) >= cap + P.KICK_MARGIN
    catching_up = 0. < v_set < P.KICK_SET_SPEED_MAX and v_set - v_ego >= P.KICK_DEFICIT
    # after an upshift only an ask far over the cap kicks: an on-ramp, not a hunt; never right after a kick's own
    # drop and return, which would loop it
    cooling = self.kick_cooldown > 0 and (self.kick_cooldown_firm or cap is None or plan_accel < cap + P.KICK_COOLDOWN_BYPASS)
    # behind a lead, 6th takes the no-lead ask once it has held that long without a break (a lead pulling away)
    sustained = long_active and lead_visible and self.gear == 6 and holding and catching_up and not cooling and \
                not self.kick_from and plan_accel >= P.KICK_SIXTH_ASK_NO_LEAD
    self.sixth_lead_frames = self.sixth_lead_frames + 1 if sustained else 0
    lead_sustained = P.KICK_SIXTH_LEAD_FRAMES > 0 and self.sixth_lead_frames >= P.KICK_SIXTH_LEAD_FRAMES
    sixth_ask = P.KICK_SIXTH_ASK_NO_LEAD if not lead_visible or lead_sustained else P.KICK_SIXTH_ASK
    # the count under the rules a lead shown keeps: the full 6th ask and the full cooldown
    full_rules = long_active and holding and not cooling and catching_up and plan_accel >= cap + P.KICK_MARGIN and \
                 not (self.gear == 6 and plan_accel < P.KICK_SIXTH_ASK)
    self.kick_frames_full = self.kick_frames_full + 1 if full_rules else 0
    if self.kick_from and self.kick_frames_full >= P.KICK_FRAMES:
      self.kick_light = False  # the full rules would have kicked by now
    if cooling and self.gear == 6 and not lead_visible and \
       P.KICK_COOLDOWN_FRAMES - self.kick_cooldown >= P.KICK_SIXTH_COOLDOWN_NO_LEAD_FRAMES:
      # settled in 6th on an open road still well under the set speed: a short cooldown is enough
      cooling = False
    before_the_shift = self.gear == self.kick_from and not self.shifting
    easing_before_the_shift = before_the_shift and plan_accel < P.KICK_RELEASE
    # a lead shown before the downshift starts ends a kick only the no-lead rules started (the lighter ask or the
    # shorter cooldown) until the full rules would have kicked too
    lead_before_the_shift = before_the_shift and self.kick_light and lead_visible
    if not long_active or plan_accel < 0. or easing_before_the_shift or lead_before_the_shift:
      # a brake request or losing control ends a kick, and an ask that eases before the downshift starts does
      self.kick_from = 0
    if self.kick_from or not long_active or not holding or cooling or not catching_up or \
       plan_accel < cap + P.KICK_MARGIN or (self.gear == 6 and plan_accel < sixth_ask):
      # a partial count does not wait out a softer stretch
      self.kick_frames = 0
    else:
      self.kick_frames += 1
      if self.kick_frames >= P.KICK_FRAMES:
        self.kick_from, self.kick_frames, self.kick_dropped = self.gear, 0, False
        # a kick the sustained lead ask started was made with the lead shown: it is not a no-lead (light) kick
        self.kick_light = self.kick_frames_full < P.KICK_FRAMES and not lead_sustained

  def _update_handover(self, long_engaged: bool, long_active: bool, standstill: bool, v_ego: float, a_ego: float,
                       lead_visible: bool, gas_pressed: bool, plan_accel: float) -> bool:
    """Whether to climb for a rolling return from an engaged gas override. A lead, a brake request, standstill,
    losing control or the window running out ends it."""
    P = CarControllerParams
    returning = long_active and not self.long_active_last
    self.long_active_last = long_active
    from_gas = self.gas_override
    # Only an override while engaged counts, and disengaging forgets it.
    self.gas_override = long_engaged and not long_active and (self.gas_override or gas_pressed)
    self.gas_off_frames = 0 if gas_pressed else min(self.gas_off_frames + 1, P.LIFTOFF_GAS_FRAMES + 1)
    # Only a return straight off the gas is a lift-off, not one after a later control dropout.
    if returning and from_gas and self.gas_off_frames <= P.LIFTOFF_GAS_FRAMES and not standstill and \
       v_ego >= P.LIFTOFF_MIN_SPEED:
      self.liftoff_frames = P.LIFTOFF_FRAMES
    elif self.liftoff_frames > 0:
      self.liftoff_frames = self.liftoff_frames - 1 if long_active and not standstill else 0
    if returning and from_gas and not standstill and not lead_visible and v_ego >= P.HANDOVER_MIN_SPEED and a_ego > 0.:
      self.handover_frames, self.handover_climb = P.HANDOVER_FRAMES, True
      self.handover_pull = min(a_ego, P.HANDOVER_MAX)
    elif self.handover_frames > 0:
      self.handover_frames = self.handover_frames - 1 if long_active and not standstill else 0
    if self.handover_frames == 0 or lead_visible or plan_accel <= P.HANDOVER_BRAKE:
      self.handover_climb = False
    return self.handover_climb

  def _shape(self, accel: float, last: float, plan_accel: float, v_ego: float, climb: bool) -> float:
    """The plan slew-limited from last, its positive part under stock's ceiling and build rate (and a handover's
    climb), lifting at stock's rate, and just back from the gas, a mild brake built gently."""
    P = CarControllerParams
    accel = rate_limit(accel, last, P.ACCEL_WINDDOWN_LIMIT, P.ACCEL_WINDUP_LIMIT)
    if self.liftoff_frames > 0 and plan_accel > P.LIFTOFF_FAST_BRAKE:
      # Just back from the gas: the brake deepens gently; a firm brake request bypasses this.
      accel = max(accel, min(last, 0.) + P.LIFTOFF_BRAKE_RATE * DT_CTRL)
    if accel > 0.:
      # Shape positive commands to stock MRCC's ceiling and build rate at this speed.
      ceiling_v = P.LAUNCH_CEILING_V if self.launch and self.straight else P.ACCEL_CEILING_V
      ceiling = float(np.interp(v_ego, P.ACCEL_CEILING_BP, ceiling_v))
      if 1 <= self.gear <= P.LOW_GEAR_MAX and not self.shifting:
        # 1st and 2nd take a firmer rolling pull-away: no push there dropped a gear (none while the shift out runs)
        ceiling = max(ceiling, float(np.interp(v_ego, P.LOW_GEAR_CEILING_BP, P.LOW_GEAR_CEILING_V)))
      if self.upshift_hold_frames > 0:
        # Just upshifted at low speed: ask for what the new gear can give without kicking back down.
        ceiling = min(ceiling, P.UPSHIFT_HOLD_ACCEL)
      # The gear's own cap applies with or without the hold: the lower one wins. A kick lifts the cap of the gear it
      # kicked from to a push the gear below holds; the lower gears keep their own caps.
      cap = None if self.kick_from and self.gear == self.kick_from else self._gear_cap(self.gear, v_ego)
      if cap is not None:
        ceiling = min(ceiling, cap)
      if self.kick_from == 6 and not self.kick_lead:
        ceiling = min(ceiling, P.KICK_SIXTH_ACCEL_NO_LEAD)  # an open road: the pull the gear below holds
      elif self.kick_from in P.KICK_ACCEL:
        ceiling = min(ceiling, P.KICK_ACCEL[self.kick_from])
      build = float(np.interp(v_ego, P.ACCEL_BUILD_BP, P.ACCEL_BUILD_V)) * DT_CTRL
      step_cap = max(last, 0.) + build
      if climb:
        # Back from a rolling gas override: climb quickly to the pull the car already had, no further.
        step_cap = max(step_cap, min(max(last, 0.) + P.HANDOVER_BUILD * DT_CTRL, self.handover_pull))
      accel = min(accel, ceiling, step_cap)
    if last > 0. and plan_accel >= 0.:
      # Lift the throttle at stock's rate; a brake request bypasses this above.
      accel = max(accel, last + P.ACCEL_LIFT_LIMIT * DT_CTRL)
    return accel

  def _brake_release(self, accel: float, last: float, v_ego: float) -> float:
    """Walk the command up from last toward ACCEL_BRAKE_RELEASE_MAX, never past this gear's cap (the push that
    drops it a gear); never lowers accel."""
    P = CarControllerParams
    top = float(np.interp(v_ego, *self.brake_release_top))  # by speed under the race, the fixed one otherwise
    cap = self._gear_cap(self.gear, v_ego)  # a kick never runs here: any brake request ends one
    if cap is not None:
      top = min(top, cap)
    return max(accel, min(last + P.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL, top))

  @staticmethod
  def _hold(accel: float, last: float, plan_accel: float, sm: StandstillHold) -> float:
    """The standstill hold's own commands, last of all. last is the command sent the frame before."""
    if sm.car_has_hold:
      # Stop requesting brake hold after the body ECU takes ownership.
      accel = CarControllerParams.ACCEL_HOLD_LATCHED
    elif sm.holding:
      # Freeze the braking command while STOPPING is asserted: a braking plan may ease it to the stock standstill command,
      # not under it.
      accel = min(accel, max(last, CarControllerParams.ACCEL_HOLD), 0.) if plan_accel <= 0. else min(last, 0.)
    if sm.resume_unlatching:
      # Bound the latched release pulse to stock's command range.
      accel = min(max(accel, CarControllerParams.ACCEL_HOLD_LATCHED), CarControllerParams.ACCEL_RESUME_PULSE_MAX)
    return accel

  def update(self, long_active: bool, plan_accel: float, accel_last: float, sm: StandstillHold,
             standstill: bool, body_hold: bool, v_ego: float, gear_box: int = 0, a_ego: float = 0.,
             lead_visible: bool = True, gas_pressed: bool = False, long_engaged: bool = False,
             steer_angle: float = 0., v_set: float = 0., friction_braking: bool = False, override: bool = False) -> float:
    """override: the race only (the teardown leaves long_active low through a press): the driver's gas holds control
    while our request still races (upstream's design), so the handover and lift-off see it as the teardown would."""
    # Each release is one bounded attempt, so a DSC that keeps braking is not leaned on.
    if not (friction_braking and long_active) or plan_accel < 0.:
      self.brake_release_frames = 0
    self._update_gear(gear_box, v_ego)
    if not long_active:
      self.launch = False  # the driver's own pull-away, or one they took over
    elif standstill or (v_ego < CarControllerParams.LAUNCH_ROLL_SPEED and plan_accel >= 0. and
                        abs(steer_angle) <= CarControllerParams.LAUNCH_STEER_MAX):
      self.launch = True
    elif v_ego >= CarControllerParams.LAUNCH_SPEED or plan_accel < 0. or abs(steer_angle) > CarControllerParams.LAUNCH_STEER_MAX:
      self.launch = False  # a turn ends it: straightening out past LAUNCH_ROLL_SPEED is no pull-away
    self.straight = abs(steer_angle) <= CarControllerParams.LAUNCH_STEER_MAX
    self._update_kick(long_active, plan_accel, v_ego, v_set, lead_visible)
    climb = self._update_handover(long_engaged, long_active and not override, standstill, v_ego, a_ego, lead_visible, gas_pressed,
                                  plan_accel)
    if sm.just_released:
      # Never-latched stops relax in one frame; latched holds ramp from the relaxed command.
      self.release_ramp = CarControllerParams.ACCEL_HOLD_LATCHED if sm.latched_release else \
                          CarControllerParams.ACCEL_RELEASE_BAND
    elif sm.holding or not long_active:
      # Re-holds and driver overrides terminate the release ramp.
      self.release_ramp = None

    # Race: shape the plan as if the brake release had never lifted the command, so it ends in one frame.
    base_last = accel_last if self.brake_release_base is None else min(accel_last, self.brake_release_base)
    self.brake_release_base = None

    accel, plain, baseline = 0., False, 0.
    if long_active:
      accel = float(np.clip(plan_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      # Continue a bounded release ramp while stopped because the plan may not break static hold.
      if self.release_ramp is None or not standstill:
        self.breakaway_frames = 0
      else:
        self.breakaway_frames += 1
      breakaway = standstill and self.breakaway_frames <= BREAKAWAY_FRAMES
      # Bound breakaway by stock authority and by the plan-relative margin.
      ramp_ceiling = max(accel, min(CarControllerParams.ACCEL_BREAKAWAY_MAX,
                                    accel + CarControllerParams.ACCEL_BREAKAWAY_OVERSHOOT))
      if self.release_ramp is not None and (self.release_ramp < accel or breakaway):
        # The release ramp owns the command until it reaches the plan. Body-latched holds remain
        # at the relaxed command until the body lets go.
        accel = self.release_ramp
        if not (sm.latched_release and body_hold):
          # Stock's ramp through the unlatch pulse window and once rolling; quicker while the car
          # still stands after it, so the pull-away does not wait on the ramp.
          ramp_rate = CarControllerParams.ACCEL_RELEASE_RAMP
          if standstill and self.breakaway_frames > RESUME_UNLATCH_LATCHED_FRAMES and not sm.resume_unlatching:
            ramp_rate = CarControllerParams.ACCEL_RELEASE_RAMP_STOPPED
          # Follow a falling plan ceiling at the winddown limit.
          self.release_ramp = max(min(self.release_ramp + ramp_rate * DT_CTRL, ramp_ceiling),
                                  self.release_ramp + CarControllerParams.ACCEL_WINDDOWN_LIMIT)
      else:
        self.release_ramp = None
        plain = True
        # Track overrides in accel_last so control resumes through the slew limiter.
        target = accel
        accel = self._shape(target, base_last, plan_accel, v_ego, climb)
        baseline = self._shape(target, self.baseline, plan_accel, v_ego, False)
        if plan_accel <= CarControllerParams.HANDOVER_BRAKE or (lead_visible and plan_accel < 0.):
          # A brake request, or any slowing behind a lead, is never answered later than it would have been without
          # the handover climb.
          accel = min(accel, baseline)
        if friction_braking and plan_accel >= 0. and not standstill and self.brake_release_frames < self.brake_release_bound:
          # The plan is done braking but the DSC is not: cross the PCM's release threshold, the reference alike.
          self.brake_release_frames += 1
          lifted = self._brake_release(accel, accel_last, v_ego)
          if self.race and lifted > accel:
            self.brake_release_base = accel
          accel = lifted
          baseline = self._brake_release(baseline, self.baseline, v_ego)
      if not plain:
        baseline = accel
      accel = self._hold(accel, accel_last, plan_accel, sm)
      # The reference goes through the same hold rules on its own history, so it is the whole command the shaper
      # without the handover climb would have sent.
      baseline = self._hold(baseline, self.baseline, plan_accel, sm)
    self.baseline = baseline
    return accel
