#!/usr/bin/env python3
"""Host-side simulation of the RC -> flight-controller flip data path.

This models the 04071d2 baseline (the state after the rollback):
  * remote stick/AUX2 state -> 25-byte RC frame -> FC Remote fields
  * Remote_Analy link-loss reset and 4 ms Control_Mode_Update
  * Control_Mode_Flip lift -> clear -> rate-integrate state machine
  * the normal self-level attitude target while the flip branch is not active

Physical stick axes are expressed as the FC sees them:
  lateral  1000 = full left, 2000 = full right  -> FC Remote.roll
  foreaft  1000 = full back, 2000 = full forward -> FC Remote.pitch
  remote AUX2: 1000 = low, 2000 = high (KEY_8 toggles)

The remote's software channel names are crossed with the FC parse names, so the
25-byte frame carries remote ch[2] (its "roll", physical foreaft) at offset 8,
which the FC calls Remote.pitch, and remote ch[3] (its "pitch", physical
lateral) at offset 10, which the FC calls Remote.roll.  This model sends the
physical axes straight to the FC fields that the flight code reads.
"""

from dataclasses import dataclass, field
from typing import Callable, Optional

TICK_MS = 4
LIFT_CNT = 75
TIMEOUT = 333
RECENTER = None  # baseline 04071d2 has no recenter lock


@dataclass
class Flip:
    sumxy: int = 0  # actual static initializer {0}; latch init overwrites it
    total: int = 0
    roll_cnt: int = 0
    pitch_cnt: int = 0
    q: int = 0  # FC Remote.roll high  -> roll-rate +
    h: int = 0  # FC Remote.roll low   -> roll-rate -
    z: int = 0  # FC Remote.pitch low  -> pitch-rate +
    y: int = 0  # FC Remote.pitch high -> pitch-rate -
    angle_roll: float = 0.0
    angle_pitch: float = 0.0
    roll_active: int = 0
    pitch_active: int = 0
    rate_x: float = 0.0
    rate_y: float = 0.0

    def clear_flags(self):
        self.q = self.h = self.z = self.y = 0
        self.roll_cnt = self.pitch_cnt = self.total = 0
        self.roll_active = self.pitch_active = 0


@dataclass
class FC:
    # Remote_t starts zeroed; Remote_Analy fills 1500/1000 once it runs.
    remote_roll: int = 0
    remote_pitch: int = 0
    remote_aux2: int = 0
    connected: bool = False
    lost_cnt: int = 0
    latch_inited: bool = False

    flip: Flip = field(default_factory=Flip)
    mode_zdg: int = 0
    pid_roll_des: float = 0.0
    pid_pitch_des: float = 0.0
    # Two-stick trim values (stored in EEPROM): added to the attitude target
    # at the bottom of Control_Mode_Update on EVERY 4 ms tick.
    trim_roll: float = 0.0
    trim_pitch: float = 0.0
    max_roll_des: float = 0.0
    max_pitch_des: float = 0.0
    max_flip_roll_des: float = 0.0
    max_flip_pitch_des: float = 0.0
    fix_flip_trim: bool = False
    defer_latch_init: bool = False

    # trace
    trace: list = field(default_factory=list)
    last_branch: str = ""

    def log(self, t_ms: int, msg: str):
        self.trace.append((t_ms, msg))

    # ---- RC frame parse (ANO 0x03) -------------------------------------
    def rx_frame(self, t_ms: int, lateral: int, foreaft: int, aux2: int):
        self.remote_roll = lateral
        self.remote_pitch = foreaft
        self.remote_aux2 = aux2
        self.connected = True
        self.lost_cnt = 0  # Remote_Notify_Rx

    # ---- Remote_Analy at 10 ms -----------------------------------------
    def remote_analy(self, t_ms: int):
        if self.connected and self.lost_cnt < 200:
            self.lost_cnt += 1
            if self.lost_cnt >= 50:  # 0.5 s: attitude channels center
                self.remote_roll = 1500
                self.remote_pitch = 1500
            return
        self.remote_roll = 1500
        self.remote_pitch = 1500
        self.remote_aux2 = 1000
        # (throttle handling not needed for the direction trace)
        if self.lost_cnt < 300:
            self.lost_cnt += 1

    # ---- Control_Mode_Flip --------------------------------------------
    def _flip_end(self, t_ms: int, why: str):
        f = self.flip
        f.sumxy = 3000 - f.sumxy
        f.total = 0
        f.roll_active = f.pitch_active = 0
        self.mode_zdg = 1
        self.log(t_ms, f"FLIP_END({why}) sumxy={f.sumxy}")

    def _flip_abort(self, t_ms: int):
        f = self.flip
        f.sumxy = 3000 - f.sumxy
        f.total = 0
        f.q = f.h = f.z = f.y = 0
        f.roll_cnt = f.pitch_cnt = 0
        f.roll_active = f.pitch_active = 0
        self.mode_zdg = 1
        self.log(t_ms, f"FLIP_ABORT timeout sumxy={f.sumxy}")

    def _mode_flip(self, t_ms: int):
        f = self.flip
        # baseline: no wait_center and no entry clear
        if self.fix_flip_trim:
            # candidate fix: while flip mode is active, never let the normal
            # attitude target / trim integrate; hold level until the flip
            # rate target takes over.
            self.pid_roll_des = 0.0
            self.pid_pitch_des = 0.0
        f.total += 1

        if self.remote_roll >= 1900:
            if not f.q:
                self.log(t_ms, f"DIR q=1 (Remote.roll={self.remote_roll})")
            f.q = 1
        if self.remote_roll <= 1100:
            if not f.h:
                self.log(t_ms, f"DIR h=1 (Remote.roll={self.remote_roll})")
            f.h = 1
        if self.remote_pitch >= 1900:
            if not f.y:
                self.log(t_ms, f"DIR y=1 (Remote.pitch={self.remote_pitch})")
            f.y = 1
        if self.remote_pitch <= 1100:
            if not f.z:
                self.log(t_ms, f"DIR z=1 (Remote.pitch={self.remote_pitch})")
            f.z = 1

        branch = ""
        if f.q:
            branch = "q(roll-rate+)"
            f.roll_cnt += 1
            if f.roll_cnt <= LIFT_CNT:
                pass
            elif f.roll_cnt <= LIFT_CNT + 1:
                f.angle_roll = 0.0
            else:
                if f.angle_roll <= 1300.0:
                    f.roll_active = 1
                    f.rate_x = 1600.0
                    self.pid_pitch_des = 0.0
                    f.angle_roll += 1600.0 * 0.04
                else:
                    f.q = 0
                    f.roll_cnt = 0
                    f.roll_active = 0
                    self._flip_end(t_ms, "q/right-roll")
        elif f.h:
            branch = "h(roll-rate-)"
            f.roll_cnt += 1
            if f.roll_cnt <= LIFT_CNT:
                pass
            elif f.roll_cnt <= LIFT_CNT + 1:
                f.angle_roll = 0.0
            else:
                if f.angle_roll >= -1300.0:
                    f.roll_active = 1
                    f.rate_x = -1600.0
                    self.pid_pitch_des = 0.0
                    f.angle_roll += -1600.0 * 0.04
                else:
                    f.h = 0
                    f.roll_cnt = 0
                    f.roll_active = 0
                    self._flip_end(t_ms, "h/left-roll")
        elif f.z:
            branch = "z(pitch-rate+)"
            f.pitch_cnt += 1
            if f.pitch_cnt <= LIFT_CNT:
                pass
            elif f.pitch_cnt <= LIFT_CNT + 1:
                f.angle_pitch = 0.0
            else:
                if f.angle_pitch <= 700.0:
                    f.pitch_active = 1
                    f.rate_y = 2500.0
                    self.pid_roll_des = 0.0
                    f.angle_pitch += 2500.0 * 0.04
                else:
                    f.z = 0
                    f.pitch_cnt = 0
                    f.pitch_active = 0
                    self._flip_end(t_ms, "z/pitch+")
        elif f.y:
            branch = "y(pitch-rate-)"
            f.pitch_cnt += 1
            if f.pitch_cnt <= LIFT_CNT:
                pass
            elif f.pitch_cnt <= LIFT_CNT + 1:
                f.angle_pitch = 0.0
            else:
                if f.angle_pitch >= -700.0:
                    f.pitch_active = 1
                    f.rate_y = -2500.0
                    self.pid_roll_des = 0.0
                    f.angle_pitch += -2500.0 * 0.04
                else:
                    f.y = 0
                    f.pitch_cnt = 0
                    f.pitch_active = 0
                    self._flip_end(t_ms, "y/pitch-")

        if branch and branch != self.last_branch:
            self.log(t_ms, f"FLIP_BRANCH {branch}")
        self.last_branch = branch

        if f.total >= TIMEOUT:
            self._flip_abort(t_ms)

    # ---- Control_Mode_Update at 4 ms ----------------------------------
    def control_mode_update(self, t_ms: int):
        f = self.flip
        if not self.latch_inited:
            if not self.defer_latch_init or self.connected:
                self.latch_inited = True
                # baseline Control_Mode_Latch_Init:
                f.sumxy = 1000 if self.remote_aux2 == 2000 else 2000
                self.log(t_ms, f"LATCH_INIT Remote.aux2={self.remote_aux2} sumxy={f.sumxy}")

        # Candidate gate: before the first valid RC frame neither mode select
        # nor the flip branch is allowed to run.
        if self.defer_latch_init and not self.latch_inited:
            self.pid_roll_des = (self.remote_roll - 1500) * 0.04 + self.trim_roll
            self.pid_pitch_des = -(self.remote_pitch - 1500) * 0.04 + self.trim_pitch
            if abs(self.pid_roll_des) > abs(self.max_roll_des):
                self.max_roll_des = self.pid_roll_des
            if abs(self.pid_pitch_des) > abs(self.max_pitch_des):
                self.max_pitch_des = self.pid_pitch_des
            return

        # outer clear block
        if f.sumxy != self.remote_aux2:
            if f.q or f.h or f.z or f.y or f.roll_active or f.pitch_active or f.total:
                self.log(t_ms, f"CLEAR flags q/h={f.q}/{f.h} z/y={f.z}/{f.y} total={f.total} sumxy={f.sumxy} aux2={self.remote_aux2}")
            f.roll_active = f.pitch_active = 0
            f.q = f.h = f.z = f.y = 0
            f.roll_cnt = f.pitch_cnt = f.total = 0

        if f.sumxy == self.remote_aux2:
            if f.total == 0:
                self.log(t_ms, f"FLIP_MODE_ON sumxy={f.sumxy} aux2={self.remote_aux2} roll={self.remote_roll} pitch={self.remote_pitch}")
            self._mode_flip(t_ms)
        else:
            # Normal mode: direct stick mapping (flow not valid in the scenario)
            if f.total:
                f.total = 0
            self.pid_roll_des = (self.remote_roll - 1500) * 0.04
            self.pid_pitch_des = -(self.remote_pitch - 1500) * 0.04

        # Baseline 04071d2, control_mode.c bottom: trim is added after the
        # branch in every non-position-hold mode, including flip mode while
        # it waits for a direction.  The candidate fix skips the trim while
        # the flip branch owns the attitude target.
        in_flip = (f.sumxy == self.remote_aux2)
        if not (self.fix_flip_trim and in_flip):
            self.pid_roll_des += self.trim_roll
            self.pid_pitch_des += self.trim_pitch
        if abs(self.pid_roll_des) > abs(self.max_roll_des):
            self.max_roll_des = self.pid_roll_des
        if abs(self.pid_pitch_des) > abs(self.max_pitch_des):
            self.max_pitch_des = self.pid_pitch_des
        if in_flip:
            if abs(self.pid_roll_des) > abs(self.max_flip_roll_des):
                self.max_flip_roll_des = self.pid_roll_des
            if abs(self.pid_pitch_des) > abs(self.max_flip_pitch_des):
                self.max_flip_pitch_des = self.pid_pitch_des


@dataclass
class Scenario:
    name: str
    remote_aux2_at_boot: int = 1000
    duration_ms: int = 3000
    # events: (time_ms, dict with optional lateral/foreaft/aux2_toggle)
    events: list = field(default_factory=list)
    trim_roll: float = 0.0
    trim_pitch: float = 0.0
    fix_flip_trim: bool = False
    defer_latch_init: bool = False


def run(s: Scenario):
    fc = FC(trim_roll=s.trim_roll, trim_pitch=s.trim_pitch,
            fix_flip_trim=s.fix_flip_trim,
            defer_latch_init=s.defer_latch_init)
    remote_aux2 = s.remote_aux2_at_boot
    lateral = 1500
    foreaft = 1500
    link_up = True
    events = sorted(s.events, key=lambda e: e[0])

    # deterministic event application just before the tick at that time
    pending = list(events)
    # Base scheduler tick is 2 ms; the mode task runs every 4 ms and the
    # remote task every 10 ms.  Iterate the 2 ms base so the 10 ms task is
    # actually executed at 10, 30, 50 ... (not only at 20 ms multiples).
    for t in range(2, s.duration_ms + 1, 2):
        # apply any events due at or before this tick
        while pending and pending[0][0] <= t:
            et, ev = pending.pop(0)
            if ev.get("toggle_aux2"):
                remote_aux2 = 1000 if remote_aux2 >= 1500 else 2000
                print(f"[{s.name}] t={et}ms KEY_8 -> remote aux2={remote_aux2}")
            if "lateral" in ev:
                lateral = ev["lateral"]
            if "foreaft" in ev:
                foreaft = ev["foreaft"]
            if ev.get("link_drop"):
                link_up = False
                print(f"[{s.name}] t={et}ms LINK DROP")
            if ev.get("link_up"):
                link_up = True
                print(f"[{s.name}] t={et}ms LINK UP")
        # RC frame every 20 ms when linked
        if t % 20 == 0 and link_up:
            fc.rx_frame(t, lateral, foreaft, remote_aux2)
        # Remote_Analy every 10 ms
        if t % 10 == 0:
            fc.remote_analy(t)
        if t % TICK_MS == 0:
            fc.control_mode_update(t)

    print(f"\n=== {s.name} === (duration {s.duration_ms} ms)")
    last_t = -1
    for t, msg in fc.trace:
        if t != last_t:
            print(f"  t={t:5d}ms", end="")
            last_t = t
        else:
            print(" " * 11, end="")
        print(" " + msg)
    print(f"  END: sumxy={fc.flip.sumxy} aux2={fc.remote_aux2} q={fc.flip.q} h={fc.flip.h} z={fc.flip.z} y={fc.flip.y} "
          f"des_roll={fc.pid_roll_des:.1f} des_pitch={fc.pid_pitch_des:.1f} "
          f"MAX_des_roll={fc.max_roll_des:.1f} MAX_des_pitch={fc.max_pitch_des:.1f} "
          f"MAX_FLIP_des_roll={fc.max_flip_roll_des:.1f} MAX_FLIP_des_pitch={fc.max_flip_pitch_des:.1f}")
    return fc


def scenarios():
    yield Scenario("S1_center_plus_key8_only", 1000, 3000,
                   [(1000, {"toggle_aux2": True})])
    yield Scenario("S2_remote_aux2_left_on_at_fc_boot", 2000, 1000, [])
    yield Scenario("S3_right_roll_flip_then_key8_centered", 1000, 4000, [
        (1000, {"toggle_aux2": True}),
        (1000, {"lateral": 2000}),
        (1300, {"lateral": 1500}),
        (2500, {"toggle_aux2": True}),
    ])
    yield Scenario("S4_hold_right_during_and_after_flip", 1000, 4000, [
        (1000, {"toggle_aux2": True}),
        (1000, {"lateral": 2000}),
        (3000, {"lateral": 1500}),
    ])
    yield Scenario("S5_left_roll_flip_then_key8", 1000, 4000, [
        (1000, {"toggle_aux2": True}),
        (1000, {"lateral": 1000}),
        (1300, {"lateral": 1500}),
        (2500, {"toggle_aux2": True}),
    ])
    yield Scenario("S6_forward_pitch_then_key8", 1000, 4000, [
        (1000, {"toggle_aux2": True}),
        (1000, {"foreaft": 2000}),
        (1300, {"foreaft": 1500}),
        (2500, {"toggle_aux2": True}),
    ])
    yield Scenario("S7_boot_aux2_high_then_center_enable", 2000, 3000, [
        (1000, {"toggle_aux2": True}),
        (2000, {"toggle_aux2": True}),
    ])
    yield Scenario("S8_right_flip_then_link_drop", 1000, 6000, [
        (1000, {"toggle_aux2": True}),
        (1000, {"lateral": 2000}),
        (1300, {"lateral": 1500}),
        (2500, {"link_drop": True}),
    ])
    yield Scenario("S9_center_key8_only_trim_roll+1", 1000, 2600,
                   trim_roll=1.0, trim_pitch=-0.5,
                   events=[(1000, {"toggle_aux2": True})])
    yield Scenario("S10_right_flip_then_trim_wait", 1000, 4000,
                   trim_roll=1.0, trim_pitch=-0.5,
                   events=[
                       (1000, {"toggle_aux2": True}),
                       (1000, {"lateral": 2000}),
                       (1300, {"lateral": 1500}),
                       (2500, {"toggle_aux2": True}),
                   ])
    yield Scenario("S11_center_key8_only_trim_roll+1_FIXED", 1000, 2600,
                   trim_roll=1.0, trim_pitch=-0.5, fix_flip_trim=True,
                   events=[(1000, {"toggle_aux2": True})])
    yield Scenario("S12_right_flip_then_trim_wait_FIXED", 1000, 4000,
                   trim_roll=1.0, trim_pitch=-0.5, fix_flip_trim=True,
                   events=[
                       (1000, {"toggle_aux2": True}),
                       (1000, {"lateral": 2000}),
                       (1300, {"lateral": 1500}),
                       (2500, {"toggle_aux2": True}),
                   ])
    yield Scenario("S13_boot_aux2_high_FIXED_deferred_latch", 2000, 1000,
                   trim_roll=1.0, trim_pitch=-0.5,
                   fix_flip_trim=True, defer_latch_init=True)
    yield Scenario("S14_center_key8_only_deferred_latch", 1000, 2600,
                   trim_roll=1.0, trim_pitch=-0.5,
                   fix_flip_trim=True, defer_latch_init=True,
                   events=[(1000, {"toggle_aux2": True})])


if __name__ == "__main__":
    for s in scenarios():
        run(s)
        print()
