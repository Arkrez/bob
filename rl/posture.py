"""Sit, stand and e-stop on top of the walking policy, shared by ros_policy_node.py (the real robot)
and the Webots bridge. Numpy only.

Modes (std_msgs/String on /bob_mode, sent by ps4_teleop.py):
    walk    the walker runs; after STAND_AFTER s of zero command he eases into the standing pose and
            holds it (walkers keep stepping on the spot otherwise)
    sit     ease down into SIT over SIT_BLEND s and hold it; the walker is paused
    estop   freeze: hold the joint targets of that moment, ignore every command until "walk" or "sit"
Leaving sit or estop for walk eases into the standing pose first, then the gait restarts from phase 0.

Why SIT is a crouch, not belly-down: in MuJoCo the 5.2 kg EGO Bob can't push back up off his belly
(every route tried stalls the 2.45 N.m servos and ends 3-5 cm short of standing). From this crouch,
4 cm below standing, he rises with 1.9 N.m peak (EGO) or 1.4 N.m (LiPo Bob).
"""

import numpy as np

from spec import CONTROL_DT, STAND

SIT = np.tile([0.0, 0.3, 1.4], 4)   # yaw, hip, knee (rad): body 14.5 cm up instead of 18.3 cm
SIT_BLEND = 1.5                     # s to ease down into SIT, or back up to STAND
STAND_BLEND = 0.4                   # s to ease from walking targets into STAND on a zero command
STAND_AFTER = 0.5                   # s of zero command before he stops stepping
MODES = ("walk", "sit", "estop")


class Posture:
    def __init__(self, auto_stand=True):
        self.mode = "walk"
        self.auto_stand = auto_stand   # the Webots bridge has its own zero-command standing
        self.zero_for = 0.0
        self.standing = False          # walk mode, holding STAND because the command is zero
        self.rising = False            # walk mode, easing up to STAND after sit or estop
        self._from = self._to = None   # blend: from these targets to these, over self._secs
        self._t, self._secs = 1.0, SIT_BLEND
        self.restart_gait = False      # set when the walker takes over again: reset phase and last action

    def set_mode(self, mode, targets):
        """targets: the joint targets being sent right now (rad, 12)."""
        if mode not in MODES or mode == self.mode:
            return
        targets = np.asarray(targets, dtype=float).copy()
        if mode == "sit":
            self._blend(targets, SIT, SIT_BLEND)
        elif mode == "estop":
            self._blend(targets, targets, CONTROL_DT)
        else:   # walk, from sit or estop: stand up first
            self._blend(targets, STAND, SIT_BLEND)
            self.rising = True
        self.standing = False
        self.mode = mode

    def _blend(self, frm, to, secs):
        self._from, self._to, self._t, self._secs = np.asarray(frm, float), np.asarray(to, float), 0.0, secs

    def _blended(self):
        self._t = min(1.0, self._t + CONTROL_DT / self._secs)
        s = 0.5 - 0.5 * np.cos(np.pi * self._t)   # smooth start and stop
        return self._from + (self._to - self._from) * s

    def override(self, command, targets):
        """Joint targets to send instead of the walker's this control step, or None to run the walker.
        command: the walker command (vx, vy, wz); targets: the targets sent last step."""
        if self.mode != "walk":
            return self._blended()
        moving = np.abs(command).max() > 1e-3
        if self.rising:
            if self._t < 1.0:
                return self._blended()
            self.rising = False
            self.standing = True       # up: hold STAND until a command comes
        if moving:
            self.zero_for = 0.0
            if self.standing:
                self.standing, self.restart_gait = False, True
            return None
        self.zero_for += CONTROL_DT
        if self.standing:
            return self._blended()
        if self.auto_stand and self.zero_for >= STAND_AFTER:
            self._blend(targets, STAND, STAND_BLEND)
            self.standing = True
            return self._blended()
        return None

    def take_restart(self):
        """True once after the walker should restart its gait cleanly (phase 0, zero last action)."""
        r, self.restart_gait = self.restart_gait, False
        return r
