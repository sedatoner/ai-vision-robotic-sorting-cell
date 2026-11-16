"""Robot program: PLC handshake + pick-and-place step sequence.

Pure Python (tests/test_pick_program.py). The hardware is reached through the
small ``ArmPort`` interface, so the same logic runs against Webots and against
a fake arm in the tests. This is the part a real robot controller (UR
Polyscope program) would hold; the PLC only says *when* to pick.

Handshake with FB_RobotInterface (docs/tag_list.md):
    PickCmd TRUE  -> Busy TRUE, robot works
    part placed   -> Busy FALSE, Done TRUE
    PickCmd FALSE -> Done FALSE (handshake complete)
    any failure   -> Error TRUE until PickCmd goes FALSE

Steps:
    HOMING -> IDLE -> LOCATE -> APPROACH -> DESCEND -> GRASP -> LIFT
           -> TRANSFER -> RELEASE -> RETURN -> DONE -> IDLE

PickCmd dropped before Done (PLC left Running, e.g. protective stop):
    * part not held yet -> RETRACT (straight up) and RETURN; the part is still
      on the belt, exactly what the PLC assumes after an abort.
    * part already held -> finish placing it (never drop a part on the belt),
      then remember it: the PLC's next PickCmd for this part is answered with
      Done at once instead of looking for a part that is gone.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from enum import Enum
from typing import Protocol, Sequence

log = logging.getLogger("pick_program")

Xyz = tuple[float, float, float]


class Step(Enum):
    HOMING = "homing"
    IDLE = "idle"
    LOCATE = "locate"
    APPROACH = "approach"
    DESCEND = "descend"
    GRASP = "grasp"
    LIFT = "lift"
    TRANSFER = "transfer"
    RELEASE = "release"
    RETURN = "return"
    RETRACT = "retract"
    DONE = "done"
    ERROR = "error"


# Steps in which the part is not yet held: a PickCmd drop aborts them.
_ABORTABLE = {Step.LOCATE, Step.APPROACH, Step.DESCEND, Step.GRASP}


class ArmPort(Protocol):
    """What the program needs from the arm (world coordinates, metres)."""

    def motion_finished(self) -> bool: ...
    def move_joint(self, xyz: Sequence[float]) -> None: ...
    def move_linear(self, xyz: Sequence[float]) -> None: ...
    def locate_part(self) -> tuple[float, float] | None: ...
    def set_vacuum(self, on: bool) -> None: ...
    def holding(self) -> bool: ...


@dataclass(frozen=True)
class ProgramSettings:
    view_xyz: Xyz               # home: pick camera above the pick position
    place_xyz: Xyz              # above the reject bin
    part_top_z: float
    approach_height: float      # above the part top
    grasp_gap: float            # suction point above the part top when gripping
    settle_time_s: float        # wait after PickCmd before taking the picture
    grip_timeout_s: float
    release_time_s: float


class PickProgram:
    """Call ``update()`` once per control step."""

    def __init__(self, arm: ArmPort, settings: ProgramSettings) -> None:
        self.arm = arm
        self.cfg = settings
        self.step = Step.HOMING
        self.error_text = ""
        self.placed_unacked = False     # part placed after an aborted PickCmd
        self._aborted = False
        self._timer_start = 0.0
        self._above_part: Xyz = settings.view_xyz
        self.arm.move_joint(settings.view_xyz)

    # ----------------------------------------------------------- outputs
    @property
    def busy(self) -> bool:
        return self.step not in (Step.IDLE, Step.DONE, Step.ERROR)

    @property
    def done(self) -> bool:
        return self.step is Step.DONE

    @property
    def error(self) -> bool:
        return self.step is Step.ERROR

    # -------------------------------------------------------------- main
    def update(self, pick: bool, now: float) -> None:
        if not pick and self.step in _ABORTABLE:
            self._abort()
        handler = getattr(self, f"_step_{self.step.value}")
        handler(pick, now)

    def _goto(self, step: Step) -> None:
        log.info("Robot step %s -> %s", self.step.value, step.value)
        self.step = step

    def _fail(self, text: str) -> None:
        log.error("Robot error: %s", text)
        self.error_text = text
        self.arm.set_vacuum(False)
        self._goto(Step.ERROR)

    def _abort(self) -> None:
        log.warning("PickCmd dropped in step %s: part stays on the belt", self.step.value)
        if self.step is Step.LOCATE:            # arm has not moved yet
            self._goto(Step.IDLE)
            return
        self.arm.set_vacuum(False)
        self.arm.move_linear(self._above_part)  # straight up, away from the belt
        self._goto(Step.RETRACT)

    # ------------------------------------------------------------- steps
    def _step_homing(self, pick: bool, now: float) -> None:
        if self.arm.motion_finished():
            self._goto(Step.IDLE)

    def _step_idle(self, pick: bool, now: float) -> None:
        if not pick:
            return
        if self.placed_unacked:
            log.info("PickCmd for the part already placed after an abort -> Done")
            self.placed_unacked = False
            self._goto(Step.DONE)
            return
        self._aborted = False
        self._timer_start = now
        self._goto(Step.LOCATE)

    def _step_locate(self, pick: bool, now: float) -> None:
        if now - self._timer_start < self.cfg.settle_time_s:
            return                              # let the part come to rest on the belt
        found = self.arm.locate_part()
        if found is None:
            self._fail("no part found by the pick camera")
            return
        x, y = found
        log.info("Part located at x=%.3f y=%.3f", x, y)
        self._above_part = (x, y, self.cfg.part_top_z + self.cfg.approach_height)
        self.arm.move_joint(self._above_part)
        self._goto(Step.APPROACH)

    def _step_approach(self, pick: bool, now: float) -> None:
        if self.arm.motion_finished():
            x, y, _ = self._above_part
            self.arm.move_linear((x, y, self.cfg.part_top_z + self.cfg.grasp_gap))
            self._goto(Step.DESCEND)

    def _step_descend(self, pick: bool, now: float) -> None:
        if self.arm.motion_finished():
            self.arm.set_vacuum(True)
            self._timer_start = now
            self._goto(Step.GRASP)

    def _step_grasp(self, pick: bool, now: float) -> None:
        if self.arm.holding():
            self.arm.move_linear(self._above_part)
            self._goto(Step.LIFT)
        elif now - self._timer_start > self.cfg.grip_timeout_s:
            self._fail("vacuum did not grip the part")
            self.arm.move_linear(self._above_part)

    def _step_lift(self, pick: bool, now: float) -> None:
        self._aborted |= not pick
        if not self.arm.holding():
            self._fail("part lost during lift")
            return
        if self.arm.motion_finished():
            self.arm.move_joint(self.cfg.place_xyz)
            self._goto(Step.TRANSFER)

    def _step_transfer(self, pick: bool, now: float) -> None:
        self._aborted |= not pick
        if not self.arm.holding():
            self._fail("part lost during transfer")
            return
        if self.arm.motion_finished():
            self.arm.set_vacuum(False)
            self._timer_start = now
            self._goto(Step.RELEASE)

    def _step_release(self, pick: bool, now: float) -> None:
        self._aborted |= not pick
        if now - self._timer_start >= self.cfg.release_time_s:
            self.arm.move_joint(self.cfg.view_xyz)
            self._goto(Step.RETURN)

    def _step_return(self, pick: bool, now: float) -> None:
        self._aborted |= not pick
        if not self.arm.motion_finished():
            return
        if self._aborted:
            self.placed_unacked = True
            self._goto(Step.IDLE)
        else:
            self._goto(Step.DONE)

    def _step_retract(self, pick: bool, now: float) -> None:
        if self.arm.motion_finished():
            self.arm.move_joint(self.cfg.view_xyz)
            self._goto(Step.HOMING)

    def _step_done(self, pick: bool, now: float) -> None:
        if not pick:
            self._goto(Step.IDLE)

    def _step_error(self, pick: bool, now: float) -> None:
        # Stay in ERROR (Error = TRUE) until the PLC drops PickCmd, then go home.
        if not pick and self.arm.motion_finished():
            self.error_text = ""
            self.arm.move_joint(self.cfg.view_xyz)
            self._goto(Step.HOMING)
