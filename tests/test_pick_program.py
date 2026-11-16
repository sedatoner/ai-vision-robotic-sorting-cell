"""Robot program: PLC handshake, pick sequence, aborts and errors (fake arm)."""

import pytest

from pick_program import PickProgram, ProgramSettings, Step

SETTINGS = ProgramSettings(view_xyz=(0.43, 0.0, 0.965), place_xyz=(0.95, -0.6, 0.65),
                           part_top_z=0.765, approach_height=0.10, grasp_gap=0.003,
                           settle_time_s=0.2, grip_timeout_s=0.5, release_time_s=0.3)
DT = 0.016


class FakeArm:
    """Motions take `steps_per_move` updates; vacuum grips if a part is under the tool."""

    def __init__(self, part=(0.5, 0.01), steps_per_move=3):
        self.part = part
        self.steps_per_move = steps_per_move
        self.remaining = 0
        self.position = None
        self.vacuum = False
        self.held = False
        self.moves = []

    def tick(self):
        self.remaining = max(0, self.remaining - 1)
        if self.remaining == 0 and self.vacuum and self.part and self.position[2] < 0.78:
            self.held = True

    def motion_finished(self):
        return self.remaining == 0

    def move_joint(self, xyz):
        self._move("joint", xyz)

    def move_linear(self, xyz):
        self._move("linear", xyz)

    def _move(self, kind, xyz):
        self.moves.append((kind, tuple(xyz)))
        self.position = tuple(xyz)
        self.remaining = self.steps_per_move

    def locate_part(self):
        return self.part

    def set_vacuum(self, on):
        self.vacuum = on
        if not on and self.held:
            self.held = False
            self.part = None            # dropped into the bin

    def holding(self):
        return self.held


def run(program, arm, pick, steps, t0=0.0):
    t = t0
    for _ in range(steps):
        program.update(pick, t)
        arm.tick()
        t += DT
    return t


def run_until(program, arm, pick, step, t0=0.0, limit=500):
    t = t0
    for _ in range(limit):
        if program.step is step:
            return t
        program.update(pick, t)
        arm.tick()
        t += DT
    raise AssertionError(f"step {step} not reached, stuck in {program.step}")


def test_full_pick_cycle_and_handshake():
    arm = FakeArm()
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    assert not program.busy and not program.done

    t = run(program, arm, True, 1, t)
    assert program.busy                                        # Busy right after PickCmd
    t = run_until(program, arm, True, Step.DONE, t)
    assert program.done and not program.busy and not program.error
    kinds = [kind for kind, _ in arm.moves]
    assert kinds == ["joint", "joint", "linear", "linear", "joint", "joint"]
    assert arm.moves[2][1] == pytest.approx((0.5, 0.01, 0.768))   # grasp at the located part
    assert arm.moves[4][1] == SETTINGS.place_xyz
    assert arm.part is None                                    # released into the bin

    run(program, arm, True, 5, t)
    assert program.done                                        # Done held while PickCmd TRUE
    run(program, arm, False, 1, t)
    assert program.step is Step.IDLE and not program.done


def test_no_part_found_reports_error_until_pickcmd_drops():
    arm = FakeArm(part=None)
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    t = run_until(program, arm, True, Step.ERROR, t)
    assert program.error and not program.busy and program.error_text
    run(program, arm, True, 10, t)
    assert program.error
    run_until(program, arm, False, Step.IDLE, t)
    assert not program.error


def test_grip_timeout_is_an_error():
    arm = FakeArm()
    arm.tick = lambda: setattr(arm, "remaining", max(0, arm.remaining - 1))   # never grips
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    run_until(program, arm, True, Step.ERROR, t)
    assert "grip" in program.error_text and not arm.vacuum


def test_abort_before_grasp_retracts_and_leaves_part():
    arm = FakeArm(steps_per_move=10)
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    t = run_until(program, arm, True, Step.DESCEND, t)
    t = run(program, arm, False, 1, t)                         # PLC aborts
    assert program.step is Step.RETRACT and not arm.vacuum
    assert arm.moves[-1] == ("linear", (0.5, 0.01, 0.865))    # straight up
    run_until(program, arm, False, Step.IDLE, t)
    assert arm.part == (0.5, 0.01) and not program.placed_unacked


def test_abort_after_grasp_finishes_place_and_acks_next_pickcmd():
    arm = FakeArm(steps_per_move=10)
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    t = run_until(program, arm, True, Step.TRANSFER, t)
    t = run_until(program, arm, False, Step.IDLE, t)           # aborted while carrying
    assert arm.part is None and program.placed_unacked and not program.done
    moves_before = len(arm.moves)
    run(program, arm, True, 2, t)                              # PLC asks again
    assert program.done and len(arm.moves) == moves_before     # Done without moving


def test_abort_during_settle_time_does_not_move():
    arm = FakeArm()
    program = PickProgram(arm, SETTINGS)
    t = run_until(program, arm, False, Step.IDLE)
    moves_before = len(arm.moves)
    t = run(program, arm, True, 2, t)
    assert program.step is Step.LOCATE
    run(program, arm, False, 1, t)
    assert program.step is Step.IDLE and len(arm.moves) == moves_before
