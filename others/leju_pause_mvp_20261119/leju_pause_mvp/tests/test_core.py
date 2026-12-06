from dataclasses import replace
from io import StringIO
import json
import math

import pytest

from leju_pause_mvp.core import (
    Arm, Base, Controller, Feedback, Hand, Operator, Settings, Stage, View, Vision, ZERO,
)
from leju_pause_mvp.run import LoadMarker, load_site, write_log


class Plant:
    """Kinematic fixture with independent sample IDs and a compliant box."""

    def __init__(self, config=None):
        self.control = Controller(config or Settings(commissioned=True, place_z_mm=(-353, -347)), 100)
        self.now = 3.0
        self.seq = 0
        self.positions = [[500.0, 120.0, -350.0], [500.0, -120.0, -350.0]]
        self.op = Operator(0.0, 0.0, True, False, False, 0.0, 0.0, None, None)
        self.last_output = self.control.zeros()
        self.sample = None

    def feedback(self):
        n = max(0.0, (232.0 - (self.positions[0][1] - self.positions[1][1])) * 6)
        left, right = (
            Arm(self.seq, self.now, tuple(pos), ZERO, math.hypot(*vel), 0.0,
                self.now, True, self.seq, self.now, (0, sign * n, 0))
            for pos, sign, vel in zip(self.positions, (-1, 1),
                                      (self.last_output.left, self.last_output.right))
        )
        base = Base(self.seq, self.now, self.last_output.base_vx, 0.0, self.last_output.base_wz, True)
        right_xyz = self.op.right.xyz if self.op.right else ZERO
        op = replace(self.op, joy_at=self.now, source_at=self.now, right=Hand(self.now, right_xyz))
        return Feedback(left, right, base, op, Vision("sensor", self.seq, self.now, "CLEAR"),
                        View("display", self.seq, self.now))

    def step(self, action=None, edit_sample=None):
        dt = 0.05
        for pos, velocity in zip(self.positions, (self.last_output.left, self.last_output.right)):
            for axis in range(3):
                pos[axis] += velocity[axis] * dt
        self.now += dt
        self.seq += 1
        self.sample = self.feedback()
        if edit_sample:
            self.sample = edit_sample(self.sample)
        self.last_output = self.control.tick(self.sample, self.now, (action,) if action else ())
        return self.last_output

    def wait(self, count=20, edit_sample=None):
        for _ in range(count):
            self.step(edit_sample=edit_sample)

    def settle_until(self, expected, limit=500):
        for _ in range(limit):
            if self.control.stage == expected:
                return
            self.step()
            assert self.control.paused_at is None, self.control.pause_reason
        pytest.fail(f"wanted {expected.name}, got {self.control.stage.name}")

    def start(self):
        self.wait()
        self.step("start")
        assert self.control.stage == Stage.DRIVE_TO_PICK

    def drive(self):
        self.wait()
        self.op = replace(self.op, grip_left=True)
        self.step()
        self.op = replace(self.op, base_vx=.8)
        for _ in range(10):
            result = self.step()
            assert result.base_vx > 0 and result.left == result.right == ZERO
        self.op = replace(self.op, grip_left=False, base_vx=0.0)
        self.wait()

    def to_clamp(self):
        self.start()
        self.drive()
        self.step("arrive")
        self.wait()
        self.step("tare")
        self.wait()
        assert self.control.tare is not None
        self.step("grasp")
        assert self.control.stage == Stage.CLAMP

    def to_place(self):
        self.to_clamp()
        self.settle_until(Stage.DRIVE_TO_PLACE)
        self.drive()
        self.step("arrive")
        self.wait()
        assert self.control.stage == Stage.PLACE_ALIGN

    def support_and_request_release(self):
        self.to_place()
        # Lower with actual manual input, then match the fixture's support height.
        self.op = replace(self.op, grip_right=True)
        self.step()
        self.op = replace(self.op, right=Hand(self.now, (0, 0, -.012)))
        for _ in range(80):
            result = self.step()
            assert result.base_vx == result.base_wz == 0.0
            assert result.left == result.right
        self.op = replace(self.op, grip_right=False)
        self.wait()
        self.step("release")
        assert self.control.stage == Stage.PLACE_ALIGN
        self.step("support")
        assert self.control.stage == Stage.SUPPORTED
        self.wait()
        self.step("release")
        assert self.control.stage == Stage.RELEASE


def assert_zero(output):
    assert output.left == output.right == ZERO
    assert output.base_vx == output.base_wz == 0.0


def test_complete_two_stations():
    plant = Plant()
    plant.support_and_request_release()
    plant.settle_until(Stage.DONE)
    assert plant.control.status(plant.sample, plant.now)["load"] == "EMPTY"
    assert_zero(plant.step())


@pytest.mark.parametrize("stage", list(Stage))
def test_pause_is_global_and_clears_velocity(stage):
    plant = Plant()
    plant.control.started = True
    plant.control.stage = stage
    plant.control.arm_active = True
    plant.control.contact_possible = stage not in {Stage.READY, Stage.DRIVE_TO_PICK, Stage.PICK_ALIGN, Stage.DONE}
    plant.control.clamped_gap = 240 if plant.control.contact_possible else None
    plant.control.tare = (ZERO, ZERO)
    before = plant.control.session
    output = plant.step("pause")
    assert_zero(output)
    assert output.arm_active
    assert output.session > before
    assert plant.control.status(plant.sample, plant.now)["pause"] == "STOPPING"
    assert plant.control.recovery_required == (stage in {Stage.CLAMP, Stage.LIFT, Stage.RELEASE, Stage.RELEASE_SETTLE})


def test_loaded_drive_intrusion_stops_and_reset_drops_old_grip():
    plant = Plant()
    plant.to_clamp()
    plant.settle_until(Stage.DRIVE_TO_PLACE)
    plant.wait()
    plant.op = replace(plant.op, grip_left=True)
    plant.step()
    plant.op = replace(plant.op, base_vx=1.0)
    assert plant.step().base_vx > 0
    result = plant.step(edit_sample=lambda f: replace(f, vision=replace(f.vision, state="OCCUPIED", reason="person")))
    assert_zero(result)
    assert plant.control.pause_reason == "INTRUSION: person"
    assert plant.control.status(plant.sample, plant.now)["load"] == "GRIP_FEEDBACK_IN_RANGE"
    plant.wait()
    assert plant.control.status(plant.sample, plant.now)["pause"] == "STOP_VERIFIED"
    assert_zero(plant.step("reset"))
    assert plant.control.paused_at is not None
    plant.op = replace(plant.op, grip_left=False, base_vx=0.0)
    assert_zero(plant.step("reset"))
    assert plant.control.paused_at is None
    plant.op = replace(plant.op, grip_left=True, base_vx=1.0)
    for _ in range(20):
        assert_zero(plant.step())
    plant.op = replace(plant.op, grip_left=False, base_vx=0.0)
    plant.step()
    plant.op = replace(plant.op, grip_left=True)
    assert_zero(plant.step())
    plant.op = replace(plant.op, base_vx=1.0)
    assert plant.step().base_vx > 0


@pytest.mark.parametrize("edit, reason", [
    (lambda f: replace(f, view=None), "VIEW_MISSING_OR_STALE"),
    (lambda f: replace(f, vision=replace(f.vision, state="UNKNOWN")), "VISION_UNKNOWN"),
    (lambda f: replace(f, operator=None), "OPERATOR_INPUT_STALE"),
    (lambda f: replace(f, left=replace(f.left, force_at=-1.0)), "LEFT_FORCE_STALE_OR_INVALID"),
    (lambda f: replace(f, interlock="extra writer"), "extra writer"),
])
def test_pause_with_no_ui_event(edit, reason):
    plant = Plant()
    plant.start()
    assert_zero(plant.step(edit_sample=edit))
    assert reason in plant.control.pause_reason


def test_camera_restart_requires_new_manual_reset():
    plant = Plant()
    plant.start()
    plant.step(edit_sample=lambda f: replace(f, vision=replace(f.vision, epoch="restart")))
    assert plant.control.pause_reason == "VISUAL_SOURCE_RESTARTED"


def test_cached_stop_sample_cannot_confirm_stop():
    plant = Plant()
    plant.start()
    plant.step("pause")
    plant.step()
    cached = plant.sample
    plant.wait(60, edit_sample=lambda f: replace(f, base=cached.base))
    assert plant.control.status(plant.sample, plant.now)["pause"] == "STOP_UNVERIFIED"
    assert_zero(plant.step("reset"))
    assert plant.control.paused_at is not None


def test_interrupted_release_never_says_empty_or_restarts():
    plant = Plant()
    plant.support_and_request_release()
    plant.wait(6)
    assert_zero(plant.step(edit_sample=lambda f: replace(f, right=replace(f.right, force_at=-math.inf))))
    plant.wait()
    assert_zero(plant.step("reset"))
    assert plant.control.stage == Stage.RELEASE
    assert plant.control.recovery_required
    assert plant.control.status(plant.sample, plant.now)["load"] != "EMPTY"


def test_release_timeout_keeps_contact_unknown():
    plant = Plant()
    plant.support_and_request_release()
    stuck = plant.feedback()
    plant.wait(280, edit_sample=lambda f: replace(f, left=replace(f.left, xyz=stuck.left.xyz),
                                                    right=replace(f.right, xyz=stuck.right.xyz)))
    assert plant.control.pause_reason == "RELEASE_UNVERIFIED"
    assert plant.control.status(plant.sample, plant.now)["load"] != "EMPTY"


def test_log_with_missing_measurements_is_valid_json():
    plant = Plant()
    plant.step()
    sample = replace(plant.sample, left=replace(plant.sample.left, force_at=-math.inf, linear_mm_s=math.inf))
    written = StringIO()
    write_log(written, sample, plant.now, {}, plant.control.zeros())
    assert json.loads(written.getvalue())["feedback"]["left"]["force_at"] is None


def test_robot_config_requires_site_evidence(tmp_path):
    cfg = tmp_path / "site.json"
    cfg.write_text(json.dumps({"control": {"commissioned": True}}), encoding="utf-8")
    with pytest.raises(ValueError, match="evidence missing"):
        load_site(cfg)


def test_unresolved_load_blocks_process_restart(tmp_path):
    path = tmp_path / "load_pending.json"
    marker = LoadMarker(path)
    marker.check_empty()
    marker.mark()
    with pytest.raises(ValueError, match="previous load is unresolved"):
        LoadMarker(path).check_empty()
    marker.clear()
    LoadMarker(path).check_empty()
