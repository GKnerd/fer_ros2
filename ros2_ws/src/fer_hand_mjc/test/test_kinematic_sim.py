"""KinematicSim: the hand scene without MuJoCo, and its equivalence with RealTimeSim (MuJoCo)."""
import math
import os

from fer_hand_mjc.kinematic_sim import KinematicSim
from fer_hand_mjc.motions import HandMotion
import numpy as np
import pytest

SCENE = os.path.join(os.path.dirname(__file__), '..', 'models', 'hand_scene.xml')


class Log:
    """Stand-in for a ROS logger."""

    def __init__(self):
        self.infos = []

    def info(self, msg):
        self.infos.append(msg)

    def warning(self, msg):
        self.infos.append(msg)


class Driver:
    """Places the hand like the node does: a turning sine motion, set before every step."""

    def __init__(self, motion):
        self.motion = motion
        self.sim = None
        self.mocap = 0
        self.set_at = []

    def __call__(self):
        data = self.sim.data
        self.set_at.append(data.time)
        data.mocap_pos[self.mocap] = self.motion.position(data.time, self.sim.model.opt.timestep)
        x, y, z, w = self.motion.orientation(data.time)
        data.mocap_quat[self.mocap] = [w, x, y, z]


def make(sim_class, motion):
    driver = Driver(motion)
    sim = sim_class(SCENE, driver)
    driver.sim = sim
    body, driver.mocap = sim.mocap_body('hand')
    driver()  # the node places the hand once before start()
    sim.start(False, Log())
    return sim, body, driver


def turning_sine():
    return HandMotion(motion='sine', sine_amplitude=(0.1, 0.2, 0.05), sine_frequency=0.4,
                      sine_rotation_amplitude=(0.6, -0.3, 0.4))


def test_scene_read_from_the_mjcf():
    sim = KinematicSim(SCENE, lambda: None)
    assert sim.model.opt.timestep == pytest.approx(0.002)  # hand_mjc_world.xml, via <include>
    body, mocap = sim.mocap_body('hand')
    assert sim.position(body) == pytest.approx((0.45, 0.0, 0.35))
    assert sim.orientation(body) == pytest.approx((0.0, 0.0, 0.0, 1.0))
    (kind, extent, rgba, pos, quat), = sim.shapes(body)
    assert kind == 'box'
    assert extent == pytest.approx((0.10, 0.08, 0.03))
    assert rgba == pytest.approx((0.95, 0.75, 0.6, 1.0))  # material 'skin'
    assert pos == pytest.approx((0.0, 0.0, 0.0)) and quat == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_unknown_body_refused():
    with pytest.raises(ValueError, match="no mocap body 'elbow'"):
        KinematicSim(SCENE, lambda: None).mocap_body('elbow')


def test_unsupported_orientation_refused(tmp_path):
    scene = tmp_path / 'scene.xml'
    scene.write_text('<mujoco><worldbody><body name="hand" mocap="true" euler="0 0 1">'
                     '<geom type="sphere" size="0.05"/></body></worldbody></mujoco>')
    with pytest.raises(ValueError, match='euler is not supported'):
        KinematicSim(str(scene), lambda: None)


def test_steps_on_the_timestep_and_pose_is_the_last_mocap_pose():
    sim, body, driver = make(KinematicSim, turning_sine())
    sim._step_to(0.0101)
    # 6 steps of 2 ms: placed at 0, 2, ..., 10 ms; the clock is then at 12 ms
    assert driver.set_at[1:] == pytest.approx([0.0, 0.002, 0.004, 0.006, 0.008, 0.010])
    assert sim.data.time == pytest.approx(0.012)
    assert sim.position(body) == pytest.approx(driver.motion.position(0.010, 0.002))
    x, y, z, w = sim.orientation(body)
    assert math.isclose(x * x + y * y + z * z + w * w, 1.0, rel_tol=1e-12)
    assert np.allclose(np.abs([x, y, z, w]), np.abs(driver.motion.orientation(0.010)))


def test_stall_skips_ahead_instead_of_catching_up():
    sim, body, driver = make(KinematicSim, turning_sine())
    sim._step_to(0.05)
    steps = len(driver.set_at)
    sim._step_to(5.0)  # 5 s behind: no burst of 2475 steps
    assert len(driver.set_at) == steps
    sim._step_to(0.06)  # the clock carries on from where it was
    assert len(driver.set_at) == steps + 5


def test_viewer_request_only_logged():
    sim = KinematicSim(SCENE, lambda: None)
    log = Log()
    sim.start(True, log)
    assert any('no MuJoCo viewer' in m for m in log.infos)
    sim.close()


def test_same_hand_as_mujoco():
    """With MuJoCo installed: same clock, pose and shapes as RealTimeSim over 3 s of turning."""
    pytest.importorskip('mujoco')
    from fer_hand_mjc.mjc_sim import RealTimeSim
    kin, kb, _ = make(KinematicSim, turning_sine())
    mjc, mb, _ = make(RealTimeSim, turning_sine())
    for kshape, mshape in zip(kin.shapes(kb), mjc.shapes(mb)):
        assert kshape[0] == mshape[0]
        for a, b in zip(kshape[1:], mshape[1:]):
            assert a == pytest.approx(b, abs=1e-6)
    worst_pos = worst_angle = 0.0
    for k in range(1, 301):
        t = 0.01 * k + 0.0003
        kin._step_to(t)
        mjc._step_to(t)
        assert kin.data.time == pytest.approx(mjc.data.time, abs=1e-12)
        worst_pos = max(worst_pos, np.max(np.abs(np.subtract(kin.position(kb), mjc.position(mb)))))
        dot = abs(float(np.dot(kin.orientation(kb), mjc.orientation(mb))))
        worst_angle = max(worst_angle, 2.0 * math.acos(min(1.0, dot)))
    assert worst_pos < 1e-9  # m
    assert worst_angle < 1e-6  # rad
