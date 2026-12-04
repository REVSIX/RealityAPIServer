"""MuJoCo simulation of the Go2 in the Robot Room floor plan."""
import json
import math
from pathlib import Path

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
LAYOUT = ROOT / "assets" / "blockout.json"
SCENE = ROOT / ".go2-assets" / "scene.xml"
CONTROL_PERIOD = 0.02
FOOT_NAMES = ("FL", "FR", "RL", "RR")
JOINT_NAMES = tuple(f"{leg}_{joint}_joint"
                    for leg in FOOT_NAMES for joint in ("hip", "thigh", "calf"))
STANCE = np.tile([0., 0.80, -1.58], 4)
SOLVER_TIMESTEP = {"demo": 0.004, "high-fidelity": 0.002}
SCAN_RAYS = {"demo": 120, "high-fidelity": 360}
PRESET_SENSOR_RATE = {"demo": 5, "high-fidelity": 10}
TERRAIN = ("flat", "ramp")


def model_for_room(scene=SCENE, *, physical=True, preset="demo", terrain="flat"):
    spec = mujoco.MjSpec.from_file(str(scene))
    spec.option.timestep = SOLVER_TIMESTEP[preset]
    layout = json.loads(LAYOUT.read_text(encoding="utf-8"))
    polygons = [layout["room"], *(item["polygon"] for item in layout["obstacles"])]
    for polygon_index, polygon in enumerate(polygons):
        for edge, ((ax, ay), (bx, by)) in enumerate(zip(polygon, polygon[1:] + polygon[:1])):
            angle = math.atan2(by - ay, bx - ax)
            height = 0.60 if physical else 0.09
            spec.worldbody.add_geom(
                name=f"room_{polygon_index}_{edge}", type=mujoco.mjtGeom.mjGEOM_BOX,
                size=(math.hypot(bx - ax, by - ay) / 2 + 0.035, 0.035, height),
                pos=((ax + bx) / 2, (ay + by) / 2, height),
                quat=(math.cos(angle / 2), 0, 0, math.sin(angle / 2)),
                rgba=(0.25, 0.55, 0.60, 0.65), contype=int(physical), conaffinity=int(physical),
            )
    if terrain == "ramp":
        for index, (x, slope) in enumerate(((2.25, -0.044), (3.63, 0.044))):
            spec.worldbody.add_geom(
                name=f"test_ramp_{index}", type=mujoco.mjtGeom.mjGEOM_BOX, size=(0.70, 0.56, 0.045),
                pos=(x, 14., 0.012), quat=(math.cos(slope), 0., math.sin(slope), 0.),
                rgba=(0.64, 0.51, 0.30, 1.), friction=(1., 0.02, 0.01),
            )
    return spec.compile()


def leg_angles(x, y, z, hip_offset):
    """Solve the hip abduction and the equal-length thigh/calf triangle."""
    link = 0.213
    depth = math.sqrt(max(1e-6, y * y + z * z - hip_offset * hip_offset))
    hip = math.atan2(y, -z) - math.atan2(hip_offset, depth)
    distance_squared = x * x + depth * depth
    knee = -math.acos(max(-1., min(1., distance_squared / (2 * link * link) - 1.)))
    return hip, -math.atan2(x, depth) - knee / 2, knee


class TrotController:
    """Turn body velocities into alternating stance and swing foot targets."""

    def __init__(self):
        self.phase = 0.
        self.blend = 0.
        self.velocity = np.zeros(3)
        self.freq = 2.2

    def targets(self, command, roll, pitch, clearance):
        moving = math.hypot(*command[:2]) > 0.025 or abs(command[2]) > 0.04
        self.blend = max(0., min(1., self.blend + (0.12 if moving else -0.08)))
        self.velocity += 0.22 * (np.asarray(command) - self.velocity)
        if self.blend == 0.:
            self.phase = 0.
            return STANCE.copy()
        self.phase = (self.phase + self.freq * CONTROL_PERIOD) % 1.
        forward, lateral, yaw_rate = self.velocity
        targets = []
        duty = 0.57
        for index, foot in enumerate(FOOT_NAMES):
            left = foot[1] == "L"
            hip_x = 0.1934 if foot[0] == "F" else -0.1934
            hip_y = 0.142 if left else -0.142
            abduction_length = 0.0955 if left else -0.0955
            phase = (self.phase + (0.5 if index in (1, 2) else 0.)) % 1.
            if phase < duty:
                stride = 0.5 - phase / duty
                lift = 0.
            else:
                swing = (phase - duty) / (1. - duty)
                stride = -0.5 * math.cos(math.pi * swing)
                lift = math.sin(math.pi * swing)
            step_x = (forward - yaw_rate * hip_y) / self.freq * stride
            step_y = (lateral + yaw_rate * hip_x) / self.freq * stride
            level = max(-0.045, min(0.045, -0.52 * pitch * hip_x + 0.52 * roll * hip_y))
            targets.extend(leg_angles(
                self.blend * step_x,
                abduction_length + self.blend * step_y,
                -0.300 + self.blend * (clearance * lift + level),
                abduction_length,
            ))
        return np.asarray(targets)


class Go2Physics:
    """Owns joint actuation and all physics ground truth behind a body-twist interface."""

    def __init__(self, start, *, scene=SCENE, preset="demo", terrain="flat", adaptive=True):
        self.model = model_for_room(scene, preset=preset, terrain=terrain)
        self.data = mujoco.MjData(self.model)
        self.preset, self.terrain = preset, terrain
        self.controller = TrotController()
        self.adaptive = adaptive
        self.base_id = self.model.body("base").id
        self.foot_ids = [self.model.geom(name).id for name in FOOT_NAMES]
        joints = [self.model.joint(name) for name in JOINT_NAMES]
        self.joint_pos = np.array([joint.qposadr[0] for joint in joints])
        self.joint_vel = np.array([joint.dofadr[0] for joint in joints])
        motors = {joint: i for i, (joint, _) in enumerate(self.model.actuator_trnid)}
        self.motors = np.array([motors[joint.id] for joint in joints])
        self.joint_limits = np.array([joint.range for joint in joints]).T
        self.torque_limits = self.model.actuator_ctrlrange[self.motors].T
        self.target = STANCE.copy()
        self.control_at = 0.
        self.requested_time = 0.
        self.fallen = False
        self.start = start
        self.reset(start)

    def reset(self, start):
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        self.data.qpos[:2] = start
        self.data.qpos[2] = 0.30
        self.data.qpos[self.joint_pos] = STANCE
        self.data.ctrl[:] = 0.
        self.target[:] = STANCE
        self.controller = TrotController()
        self.control_at = 0.
        self.requested_time = 0.
        self.fallen = False
        mujoco.mj_forward(self.model, self.data)

    def body_velocity(self):
        velocity = np.empty(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.base_id, velocity, 1)
        return velocity[3:], velocity[:3]

    def advance(self, seconds, command, pose_targets=None):
        # Target elapsed simulation time rather than rounding every ROS tick.
        self.requested_time += seconds
        while self.data.time + self.model.opt.timestep / 2 < self.requested_time:
            data = self.data
            if not self.fallen and (data.qpos[2] < 0.13 or data.xmat[self.base_id, 8] < 0.55):
                self.fallen = True
            if self.fallen:
                self.target = data.qpos[self.joint_pos].copy()
            elif pose_targets is not None:
                self.target = pose_targets(data.time)
            elif data.time + 1e-9 >= self.control_at:
                rotation = data.xmat[self.base_id].reshape(3, 3)
                roll = math.atan2(rotation[2, 1], rotation[2, 2])
                pitch = math.asin(float(np.clip(-rotation[2, 0], -1, 1)))
                clearance = self.swing_clearance(command)
                self.target = self.controller.targets(command, roll, pitch, clearance)
                self.control_at = data.time + CONTROL_PERIOD
            np.clip(self.target, *self.joint_limits, out=self.target)
            torques = (125. * (self.target - data.qpos[self.joint_pos])
                       - 3.0 * data.qvel[self.joint_vel])
            data.ctrl[self.motors] = np.clip(torques, *self.torque_limits)
            mujoco.mj_step(self.model, data)

    def swing_clearance(self, command):
        if not self.adaptive or abs(command[0]) < 0.08:
            return 0.055
        data = self.data
        forward = data.xmat[self.base_id].reshape(3, 3)[:2, 0]
        group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        geom = np.empty(1, dtype=np.int32)
        origin = np.array([*data.qpos[:2], 0.8])
        ahead = origin.copy()
        ahead[:2] += math.copysign(0.43, command[0]) * forward
        direction = np.array([0., 0., -1.])
        near, far = (mujoco.mj_ray(self.model, data, point, direction, group, 1, -1, geom)
                     for point in (origin, ahead))
        rise = max(0., min(0.06, near - far)) if near >= 0. and far >= 0. else 0.
        return 0.055 + rise

    def feet_on_ground(self):
        touched = {int(geom) for contact in self.data.contact for geom in contact.geom}
        return [foot in touched for foot in self.foot_ids]

    def foot_slip(self):
        speeds = []
        for foot, contact in zip(self.foot_ids, self.feet_on_ground()):
            if contact:
                velocity = np.empty(6)
                mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_GEOM,
                                         foot, velocity, 0)
                speeds.append(float(np.linalg.norm(velocity[3:5])))
        return max(speeds, default=0.0)

    def snapshot(self):
        rotation = self.data.xmat[self.base_id].reshape(3, 3)
        linear, angular = self.body_velocity()
        return {
            "time_s": self.data.time, "qpos": self.data.qpos.tolist(),
            "linear_mps": linear.tolist(), "angular_radps": angular.tolist(),
            "targets_rad": self.target.tolist(), "joints_rad": self.data.qpos[self.joint_pos].tolist(),
            "joint_velocity_radps": self.data.qvel[self.joint_vel].tolist(),
            "torque_nm": self.data.ctrl[self.motors].tolist(), "contacts": self.feet_on_ground(),
            "slip_mps": self.foot_slip(), "roll_rad": math.atan2(rotation[2, 1], rotation[2, 2]),
            "pitch_rad": math.asin(float(np.clip(-rotation[2, 0], -1, 1))),
            "yaw": math.atan2(rotation[1, 0], rotation[0, 0]), "fallen": self.fallen,
            "preset": self.preset, "terrain": self.terrain,
        }

    def scan(self):
        """Horizontal lidar rays in room coordinates, excluding the robot's geoms."""
        position = self.data.qpos[:3].copy()
        position[2] = max(0.20, position[2] + 0.04)
        group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        hits = []
        geom = np.empty(1, dtype=np.int32)
        yaw = math.atan2(self.data.xmat[self.base_id, 3], self.data.xmat[self.base_id, 0])
        for angle in np.linspace(yaw, yaw + 2 * math.pi, SCAN_RAYS[self.preset], endpoint=False):
            direction = np.array([math.cos(angle), math.sin(angle), 0.])
            distance = mujoco.mj_ray(self.model, self.data, position, direction, group, 1, -1, geom)
            if 0.08 < distance < 8.0:
                hits.append(tuple(position + direction * distance))
        return hits
