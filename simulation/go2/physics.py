"""MuJoCo simulation of the Go2 in the Robot Room floor plan."""
import json
import math
from collections import deque
from pathlib import Path

import mujoco
import numpy as np

from .commands import ACTIONS, action_targets
from .policies import BackflipPolicy, HandstandPolicy, PolicySet, STUNTS, STUNT_STAND, WalkingPolicy


ROOT = Path(__file__).resolve().parents[2]
LAYOUT = ROOT / "assets" / "blockout.json"
SCENE = ROOT / ".go2-assets" / "scene.xml"
CONTROL_PERIOD = 0.02
TROT_HZ = 2.2
FOOT_NAMES = ("FL", "FR", "RL", "RR")
JOINT_NAMES = tuple(f"{leg}_{joint}_joint"
                    for leg in FOOT_NAMES for joint in ("hip", "thigh", "calf"))
STANCE = np.tile([0., 0.80, -1.58], 4)
SOLVER_TIMESTEP = {"demo": 0.004, "high-fidelity": 0.002}
SCAN_RAYS = {"demo": 120, "high-fidelity": 360}
PRESET_SENSOR_RATE = {"demo": 5, "high-fidelity": 10}
TERRAIN = ("flat", "ramp")


def model_for_room(scene=SCENE, *, physical=True, preset="demo", terrain="flat", policy="trot"):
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
    model = spec.compile()
    if policy == "onnx":
        if model.nq != 19 or model.nu != 12:
            raise ValueError("These weights expect the 12-motor bare Go2 model.")
        # One fixed plant for walking and both stunts. The original Menagerie
        # damping absorbs too much of the backflip's takeoff impulse.
        for joint in JOINT_NAMES:
            model.dof_damping[model.joint(joint).dofadr[0]] = .6
        for foot in FOOT_NAMES:
            model.geom(foot).friction[0] = .4
        model.geom("floor").friction[:] = (1.2, .01, .001)
    return model


def leg_angles(x, y, z, hip_offset):
    """Solve the hip abduction and the equal-length thigh/calf triangle."""
    link = 0.213
    depth = math.sqrt(max(1e-6, y * y + z * z - hip_offset * hip_offset))
    hip = math.atan2(y, -z) - math.atan2(hip_offset, depth)
    distance_squared = x * x + depth * depth
    knee = -math.acos(max(-1., min(1., distance_squared / (2 * link * link) - 1.)))
    return hip, -math.atan2(x, depth) - knee / 2, knee


def ease(progress):
    t = max(0., min(1., progress))
    return t * t * (3. - 2. * t)


class SupportedGesture:
    """Move the base over planted feet before lifting a paw."""

    def __init__(self, physics, name):
        self.physics = physics
        self.name = name
        self.started = physics.data.time
        self.duration = ACTIONS[name].duration
        self.paw = {"wave": 0, "heart": 1}.get(name)
        self.anchors = None
        self.shift = np.zeros(3)
        self.support = [i for i in range(4) if i != self.paw]
        self.lift_allowed = True
        self.performed = False
        self.initial_target = physics.target.copy()

    def __call__(self, now):
        physics = self.physics
        progress = (now - self.started) / self.duration
        intro = 0.10
        if self.anchors is None:
            if progress < intro or not all(physics.feet_on_ground()):
                fraction = ease(progress / intro)
                return self.initial_target + fraction * (STANCE - self.initial_target)
            if progress > 0.20:
                return STANCE.copy()
            self.anchors = physics.data.geom_xpos[physics.foot_ids].copy()
            self.base = physics.data.qpos[:3].copy()
            rotation = physics.data.xmat[physics.base_id].reshape(3, 3)
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            self.rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
            if self.paw is not None:
                centroid = self.anchors[self.support, :2].mean(axis=0)
                self.shift[:2] = centroid - physics.data.subtree_com[physics.base_id, :2]
                self.shift[2] = -0.015
            else:
                self.shift[2] = -0.035

        shift = ease((progress - intro) / 0.23) * (1. - ease((progress - 0.81) / 0.19))
        origin = self.base + shift * self.shift
        feet = (self.anchors - origin) @ self.rotation
        if self.paw is not None:
            if progress < 0.40:
                self.lift_allowed = self.support_loaded()
            if self.lift_allowed:
                lift = ease((progress - 0.39) / 0.12) * (1. - ease((progress - 0.68) / 0.11))
                self.performed |= lift > 0.8
                sweep = max(0., min(1., (progress - 0.48) / 0.20))
                feet[self.paw, 2] += 0.064 * lift
                if self.name == "wave":
                    feet[self.paw, 1] += 0.043 * lift * math.sin(4 * math.pi * sweep)
                else:
                    feet[self.paw, 0] += 0.036 * lift
                    feet[self.paw, 1] += 0.045 * lift
        else:
            self.performed |= shift > 0.8

        angles = np.array([leg_angles(*foot, offset)
                           for foot, offset in zip(feet - physics.hip_mounts, physics.hip_offsets)]).ravel()
        # Join the anchored stance to the regular standing controller at both ends.
        mix = ease((progress - intro) / 0.19) * (1. - ease((progress - 0.89) / 0.11))
        return STANCE + mix * (angles - STANCE)

    def support_loaded(self):
        contacts = self.physics.feet_on_ground()
        if not all(contacts[index] for index in self.support):
            return False
        feet = self.anchors[self.support, :2]
        edges = np.roll(feet, -1, axis=0) - feet
        relative = self.physics.data.subtree_com[self.physics.base_id, :2] - feet
        sides = (edges[:, 0] * relative[:, 1] - edges[:, 1] * relative[:, 0])
        distances = sides / np.linalg.norm(edges, axis=1)
        return bool((distances >= 0.008).all() or (distances <= -0.008).all())


class TrotController:
    """Turn body velocities into alternating stance and swing foot targets."""

    def __init__(self):
        self.phase = 0.
        self.blend = 0.
        self.velocity = np.zeros(3)
        self.flight = np.zeros(4, dtype=bool)
        self.unloaded = np.zeros(4, dtype=bool)
        self.landings = [None] * 4
        self.offsets = np.zeros((4, 2))
        self.touchdowns = 0

    def targets(self, command, roll, pitch, clearance, contacts):
        moving = math.hypot(*command[:2]) > 0.025 or abs(command[2]) > 0.04
        self.blend = max(0., min(1., self.blend + (0.12 if moving else -0.08)))
        self.velocity += 0.22 * (np.asarray(command) - self.velocity)
        if self.blend == 0.:
            self.phase = 0.
            self.flight[:] = False
            self.landings = [None] * 4
            self.offsets[:] = 0.
            return STANCE.copy()
        self.phase = (self.phase + TROT_HZ * CONTROL_PERIOD) % 1.
        forward, lateral, yaw_rate = self.velocity
        targets = []
        duty = 0.57
        for index, foot in enumerate(FOOT_NAMES):
            left = foot[1] == "L"
            hip_x = 0.1934 if foot[0] == "F" else -0.1934
            hip_y = 0.142 if left else -0.142
            abduction_length = 0.0955 if left else -0.0955
            phase = (self.phase + (0.5 if index in (1, 2) else 0.)) % 1.
            stride, lift = self.step_target(index, phase, duty, contacts[index])
            step_x = (forward - yaw_rate * hip_y) / TROT_HZ * stride
            step_y = (lateral + yaw_rate * hip_x) / TROT_HZ * stride
            level = max(-0.045, min(0.045, -0.52 * pitch * hip_x + 0.52 * roll * hip_y))
            targets.extend(leg_angles(
                self.blend * step_x,
                abduction_length + self.blend * step_y,
                -0.300 + self.blend * (clearance * lift + level),
                abduction_length,
            ))
        return np.asarray(targets)

    def step_target(self, index, phase, duty, grounded):
        landing = self.landings[index]
        sweep_rate = (1. - duty) / duty
        if phase < duty:
            if self.flight[index] and landing is not None:
                touched, stride, lift = landing
                self.offsets[index] = (stride - sweep_rate * (1. - touched) - 0.5, lift)
            self.flight[index] = False
            stance = phase / duty
            x_offset, lift = self.offsets[index] * (1. - ease(stance / 0.45))
            return 0.5 - stance + x_offset, lift

        if not self.flight[index]:
            self.flight[index] = True
            self.unloaded[index] = False
            self.landings[index] = landing = None
            self.offsets[index] = 0.
        if not grounded:
            self.unloaded[index] = True

        swing = (phase - duty) / (1. - duty)
        stride = -0.5 * math.cos(math.pi * swing)
        lift = math.sin(math.pi * swing) ** 2
        if landing is None and self.unloaded[index] and grounded and swing >= 0.55:
            self.landings[index] = landing = (swing, stride, lift)
            self.touchdowns += 1
        if landing is not None:
            touched, stride, lift = landing
            stride -= sweep_rate * (swing - touched)
        return stride, lift


class LearnedManeuver:
    """Own the motors from settled stance through a stunt and verified recovery."""

    def __init__(self, physics, name):
        self.physics, self.name = physics, name
        self.backflip = name == "backflip"
        policies = physics.policies
        self.actor = (BackflipPolicy(policies.backflip) if self.backflip else
                      HandstandPolicy(policies.handstand, policies.estimator))
        self.created = physics.data.time
        self.settled = self.started = self.recovery = self.walk_start = None
        self.done = self.performed = False
        self.airborne = self.rotation = self.inverted = self.travel = 0.
        self.detail = "waiting for stable stance"

    def targets(self, now):
        robot = self.physics
        data = robot.data
        dt = robot.model.opt.timestep
        orientation = data.xmat[robot.base_id].reshape(3, 3)
        linear, angular = data.qvel[:3], data.qvel[3:6]
        q = data.qpos[robot.joint_pos]
        qd = data.qvel[robot.joint_vel]
        contacts = robot.feet_on_ground()
        planted = all(contacts) and orientation[2, 2] > .90 and np.linalg.norm(linear) < .08
        settled = planted and np.linalg.norm(angular) < .15 and max(abs(qd)) < .35
        if self.started is None:
            self.settled = (now if self.settled is None else self.settled) if settled else None
            if self.settled is not None and now - self.settled >= .3:
                if robot.stunt_clear(self.backflip):
                    self.started = now
                    self.infer_at = now + (2. if self.backflip else 0.)
                    self.detail = "executing"
                else:
                    self.done, self.detail = True, "needs clear flat floor"
            elif now - self.created > 2.5:
                self.done, self.detail = True, "could not settle on four feet"
            return STANCE, 125., 3.

        elapsed = now - self.started
        if self.recovery is None and robot.stunt_collision():
            self.recover(now, q, "collision during stunt")
        if self.recovery is None and elapsed >= STUNTS[self.name]:
            self.recover(now, q)
        if self.recovery is not None:
            fraction = ease((now - self.recovery) / 1.)
            if now - self.recovery >= 1.5 and settled:
                self.done = True
                self.performed = self.detail == "recovering" and (
                    abs(self.rotation) > 5.8 and self.airborne > .05 if self.backflip else
                    self.inverted > 4. and self.travel > .4)
                if self.detail == "recovering" and not self.performed:
                    self.detail = "stunt did not meet motion criteria"
            elif now - self.recovery >= 4.:
                self.done, self.detail = True, "could not recover to four feet"
            return self.recovery_pose + fraction * (STANCE - self.recovery_pose), 55., 2.

        self.rotation += angular[1] * dt
        if not any(contacts) and data.qpos[2] > .36:
            self.airborne += dt
        if not self.backflip and -orientation[2, 0] > .90 and min(data.geom_xpos[robot.foot_ids[2:], 2]) > .4:
            self.inverted += dt
            if 9. <= elapsed < 16.:
                if self.walk_start is None:
                    self.walk_start = data.qpos[:2].copy()
                self.travel = math.dist(self.walk_start, data.qpos[:2])
        if now + 1e-9 >= self.infer_at:
            phase = elapsed - (2. if self.backflip else 0.)
            self.actor.update(phase, angular, -orientation[2], q, qd)
            self.infer_at += CONTROL_PERIOD
        if self.backflip:
            return self.actor.targets(dt), 40., 1.
        return self.actor.targets(), 30., .75

    def recover(self, now, pose, reason="recovering"):
        self.recovery, self.recovery_pose, self.detail = now, pose.copy(), reason

    def snapshot(self):
        return {"name": self.name, "detail": self.detail, "done": self.done, "performed": self.performed,
                "rotation_rad": self.rotation, "airborne_s": self.airborne,
                "handstand_s": self.inverted, "handstand_travel_m": self.travel}


class Go2Physics:
    """Owns joint actuation and all physics ground truth behind a body-twist interface."""

    def __init__(self, start, *, scene=SCENE, preset="demo", terrain="flat", adaptive=True, policy="trot"):
        preset = "high-fidelity" if policy == "onnx" else preset
        self.model = model_for_room(scene, preset=preset, terrain=terrain, policy=policy)
        self.data = mujoco.MjData(self.model)
        self.preset, self.terrain = preset, terrain
        self.policies = PolicySet() if policy == "onnx" else None
        self.walking = WalkingPolicy(self.policies.walking) if self.policies else None
        self.adaptive = adaptive
        self.base_id = self.model.body("base").id
        self.foot_ids = [self.model.geom(name).id for name in FOOT_NAMES]
        self.foot_set = set(self.foot_ids)
        self.hip_mounts = np.array([self.model.body(f"{name}_hip").pos for name in FOOT_NAMES])
        self.hip_offsets = [float(self.model.body(f"{name}_thigh").pos[1]) for name in FOOT_NAMES]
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
        self.pose_active = False
        self.resume_at = None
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
        if self.walking:
            self.walking.reset()
        self.control_at = 0.
        self.requested_time = 0.
        self.pose_active = False
        self.resume_at = None
        self.travel = deque([(self.data.time, *start)])
        self.last_maneuver = None
        self.fallen = False
        mujoco.mj_forward(self.model, self.data)

    def body_velocity(self):
        velocity = np.empty(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.base_id, velocity, 1)
        return velocity[3:], velocity[:3]

    def motion(self, name):
        if name in STUNTS:
            if self.policies is None:
                raise ValueError("Enable the ONNX simulator to run this motion.")
            self.last_maneuver = LearnedManeuver(self, name)
            return self.last_maneuver
        if name in ("wave", "heart", "pose"):
            return SupportedGesture(self, name)
        started = self.data.time
        return lambda timestamp: action_targets(name, timestamp - started, STANCE)

    def available_actions(self):
        return {name: action for name, action in ACTIONS.items() if name not in STUNTS or self.policies}

    @staticmethod
    def motion_finished(name, motion, elapsed):
        return motion.done if isinstance(motion, LearnedManeuver) else elapsed >= ACTIONS[name].duration

    def stunt_clear(self, backflip):
        if self.terrain != "flat":
            return False
        data = self.data
        origin = np.array([*data.qpos[:2], .20])
        yaw = math.atan2(data.xmat[self.base_id, 3], data.xmat[self.base_id, 0])
        group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        geom = np.empty(1, dtype=np.int32)
        for angle in np.arange(16) * math.tau / 16:
            radius = .70
            if not backflip and math.cos(angle) > .9:
                radius = 2.2
            direction = np.array([math.cos(yaw + angle), math.sin(yaw + angle), 0.])
            distance = mujoco.mj_ray(self.model, data, origin, direction, group, 1, -1, geom)
            if 0 <= distance < radius:
                return False
        return True

    def stunt_collision(self):
        for contact in self.data.contact:
            a, b = contact.geom
            for terrain, robot in ((a, b), (b, a)):
                if self.model.geom_bodyid[terrain] == 0 and self.model.geom_bodyid[robot] != 0:
                    if robot not in self.foot_set or self.model.geom(terrain).name.startswith("room_"):
                        return True
        return False

    def advance(self, seconds, command, pose_targets=None):
        stunt = pose_targets if isinstance(pose_targets, LearnedManeuver) else None
        if pose_targets is None and self.pose_active:
            self.resume_at = self.data.time
            self.resume_target = self.target.copy()
            if self.walking:
                self.walking.reset()
            if self.last_maneuver and not self.last_maneuver.done:
                self.last_maneuver.done, self.last_maneuver.detail = True, "cancelled"
        self.pose_active = pose_targets is not None
        # Target elapsed simulation time rather than rounding every ROS tick.
        self.requested_time += seconds
        while self.data.time + self.model.opt.timestep / 2 < self.requested_time:
            data = self.data
            executing = stunt is not None and stunt.started is not None and not stunt.done
            if not self.fallen and not executing and (data.qpos[2] < 0.13 or data.xmat[self.base_id, 8] < 0.55):
                self.fallen = True
            kp, kd = 125., 3.
            limit = self.torque_limits
            if self.fallen:
                self.target = data.qpos[self.joint_pos].copy()
            elif stunt is not None:
                self.target, kp, kd = stunt.targets(data.time)
            elif pose_targets is not None:
                self.target = pose_targets(data.time)
            elif data.time + 1e-9 >= self.control_at:
                rotation = data.xmat[self.base_id].reshape(3, 3)
                roll = math.atan2(rotation[2, 1], rotation[2, 2])
                pitch = math.asin(float(np.clip(-rotation[2, 0], -1, 1)))
                if self.walking:
                    self.target = self.walking.targets(self, command)
                else:
                    clearance = self.swing_clearance(command)
                    self.target = self.controller.targets(command, roll, pitch, clearance, self.feet_on_ground())
                if self.resume_at is not None:
                    fraction = ease((data.time - self.resume_at) / 0.20)
                    self.target = self.resume_target + fraction * (self.target - self.resume_target)
                    if fraction == 1.:
                        self.resume_at = None
                self.control_at = data.time + CONTROL_PERIOD
            if self.walking and pose_targets is None and not self.fallen:
                kp, kd = 25., .5
            if stunt is None and (not self.walking or pose_targets is not None):
                self.target = np.clip(self.target, *self.joint_limits)
            qd = data.qvel[self.joint_vel]
            torques = kp * (self.target - data.qpos[self.joint_pos]) - kd * qd
            if executing and stunt.backflip and stunt.recovery is None:
                envelope = stunt.actor.torque_limit(torques, qd)
                limit = np.maximum(limit[0], -envelope), np.minimum(limit[1], envelope)
            data.ctrl[self.motors] = np.clip(torques, *limit)
            mujoco.mj_step(self.model, data)
        now = self.data.time
        if now > self.travel[-1][0]:
            self.travel.append((now, *self.data.qpos[:2]))
            while len(self.travel) > 2 and now - self.travel[1][0] >= 1. / TROT_HZ:
                self.travel.popleft()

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
        touched = set()
        force = np.empty(6)
        for index, contact in enumerate(self.data.contact):
            # A foot touching the robot or brushing a wall is still in swing.
            if contact.efc_address < 0 or abs(contact.frame[2]) < 0.6:
                continue
            a, b = contact.geom
            for foot, support in ((a, b), (b, a)):
                if foot in self.foot_set and self.model.geom_bodyid[support] == 0:
                    mujoco.mj_contactForce(self.model, self.data, index, force)
                    if force[0] > 1.:
                        touched.add(foot)
        return [foot in touched for foot in self.foot_ids]

    def foot_slip(self, contacts):
        speeds = []
        for foot, contact in zip(self.foot_ids, contacts):
            if contact:
                velocity = np.empty(6)
                mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_GEOM,
                                         foot, velocity, 0)
                speeds.append(float(np.linalg.norm(velocity[3:5])))
        return max(speeds, default=0.0)

    def snapshot(self):
        rotation = self.data.xmat[self.base_id].reshape(3, 3)
        linear, angular = self.body_velocity()
        contacts = self.feet_on_ground()
        elapsed = self.data.time - self.travel[0][0]
        average_speed = math.dist(self.data.qpos[:2], self.travel[0][1:]) / elapsed if elapsed else 0.
        gait_speed = (math.hypot(*self.controller.velocity[:2])
                      if self.controller.blend and not self.pose_active and not self.fallen else 0.)
        if self.walking and not self.pose_active and not self.fallen:
            gait_speed = math.hypot(*self.walking.command[:2])
        return {
            "time_s": self.data.time, "qpos": self.data.qpos.tolist(),
            "linear_mps": linear.tolist(), "angular_radps": angular.tolist(),
            "targets_rad": self.target.tolist(), "joints_rad": self.data.qpos[self.joint_pos].tolist(),
            "joint_velocity_radps": self.data.qvel[self.joint_vel].tolist(),
            "torque_nm": self.data.ctrl[self.motors].tolist(), "contacts": contacts,
            "slip_mps": self.foot_slip(contacts), "touchdowns": self.controller.touchdowns,
            "stride_speed_mps": average_speed, "gait_command_mps": gait_speed,
            "policy": "onnx" if self.policies else "trot",
            "maneuver": self.last_maneuver.snapshot() if self.last_maneuver else None,
            "roll_rad": math.atan2(rotation[2, 1], rotation[2, 2]),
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
