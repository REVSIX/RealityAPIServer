"""CPU inference and observation adapters for the pinned Go2 policies."""
import math

import numpy as np

from .policy_assets import checkpoint


PERIOD = 0.02
STUNTS = {"backflip": 10.0, "handstand_walk": 27.0}
STUNT_STAND = np.array([0., .8, -1.5, 0., .8, -1.5, 0., 1., -1.5, 0., 1., -1.5])
WALK_STAND = STUNT_STAND + np.tile([.1, 0., 0., -.1, 0., 0.], 2)
# The walking checkpoint groups joint types across legs. Stunts use leg order.
ISAAC_ORDER = np.arange(12).reshape(4, 3).T.ravel()


class Inference:
    def __init__(self, name, input_size, output_size):
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise ValueError("Install simulation/go2/policy-requirements.txt to use ONNX policies.") from exc
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(checkpoint(name)), options, providers=["CPUExecutionProvider"])
        model_input, = self.session.get_inputs()
        model_output, = self.session.get_outputs()
        if model_input.shape[1:] != [input_size] or model_output.shape[1:] != [output_size]:
            raise ValueError(f"Unexpected observation or action shape for {name}.")
        self.name, self.input_name, self.output_size = name, model_input.name, output_size

    def __call__(self, observation):
        result, = self.session.run(None, {self.input_name: np.asarray(observation, dtype=np.float32)[None, :]})
        if result.shape != (1, self.output_size) or not np.isfinite(result).all():
            raise RuntimeError(f"The {self.name} policy returned an invalid action.")
        return result[0]


class PolicySet:
    def __init__(self):
        self.walking = Inference("walking", 48, 12)
        self.backflip = Inference("backflip", 60, 12)
        self.handstand = Inference("handstand-actor", 278, 12)
        self.estimator = Inference("handstand-estimator", 275, 3)


class WalkingPolicy:
    """FERBIN12 velocity policy, using MuJoCo body-frame readings and 25/0.5 PD."""

    def __init__(self, model):
        self.model = model
        self.reset()

    def reset(self):
        self.action = np.zeros(12)
        self.command = np.zeros(3)

    def targets(self, physics, command):
        rotation = physics.data.xmat[physics.base_id].reshape(3, 3)
        linear = rotation.T @ physics.data.qvel[:3]
        angular = physics.data.qvel[3:6]
        self.command += .22 * (np.asarray(command) - self.command)
        q = physics.data.qpos[physics.joint_pos]
        qd = physics.data.qvel[physics.joint_vel]
        self.action = self.model(np.r_[linear, angular, -rotation[2], self.command,
                                       (q - WALK_STAND)[ISAAC_ORDER], qd[ISAAC_ORDER], self.action])
        target = WALK_STAND.copy()
        target[ISAAC_ORDER] += .25 * self.action
        return target


class BackflipPolicy:
    """Phase-conditioned actor from Robot-Nav, following Syswonder's MuJoCo adapter."""

    def __init__(self, model):
        self.model = model
        self.action = np.zeros(12)
        self.previous = np.zeros(12)
        self.filtered = np.zeros(12)

    def update(self, elapsed, angular, gravity, q, qd):
        phase = math.pi * min(elapsed / 2., 1.) / np.array([1., 2., 4.])
        features = np.column_stack((np.sin(phase), np.cos(phase))).ravel()
        obs = np.r_[angular * .25, gravity, q - STUNT_STAND, qd * .05,
                    self.action, self.previous, features]
        self.previous = self.action
        self.action = np.clip(self.model(np.clip(obs, -100., 100.)), -100., 100.)

    def targets(self, dt):
        slew = 27. * dt
        self.filtered += np.clip(self.previous - self.filtered, -slew, slew)
        return STUNT_STAND + .5 * self.filtered

    @staticmethod
    def torque_limit(torque, velocity):
        return np.where(velocity * torque > 0., 20.2, 23.4) * np.clip((30. - np.abs(velocity)) / 16.5, 0., 1.)


class HandstandPolicy:
    """Sang-SC actor and estimator with four samples of proprioceptive history."""

    def __init__(self, actor, estimator):
        self.actor, self.estimator = actor, estimator
        self.action = np.zeros(12)
        self.history = np.zeros((4, 55))
        self.first = True

    def update(self, elapsed, angular, gravity, q, qd):
        handstand = 3. <= elapsed < 20.
        speed = .20 if 9. < elapsed < 16. else 0.
        period = .4 if handstand else .5
        offsets = np.array([0., .5, 0. if handstand else .5, 0.])
        phase = math.tau * (elapsed / period + offsets)
        obs = np.r_[angular * .25, gravity, speed * 2., 0., 0., q - STUNT_STAND, qd * .05, self.action,
                    np.sin(phase), np.cos(phase), not handstand, handstand]
        context = np.r_[obs, self.history.ravel()]
        if self.first:
            self.history[:] = obs
            self.first = False
        else:
            self.history[1:] = self.history[:-1].copy()
            self.history[0] = obs
        self.action = self.actor(np.r_[context, self.estimator(context)])

    def targets(self):
        return STUNT_STAND + .25 * self.action
