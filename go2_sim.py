"""ROS 2 transport for the local Go2 kinematic simulation."""
import asyncio
import json
import math
import os
from collections import deque
from pathlib import Path
from time import monotonic

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Bool

HOME = (1.0, 14.0)
TICK = 0.05
STALENESS = 0.6
ARRIVAL = 0.32
LAYOUT = json.loads((Path(__file__).parent / "assets/blockout.json").read_text(encoding="utf-8"))


def inside(x, y, polygon):
    crossings = 0
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        if (ay > y) != (by > y) and x < ax + (bx - ax) * (y - ay) / (by - ay):
            crossings += 1
    return crossings % 2 == 1


def clear(x, y):
    # The floor model uses ROS x/y corresponding to the dashboard's x/z.
    for dx, dy in ((0, 0), (-0.18, 0), (0.18, 0), (0, -0.18), (0, 0.18)):
        point = x + dx, y + dy
        if not inside(*point, LAYOUT["room"]) or any(
            inside(*point, item["polygon"]) for item in LAYOUT["obstacles"]
        ):
            return False
    return True


def boundary_points():
    for polygon in [LAYOUT["room"], *(item["polygon"] for item in LAYOUT["obstacles"])]:
        for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
            steps = max(1, math.ceil(math.hypot(bx - ax, by - ay) / 0.12))
            for i in range(steps):
                yield (ax + (bx - ax) * i / steps, ay + (by - ay) * i / steps, 0.45)


class Bridge(Node):
    def __init__(self, planner, physics=False):
        super().__init__("reality_go2_bridge")
        self.planner = planner
        self.physics = physics
        self.waypoints = self.create_publisher(PointStamped, "/way_point", 5)
        self.enabled = self.create_publisher(Bool, "/reality_go2/enabled", 5)
        self.create_subscription(Odometry, "/state_estimation", self.on_pose, 5)
        self.create_subscription(TwistStamped, "/reality_go2/applied_command", self.on_command, 5)
        self.pose = None
        self.pose_time = None
        self.commanded = 0.0
        self.goal = None
        self.status = "waiting for pose"
        self.trail = []
        self.arrival_at = None

    def on_pose(self, message):
        position = message.pose.pose.position
        rotation = message.pose.pose.orientation
        yaw = 2 * math.atan2(rotation.z, rotation.w)
        speed = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        self.pose_time = monotonic()
        self.pose = {"x": position.x, "y": position.y, "yaw": yaw, "speed": speed}
        if not self.trail or math.dist(self.trail[-1], (position.x, position.y)) >= 0.04:
            self.trail.append([position.x, position.y])
            del self.trail[:-300]
        if self.goal and self.status == "moving" and self.distance() <= ARRIVAL:
            if self.physics:
                self.halt("settling")
                self.arrival_at = monotonic()
            else:
                self.halt("arrived")
        elif self.status == "settling" and monotonic() - self.arrival_at > 0.5 and speed < 0.09:
            self.halt("arrived")
        elif self.status == "waiting for pose":
            self.status = "ready"

    def on_command(self, message):
        self.commanded = math.hypot(message.twist.linear.x, message.twist.linear.y)

    def distance(self):
        return math.hypot(self.pose["x"] - self.goal[0], self.pose["y"] - self.goal[1])

    def snapshot(self):
        age = None if self.pose_time is None else monotonic() - self.pose_time
        if age is not None and age > STALENESS and self.status == "moving":
            self.halt("stale pose")
        return {"mode": "planner" if self.planner else "direct", "status": self.status,
                "pose": self.pose, "pose_age_s": age, "stale": age is None or age > STALENESS,
                "goal": self.goal, "trail": self.trail,
                "distance_m": self.distance() if self.goal and self.pose else None,
                "commanded_mps": self.commanded}

    def halt(self, status):
        self.enabled.publish(Bool(data=False))
        self.status = status

    def send(self, x, y):
        if self.snapshot()["stale"]:
            raise ValueError("Wait for a fresh simulated pose.")
        if not self.waypoints.get_subscription_count():
            raise ValueError("Waiting for the ROS 2 waypoint subscriber.")
        validate_goal(x, y)
        self.goal = x, y
        self.status = "moving"
        message = PointStamped()
        message.header = Header(stamp=self.get_clock().now().to_msg(), frame_id="map")
        message.point.x = float(x)
        message.point.y = float(y)
        self.waypoints.publish(message)
        self.enabled.publish(Bool(data=True))
        if self.distance() <= ARRIVAL:
            self.halt("arrived")


class Simulator(Node):
    def __init__(self, planner, scan_period=0.2):
        super().__init__("reality_go2_simulator")
        self.planner = planner
        self.x, self.y = HOME
        self.yaw = 0.0
        self.goal = None
        self.enabled = False
        self.pose_enabled = True
        self.command = (0., 0., 0.)
        self.command_time = 0.0
        self.odometry = self.create_publisher(Odometry, "/state_estimation", 5)
        self.terrain = self.create_publisher(PointCloud2, "/terrain_map", 5)
        self.scan = self.create_publisher(PointCloud2, "/registered_scan", 5)
        self.applied = self.create_publisher(TwistStamped, "/reality_go2/applied_command", 5)
        self.create_subscription(PointStamped, "/way_point", self.on_goal, 5)
        self.create_subscription(Bool, "/reality_go2/enabled", self.on_enabled, 5)
        self.create_subscription(TwistStamped, "/cmd_vel", self.on_twist, 5)
        self.create_timer(TICK, self.step)
        self.create_timer(scan_period, self.publish_cloud)
        self.outline = list(boundary_points())

    def on_goal(self, message):
        self.goal = message.point.x, message.point.y

    def on_enabled(self, message):
        self.enabled = message.data

    def on_twist(self, message):
        linear, angular = message.twist.linear, message.twist.angular
        values = (linear.x, linear.y, angular.z)
        if all(math.isfinite(value) for value in values):
            self.command = tuple(max(-limit, min(limit, value)) for limit, value in zip((0.6, 0.6, 1.4), values))
            self.command_time = monotonic()

    def velocity(self):
        if not self.enabled or not self.pose_enabled or not self.goal:
            return 0., 0., 0.
        if self.planner:
            return self.command if monotonic() - self.command_time < STALENESS else (0., 0., 0.)
        dx, dy = self.goal[0] - self.x, self.goal[1] - self.y
        distance = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) - self.yaw
        error = math.atan2(math.sin(heading), math.cos(heading))
        return min(0.65, distance) * max(0.0, math.cos(error)), 0., max(-1.4, min(1.4, 2 * error))

    def step(self):
        forward, sideways, turn = self.velocity()
        self.yaw = math.remainder(self.yaw + turn * TICK, 2 * math.pi)
        dx = (math.cos(self.yaw) * forward - math.sin(self.yaw) * sideways) * TICK
        dy = (math.sin(self.yaw) * forward + math.cos(self.yaw) * sideways) * TICK
        moving = (dx or dy) and clear(self.x + dx, self.y + dy)
        if moving:
            self.x += dx
            self.y += dy
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="map")
        applied = TwistStamped(header=header)
        applied.twist.linear.x, applied.twist.linear.y = forward, sideways
        applied.twist.angular.z = turn
        self.applied.publish(applied)
        if self.pose_enabled:
            pose = Odometry(header=header, child_frame_id="vehicle")
            pose.pose.pose.position.x, pose.pose.pose.position.y = self.x, self.y
            pose.pose.pose.orientation.z = math.sin(self.yaw / 2)
            pose.pose.pose.orientation.w = math.cos(self.yaw / 2)
            if moving:
                pose.twist.twist.linear.x, pose.twist.twist.linear.y = forward, sideways
            pose.twist.twist.angular.z = turn
            self.odometry.publish(pose)

    def publish_cloud(self):
        if not self.planner or not self.pose_enabled:
            return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="map")
        points = [p for p in self.outline if math.dist((self.x, self.y), p[:2]) < 4.0]
        self.scan.publish(create_cloud_xyz32(header, points))
        from sensor_msgs.msg import PointField
        from sensor_msgs_py.point_cloud2 import create_cloud
        fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", "intensity"))]
        self.terrain.publish(create_cloud(header, fields, [(*point, 0.45) for point in points]))


def validate_goal(x, y):
    if any(isinstance(value, bool) or not isinstance(value, (int, float))
           or not math.isfinite(value) for value in (x, y)):
        raise ValueError("Choose a finite map coordinate.")
    if not clear(x, y):
        raise ValueError("Choose clear floor inside the lab.")


class PhysicsSimulator(Simulator):
    """Publish estimated ROS state and apply planner twists to the virtual robot."""

    def __init__(self, planner, preset, terrain, noise, dropout, latency, adaptive, tracker, policy):
        from sensor_msgs.msg import Imu, JointState
        from simulation.go2.drive import approach
        from simulation.go2.localization import ScanEstimator
        from simulation.go2.physics import Go2Physics, JOINT_NAMES, PRESET_SENSOR_RATE

        self.physics = Go2Physics(HOME, preset=preset, terrain=terrain, adaptive=adaptive, policy=policy)
        self.estimator = ScanEstimator(HOME, noise=noise, dropout=dropout, latency=latency, tracker=tracker)
        self.lidar_enabled = True
        self.actions = self.physics.available_actions()
        self.approach = approach
        self.IMU, self.JointState, self.joint_names = Imu, JointState, JOINT_NAMES
        self.action = None
        self.action_start = None
        self.action_motion = None
        self.last_action = None
        self.failed_action = None
        self.last_physics = None
        self.previous_z_speed = 0.
        self.previous_xy = HOME
        self.previous_yaw = 0.
        super().__init__(planner, scan_period=1. / PRESET_SENSOR_RATE[self.physics.preset])
        self.ground_truth = self.create_publisher(Odometry, "/reality_go2/ground_truth", 5)
        self.imu = self.create_publisher(Imu, "/reality_go2/imu", 5)
        self.joints = self.create_publisher(JointState, "/reality_go2/joint_states", 5)

    def on_goal(self, message):
        super().on_goal(message)
        self.command_time = 0.

    def play(self, name):
        self.action, self.action_start = name, self.physics.data.time
        self.action_motion = self.physics.motion(name)
        self.last_action = None
        self.failed_action = None
        self.enabled = False

    def stop_action(self):
        self.action = None
        self.action_start = None
        self.action_motion = None

    def velocity(self):
        if self.action or self.physics.fallen:
            return 0., 0., 0.
        if not self.planner and self.goal and self.enabled and self.pose_enabled:
            return self.approach((self.x, self.y, self.yaw), self.goal)
        return super().velocity()

    def step(self):
        command = self.velocity()
        joints = None
        if self.action:
            elapsed = self.physics.data.time - self.action_start
            if self.physics.motion_finished(self.action, self.action_motion, elapsed):
                if getattr(self.action_motion, "performed", True):
                    self.last_action = self.action
                else:
                    self.failed_action = getattr(self.action_motion, "detail", "unstable support")
                self.stop_action()
            else:
                joints = self.action_motion
        self.physics.advance(TICK, command, joints)
        state = self.last_physics = self.physics.snapshot()
        x, y, z, w, qx, qy, qz = state["qpos"][:7]
        linear, angular = state["linear_mps"], state["angular_radps"]
        # Integrate a simulated relative odometry sensor. Instantaneous
        # touchdown velocities undersample the displacement at the ROS rate.
        dx, dy = x - self.previous_xy[0], y - self.previous_xy[1]
        c, s = math.cos(self.previous_yaw), math.sin(self.previous_yaw)
        odom = ((c * dx + s * dy) / TICK, (-s * dx + c * dy) / TICK)
        yaw_rate = math.remainder(state["yaw"] - self.previous_yaw, 2 * math.pi) / TICK
        self.previous_xy = (x, y)
        self.previous_yaw = state["yaw"]
        self.estimator.predict(odom, yaw_rate, TICK)
        self.x, self.y, self.yaw = self.estimator.pose.tolist()
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="map")
        applied = TwistStamped(header=header)
        applied.twist.linear.x, applied.twist.linear.y, applied.twist.angular.z = command
        self.applied.publish(applied)

        truth = Odometry(header=header, child_frame_id="ground_truth_vehicle")
        p, q = truth.pose.pose.position, truth.pose.pose.orientation
        p.x, p.y, p.z, q.w, q.x, q.y, q.z = x, y, z, w, qx, qy, qz
        truth.twist.twist.linear.x, truth.twist.twist.linear.y, truth.twist.twist.linear.z = linear
        truth.twist.twist.angular.x, truth.twist.twist.angular.y, truth.twist.twist.angular.z = angular
        self.ground_truth.publish(truth)
        if self.pose_enabled and self.estimator.last_fix and monotonic() - self.estimator.last_fix < 1.4:
            estimate = Odometry(header=header, child_frame_id="vehicle")
            estimate.pose.pose.position.x, estimate.pose.pose.position.y = self.x, self.y
            estimate.pose.pose.position.z = z
            estimate.pose.pose.orientation.z = math.sin(self.yaw / 2)
            estimate.pose.pose.orientation.w = math.cos(self.yaw / 2)
            estimate.twist.twist.linear.x, estimate.twist.twist.linear.y = self.estimator.velocity[:2].tolist()
            estimate.twist.twist.angular.z = float(self.estimator.velocity[2])
            self.odometry.publish(estimate)

        header = Header(stamp=header.stamp, frame_id="vehicle")
        imu = self.IMU(header=header)
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = w, qx, qy, qz
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = angular
        imu.linear_acceleration.z = (linear[2] - self.previous_z_speed) / TICK + 9.81
        self.previous_z_speed = linear[2]
        self.imu.publish(imu)
        self.joints.publish(self.JointState(
            header=header, name=list(self.joint_names), position=state["joints_rad"],
            velocity=state["joint_velocity_radps"], effort=state["torque_nm"],
        ))

    def publish_cloud(self):
        from sensor_msgs.msg import PointField
        from sensor_msgs_py.point_cloud2 import create_cloud

        physics = self.physics
        truth = (*physics.data.qpos[:2], self.last_physics["yaw"])
        stamp = self.get_clock().now().to_msg()
        points = physics.scan() if self.lidar_enabled else []
        scan = self.estimator.observe(points, truth, physics.data.time, stamp)
        if scan is None or not self.pose_enabled:
            return
        points, captured_at = scan
        header = Header(stamp=captured_at, frame_id="map")
        self.scan.publish(create_cloud_xyz32(header, points))
        fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", "intensity"))]
        self.terrain.publish(create_cloud(header, fields, [(*point, 0.45) for point in points]))


class Go2Simulation:
    def __init__(self, planner, *, physics=False, preset="demo", terrain="flat",
                 noise=0., dropout=0., latency=0., adaptive=True, tracker="scan", policy="trot"):
        if (not os.environ.get("ROS_DOMAIN_ID") or os.environ["ROS_DOMAIN_ID"] == "0"
                or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.environ.get("ROS_STATIC_PEERS")):
            raise RuntimeError("Set a dedicated ROS_DOMAIN_ID and localhost-only ROS discovery without static peers.")
        # The asyncio server and launcher own process-level shutdown.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.owner = None
        self.bridge = Bridge(planner, physics)
        self.simulator = (PhysicsSimulator(planner, preset, terrain, noise, dropout, latency, adaptive, tracker, policy)
                          if physics else Simulator(planner))
        self.physics = physics
        self.queue = deque()
        self.current = None
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.simulator)

    async def spin(self):
        while rclpy.ok():
            self.executor.spin_once(timeout_sec=0)
            self.bridge.snapshot()
            self.update_plan()
            await asyncio.sleep(0.005)

    def close(self):
        self.executor.shutdown()
        self.simulator.destroy_node()
        self.bridge.destroy_node()
        rclpy.try_shutdown()

    def handle(self, request):
        action = request["action"]
        if action == "go2_goal":
            x, y = HOME if request.get("home") is True else (request.get("x"), request.get("y"))
            self.start_plan([{"kind": "goal", "x": x, "y": y}])
        elif action == "go2_action":
            motion = request.get("name", request.get("sport_id"))
            if self.physics and motion in (1003, "stop", "stop_move", "StopMove"):
                self.halt("cancelled")
            else:
                self.start_plan([{"kind": "action", "name": motion}])
        elif action == "go2_plan":
            self.start_plan(request.get("steps"))
        elif action == "go2_cancel":
            self.halt("cancelled")
        elif action == "go2_pose_feed":
            enabled = request.get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("Pose feed state must be true or false.")
            self.simulator.pose_enabled = enabled
        elif action == "go2_lidar_feed" and self.physics:
            enabled = request.get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("Lidar feed state must be true or false.")
            self.simulator.lidar_enabled = enabled
        elif action == "go2_relocalize" and self.physics:
            if self.current or self.simulator.physics.fallen:
                raise ValueError("Stop the robot before testing relocalization.")
            estimator = self.simulator.estimator
            if not estimator.recover:
                estimator.pose += (0.8, -0.55, 0.26)
                estimator.last_fix = None
                estimator.recover = True
                self.bridge.pose_time = None
                self.bridge.status = "waiting for pose"
        elif action == "go2_reset" and self.physics:
            self.halt("resetting")
            self.simulator.physics.reset(HOME)
            self.simulator.previous_xy = HOME
            self.simulator.previous_yaw = 0.
            self.simulator.estimator.reset(HOME)
            self.simulator.lidar_enabled = True
            self.bridge.pose_time = None
            self.bridge.status = "waiting for pose"
            self.bridge.trail.clear()
        elif action == "go2_map" and self.physics:
            revision = request.get("revision", "0")
            if not isinstance(revision, str) or len(revision) > 20 or not revision.isascii() or not revision.isdigit():
                raise ValueError("Expected a nonnegative map revision.")
            grid = self.simulator.estimator.mapping.snapshot(int(revision))
            return {"ok": True, "map": {"revision": str(grid.revision), "reset": grid.reset,
                    "size": grid.cell_size, "cells": [[cell.x, cell.z, cell.p] for cell in grid.cells]}}
        elif action != "go2_state":
            raise ValueError("Unknown simulation action.")
        return {"ok": True, "state": self.snapshot()}

    def snapshot(self):
        result = self.bridge.snapshot()
        result.update(backend="physics" if self.physics else "kinematic", active=self.current,
                      queue=list(self.queue))
        if self.physics:
            sim = self.simulator
            estimate = sim.estimator.pose
            truth = sim.last_physics
            result.update(physics=truth, localization_score=sim.estimator.last_score,
                          localization_tracker=sim.estimator.tracker, lidar_enabled=sim.lidar_enabled,
                          recovering=sim.estimator.recover,
                          position_error_m=math.dist(truth["qpos"][:2], estimate[:2]) if truth else None,
                          heading_error_rad=math.remainder(truth["yaw"] - estimate[2], 2 * math.pi) if truth else None,
                          actions=[{"name": name, "label": item.label, "sport_id": item.sport_id}
                                   for name, item in sim.actions.items()])
        return result

    def halt(self, status):
        self.queue.clear()
        self.current = None
        if self.physics:
            self.simulator.stop_action()
        self.bridge.halt(status)

    def start_plan(self, steps):
        if not isinstance(steps, list) or not 1 <= len(steps) <= 20:
            raise ValueError("Submit a plan with 1 to 20 steps.")
        if self.bridge.snapshot()["stale"]:
            raise ValueError("Wait for a fresh simulated pose.")
        if self.physics and self.simulator.physics.fallen:
            raise ValueError("The virtual robot fell. Reset it before sending another command.")
        normalized = []
        for step in steps:
            if not isinstance(step, dict):
                raise ValueError("Each plan step must be a goal or an action.")
            if step.get("kind") == "goal":
                x, y = step.get("x"), step.get("y")
                validate_goal(x, y)
                normalized.append({"kind": "goal", "x": x, "y": y})
            elif step.get("kind") == "action" and self.physics:
                from simulation.go2.commands import resolve_action

                name = resolve_action(step.get("name"))
                if name not in self.simulator.actions:
                    raise ValueError("Enable the ONNX simulator to run this motion.")
                normalized.append({"kind": "action", "name": name})
            else:
                raise ValueError("Actions require the physics simulator.")
        if any(step["kind"] == "goal" for step in normalized) and not self.bridge.waypoints.get_subscription_count():
            raise ValueError("Waiting for the ROS 2 waypoint subscriber.")
        self.halt("starting")
        self.queue.extend(normalized)
        self.start_next()

    def start_next(self):
        self.current = self.queue.popleft() if self.queue else None
        if not self.current:
            return
        if self.current["kind"] == "goal":
            self.bridge.send(self.current["x"], self.current["y"])
        else:
            self.simulator.play(self.current["name"])
            self.bridge.status = "performing action"

    def update_plan(self):
        if self.physics and self.simulator.physics.fallen and self.bridge.status != "fallen":
            self.halt("fallen")
            return
        if not self.current:
            return
        if self.bridge.snapshot()["stale"]:
            self.halt("stale pose")
            return
        if self.current["kind"] == "goal":
            finished = self.bridge.status == "arrived"
        else:
            if self.simulator.failed_action:
                self.halt(f"action failed: {self.simulator.failed_action}")
                return
            finished = self.simulator.last_action == self.current["name"]
            if finished:
                self.bridge.status = f'{self.current["name"]} completed'
        if finished:
            try:
                self.start_next()
            except ValueError:
                self.halt("next step unavailable")
