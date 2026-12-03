"""ROS 2 transport for the local Go2 kinematic simulation."""
import asyncio
import json
import math
import os
from pathlib import Path
from time import monotonic

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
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
    def __init__(self, planner):
        super().__init__("reality_go2_bridge")
        self.planner = planner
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
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(value) for value in (x, y)):
            raise ValueError("Choose a finite map coordinate.")
        if not clear(x, y):
            raise ValueError("Choose clear floor inside the lab.")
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
    def __init__(self, planner):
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
        self.create_timer(0.2, self.publish_cloud)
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


class Go2Simulation:
    def __init__(self, planner):
        if (not os.environ.get("ROS_DOMAIN_ID") or os.environ["ROS_DOMAIN_ID"] == "0"
                or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.environ.get("ROS_STATIC_PEERS")):
            raise RuntimeError("Set a dedicated ROS_DOMAIN_ID and localhost-only ROS discovery without static peers.")
        rclpy.init()
        self.owner = None
        self.bridge = Bridge(planner)
        self.simulator = Simulator(planner)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.simulator)

    async def spin(self):
        while rclpy.ok():
            self.executor.spin_once(timeout_sec=0)
            self.bridge.snapshot()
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
            self.bridge.send(x, y)
        elif action == "go2_cancel":
            self.bridge.halt("cancelled")
        elif action == "go2_pose_feed":
            enabled = request.get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("Pose feed state must be true or false.")
            self.simulator.pose_enabled = enabled
        elif action != "go2_state":
            raise ValueError("Unknown simulation action.")
        return {"ok": True, "state": self.bridge.snapshot()}
