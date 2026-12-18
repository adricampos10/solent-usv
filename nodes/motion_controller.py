"""Motion controller ROS 2 node: guidance -> control -> thrust allocation.

The node only converts messages and calls into the pure-Python gnc package:
- in:  the ground-truth pose on /wamv/pose (ENU, from VRX) and the yaw rate from
       the IMU on /wamv/sensors/imu/imu/data;
- out: thrust in newtons on /wamv/thrusters/{left,right}/thrust, the
       guidance and control state on /gnc/* for plotting in Lichtblick, and
       the planned route and the track made good as paths (/gnc/route and
       /gnc/track, ENU in the world frame) for the 3D view.

Waypoints are metres north and east of the world origin (NED, as in gnc).
They come either from the `waypoints` parameter (milestone 2), or, with
`route_topic` set, from the route planner (milestone 3) as a nav_msgs/Path in
ENU. In that mode the node keeps the thrusters at zero until a route arrives,
and again after an empty route, which is how the planner says there is no
route (R3.6). Each new route starts again from its first leg.

    PYTHONPATH=/ws python3 /ws/nodes/motion_controller.py --ros-args \
        -p waypoints:="[0.0, 0.0, 300.0, 0.0]" -p speed:=2.0
    PYTHONPATH=/ws python3 /ws/nodes/motion_controller.py --ros-args \
        -p route_topic:=/planner/route

To run a whole scenario and check its requirements: scripts/run_scenario.sh.
"""
from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from typing import Callable

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import Bool, Float64  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from gnc.allocation import allocate  # noqa: E402
from gnc.angles import angle_diff, ned_to_enu, yaw_from_quaternion, yaw_rate_enu_to_ned  # noqa: E402
from gnc.control import HeadingSpeedController, Pid  # noqa: E402
from gnc.guidance import GuidanceOutput, RouteFollower  # noqa: E402
from gnc.state import NavState, PoseVelocityEstimator  # noqa: E402


@dataclass(frozen=True)
class Step:
    """Everything one control step saw and decided, for logging and metrics."""
    state: NavState
    yaw_rate: float          # rad/s, positive to starboard
    guidance: GuidanceOutput
    surge: float             # X, N
    yaw: float               # N, N·m
    left: float              # thrust, N
    right: float
    saturated: bool


class MotionController(Node):
    def __init__(self, on_step: Callable[[Step], None] | None = None, **overrides):
        super().__init__(
            "motion_controller",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        p = {
            "waypoints": [0.0, 0.0, 300.0, 0.0],   # north, east pairs, m
            "speed": 2.0,                          # m/s
            "delta": 20.0,                         # LOS look-ahead, m (tuned: 30 m offset start)
            "kappa": 0.0,                          # ILOS gain
            "acceptance_radius": 10.0,             # m
            "rate_hz": 10.0,
            "velocity_window": 1.0,                # s
            "heading_kp": 800.0, "heading_ki": 20.0, "heading_kd": 1500.0,
            "heading_max": 2500.0,
            "speed_kp": 600.0, "speed_ki": 100.0,
            "speed_min": -2000.0, "speed_max": 4700.0,
            "autonomous": True,
            "world_frame": "solent_open_water",
            "track_every": 1.0,                    # s between points of /gnc/track
            "route_topic": "",                     # e.g. /planner/route; "" = use waypoints
        }
        p.update(overrides)
        for name, value in p.items():
            self.declare_parameter(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        self.g = g
        self.last_t: float | None = None
        self.last_thrust = (0.0, 0.0)
        self.route: RouteFollower | None = None
        self.waypoints: list[tuple[float, float]] = []
        self.route_topic = g("route_topic")
        if not self.route_topic:
            flat = list(g("waypoints"))
            if len(flat) < 4 or len(flat) % 2:
                raise ValueError("waypoints must be north, east pairs: at least two points")
            self.set_route([(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)])
        self.estimator = PoseVelocityEstimator(window=g("velocity_window"))
        self.autonomous = bool(g("autonomous"))
        self.world_frame = g("world_frame")
        self.track_every = g("track_every")
        self.track = Path()
        self.last_track_t: float | None = None
        self.on_step = on_step

        self.state: NavState | None = None
        self.yaw_rate: float | None = None
        self.last_t: float | None = None
        self.last_step: Step | None = None

        self.left_pub = self.create_publisher(Float64, "/wamv/thrusters/left/thrust", 10)
        self.right_pub = self.create_publisher(Float64, "/wamv/thrusters/right/thrust", 10)
        self.diag = {name: self.create_publisher(Float64, f"/gnc/{name}", 10) for name in (
            "cross_track_error", "heading", "heading_desired", "heading_error",
            "course", "course_desired",
            "speed", "speed_desired", "surge", "yaw_moment", "leg")}
        self.arrived_pub = self.create_publisher(Bool, "/gnc/arrived", 10)
        self.route_pub = self.create_publisher(Path, "/gnc/route", 1)
        self.track_pub = self.create_publisher(Path, "/gnc/track", 1)

        self.create_subscription(TFMessage, "/wamv/pose", self.on_pose, 50)
        self.create_subscription(Imu, "/wamv/sensors/imu/imu/data", self.on_imu, 50)
        if self.route_topic:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Path, self.route_topic, self.on_route, latched)
        self.create_timer(1.0 / g("rate_hz"), self.step)

    def set_route(self, waypoints: list[tuple[float, float]]) -> None:
        """Follow a new route from its first leg, with fresh controllers."""
        g = self.g
        self.waypoints = waypoints
        if len(waypoints) < 2:
            self.route = None
            return
        self.route = RouteFollower(waypoints, speed=g("speed"), delta=g("delta"),
                                   kappa=g("kappa"), acceptance_radius=g("acceptance_radius"))
        self.controller = HeadingSpeedController(
            heading_pid=Pid(g("heading_kp"), g("heading_ki"), g("heading_kd"),
                            -g("heading_max"), g("heading_max")),
            speed_pid=Pid(g("speed_kp"), g("speed_ki"), 0.0, g("speed_min"), g("speed_max")))
        self.last_t = None

    # ---------- ROS boundary: ENU in ----------

    def on_route(self, msg: Path) -> None:
        waypoints = [(ps.pose.position.y, ps.pose.position.x) for ps in msg.poses]
        self.set_route(waypoints)
        if self.route is None:
            self.get_logger().info("no route: thrusters held at zero")
        else:
            self.get_logger().info(f"new route with {len(waypoints)} waypoints")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == "wamv":   # the model itself, not its links
                q, p = tf.transform.rotation, tf.transform.translation
                t = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                self.state = self.estimator.update(t, p.x, p.y,
                                                   yaw_from_quaternion(q.x, q.y, q.z, q.w))
                return

    def on_imu(self, msg: Imu) -> None:
        self.yaw_rate = yaw_rate_enu_to_ned(msg.angular_velocity.z)

    # ---------- One control step ----------

    def step(self) -> None:
        t = self.now()
        if self.state is None or self.yaw_rate is None:
            return
        if self.route is None:                  # no route: idle (R3.6)
            self.publish_thrust(0.0, 0.0)
            return
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        s = self.state
        g = self.route.update((s.north, s.east), dt)
        f = self.controller.update(s.heading, self.yaw_rate, s.speed, g.heading, g.speed, dt,
                                   enabled=self.autonomous and not g.arrived)
        cmd = allocate(f.surge, f.yaw)
        self.publish_thrust(cmd.left, cmd.right)

        step = Step(s, self.yaw_rate, g, f.surge, f.yaw, cmd.left, cmd.right, cmd.saturated)
        self.last_step = step
        self.publish_diagnostics(step)
        if self.last_track_t is None or t - self.last_track_t >= self.track_every:
            self.last_track_t = t
            self.publish_paths(s)
        if self.on_step:
            self.on_step(step)

    # ---------- ROS boundary: out ----------

    def publish_thrust(self, left: float, right: float) -> None:
        self.last_thrust = (float(left), float(right))
        self.left_pub.publish(Float64(data=float(left)))
        self.right_pub.publish(Float64(data=float(right)))

    def _pose(self, north: float, east: float) -> PoseStamped:
        x, y, _ = ned_to_enu(north, east)
        ps = PoseStamped()
        ps.header.frame_id = self.world_frame
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.w = 1.0
        return ps

    def publish_paths(self, s: NavState) -> None:
        """The planned route, and the track made good with one point per call."""
        stamp = self.get_clock().now().to_msg()
        route = Path()
        route.header.frame_id, route.header.stamp = self.world_frame, stamp
        route.poses = [self._pose(n, e) for n, e in self.waypoints]
        self.route_pub.publish(route)
        self.track.header.frame_id, self.track.header.stamp = self.world_frame, stamp
        self.track.poses.append(self._pose(s.north, s.east))
        self.track_pub.publish(self.track)

    def publish_diagnostics(self, st: Step) -> None:
        deg = math.degrees
        values = {
            "cross_track_error": st.guidance.track.cross,
            "heading": deg(st.state.heading),
            "heading_desired": deg(st.guidance.heading),
            "heading_error": deg(angle_diff(st.guidance.heading, st.state.heading)),
            "course": deg(st.state.course),
            "course_desired": deg(st.guidance.course),
            "speed": st.state.speed,
            "speed_desired": st.guidance.speed,
            "surge": st.surge,
            "yaw_moment": st.yaw,
            "leg": float(st.guidance.leg),
        }
        for name, v in values.items():
            self.diag[name].publish(Float64(data=float(v)))
        self.arrived_pub.publish(Bool(data=st.guidance.arrived))


def main() -> None:
    rclpy.init()
    node = MotionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_thrust(0.0, 0.0)   # leave the thrusters idle
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
