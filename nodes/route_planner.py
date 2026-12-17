"""Route planner ROS 2 node: chart model and A* planner (milestone 3).

The node only converts messages and calls into the pure-Python gnc package:
- at start-up it loads the EMODnet chart (data/), builds the planning grid
  and publishes it on /planner/chart (nav_msgs/OccupancyGrid, ENU in the
  world frame) for the 3D view;
- in:  the boat's pose on /wamv/pose (ENU, from VRX), and a destination on
       /mission/destination (geometry_msgs/PointStamped, x east and y north
       of the world origin), or the `destination` parameter (north, east);
- out: the route on /planner/route (nav_msgs/Path, ENU), which the motion
       controller follows, and the outcome on /planner/status (std_msgs/
       String): "ROUTE_READY ..." or "NO_ROUTE: <reason>". With no route
       it publishes an empty path, so the controller keeps the thrusters at
       zero (R3.6).

The three outputs are latched (transient local), so a node that starts
later still gets the last ones.

    PYTHONPATH=/ws python3 /ws/nodes/route_planner.py --ros-args \\
        -p destination:="[600.0, 200.0]"
    ros2 topic pub --once /mission/destination geometry_msgs/msg/PointStamped \\
        "{header: {frame_id: solent_open_water}, point: {x: 200.0, y: 600.0}}"
"""
from __future__ import annotations

import math
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from geometry_msgs.msg import PointStamped, PoseStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from gnc.angles import ned_to_enu  # noqa: E402
from gnc.chart import SOLENT_ORIGIN, ChartGrid, LocalFrame, load_emodnet  # noqa: E402
from gnc.planner import PlanResult, RoutePlanner  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Occupancy values for the chart in the 3D view.
LAND_OR_NO_DATA = 100
SHALLOW = 90
NEAR_SHALLOW = 50       # navigable, but within the clearance (R3.2)
CLEAR = 0


class RoutePlannerNode(Node):
    def __init__(self, **overrides):
        super().__init__(
            "route_planner",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        p = {
            "chart": os.path.join(REPO, "data", "emodnet_solent_dtm2024.csv.gz"),
            "origin": list(SOLENT_ORIGIN),     # lat, lon of the world origin
            "draft": 0.5,                      # m (R3.1)
            "margin": 1.0,                     # m (R3.1)
            "cell": 25.0,                      # m (R3.1)
            "clearance": 120.0,                # m (R3.2)
            "min_turn": 5.0,                   # deg (R3.4)
            "destination": [0.0],              # north, east in m; [0.0] = none
            "world_frame": "solent_open_water",
        }
        p.update(overrides)
        for name, value in p.items():
            self.declare_parameter(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        began = time.perf_counter()
        frame = LocalFrame(*g("origin"))
        grid = ChartGrid.from_bathymetry(load_emodnet(g("chart")), frame,
                                         draft=g("draft"), margin=g("margin"), cell=g("cell"))
        self.planner = RoutePlanner(grid, clearance=g("clearance"), min_turn=g("min_turn"))
        self.world_frame = g("world_frame")
        self.get_logger().info(
            f"chart grid {grid.spec.cols}x{grid.spec.rows} cells of {grid.spec.cell:g} m, "
            f"built in {time.perf_counter() - began:.2f} s")

        dest = list(g("destination"))
        self.destination = (dest[0], dest[1]) if len(dest) == 2 else None
        self.position: tuple[float, float] | None = None
        self.result: PlanResult | None = None

        self.route_pub = self.create_publisher(Path, "/planner/route", LATCHED)
        self.status_pub = self.create_publisher(String, "/planner/status", LATCHED)
        self.chart_pub = self.create_publisher(OccupancyGrid, "/planner/chart", LATCHED)
        self.create_subscription(TFMessage, "/wamv/pose", self.on_pose, 10)
        self.create_subscription(PointStamped, "/mission/destination", self.on_destination, 1)
        self.publish_chart()

    # ---------- ROS boundary: in ----------

    def on_pose(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == "wamv":
                p = tf.transform.translation
                first = self.position is None
                self.position = (p.y, p.x)          # ENU -> north, east
                if first and self.destination is not None:
                    self.plan()
                return

    def on_destination(self, msg: PointStamped) -> None:
        self.destination = (msg.point.y, msg.point.x)
        self.plan()

    # ---------- Planning ----------

    def plan(self) -> None:
        if self.position is None:
            self.get_logger().info("destination received; waiting for the boat's pose")
            return
        began = time.perf_counter()
        self.result = r = self.planner.plan(self.position, self.destination)
        elapsed = time.perf_counter() - began
        if r.ok:
            status = (f"ROUTE_READY {len(r.waypoints)} waypoints, {r.length:.0f} m, "
                      f"planned in {elapsed:.2f} s")
            self.publish_route(r.waypoints)
        else:
            status = f"NO_ROUTE: {r.reason}"
            self.publish_route([])
        self.status_pub.publish(String(data=status))
        self.get_logger().info(status)

    # ---------- ROS boundary: out ----------

    def publish_route(self, waypoints) -> None:
        path = Path()
        path.header.frame_id = self.world_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for north, east in waypoints:
            x, y, _ = ned_to_enu(north, east)
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.route_pub.publish(path)

    def publish_chart(self) -> None:
        grid = self.planner.grid
        s = grid.spec
        msg = OccupancyGrid()
        msg.header.frame_id = self.world_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(s.cell)
        # Same layout as the grid: rows go north (y), columns east (x), and
        # cell (0, 0) is the south-west corner.
        msg.info.width, msg.info.height = s.cols, s.rows
        msg.info.origin.position.x = float(s.east0)
        msg.info.origin.position.y = float(s.north0)
        msg.info.origin.position.z = -0.5       # just under the water surface
        msg.info.origin.orientation.w = 1.0
        clear = grid.clear_cells(self.planner.clearance)
        data = []
        for depth, forbidden, ok in zip(grid.depth, grid.forbidden, clear):
            if math.isnan(depth):
                data.append(LAND_OR_NO_DATA)
            elif forbidden:
                data.append(SHALLOW)
            elif not ok:
                data.append(NEAR_SHALLOW)
            else:
                data.append(CLEAR)
        msg.data = data
        self.chart_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
