"""Вузол планування: карта SLAM + поточне положення + ціль → шлях.

Вхід:  /map (OccupancyGrid), TF map→base_link, /mission/goal (PoseStamped),
       /mission/replan (Empty, напр. після зупинки за LiDAR), /mission/cancel (Empty).
Вихід: /mission/path (Path) і /mission/plan_info (String, JSON з показниками).

Карта для планування = /map від SLAM + точки останнього скану LiDAR (/scan).
SLAM оновлює карту лише під час руху, а скан показує перешкоду, яку дрон бачить
просто зараз (зокрема поки зависає в точці).

Після кожного оновлення карти або скану шлях перевіряється на перетин з
перешкодами. Якщо його заблоковано (FR-9), публікується подія "blocked" і
одразу будується новий шлях від поточного положення.
"""
import json
import math
import time
from typing import List, Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.collision import has_line_of_sight, nearest_segment, path_is_clear
from ..core.grid import (GridMap, Point, build_planning_grid, expand_to_include, scan_endpoints,
                         with_occupied_points)
from ..core.metrics import count_turns, path_length
from ..core.planners import create_planner
from ..core.smoothing import smooth_path

MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PlannerNode(Node):

    def __init__(self) -> None:
        super().__init__("planner_node")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        algorithm = self.declare_parameter("algorithm", "C").value
        self.algorithm = algorithm
        self.safety_margin = float(self.declare_parameter("safety_margin", 0.6).value)
        unknown_cost = float(self.declare_parameter("unknown_cost", 2.0).value)
        self.occupied_threshold = int(self.declare_parameter("occupied_threshold", 50).value)
        iterations = int(self.declare_parameter("smoothing_iterations", -1).value)
        self.smoothing_iterations: Optional[int] = None if iterations < 0 else iterations
        self.map_margin = float(self.declare_parameter("map_margin", 1.0).value)
        self.check_period = float(self.declare_parameter("check_period", 1.0).value)
        # Гістерезис: шлях будується з повним відступом, а перекритим вважається, лише
        # коли перешкода ближче check_margin_ratio · відступу. Інакше шлях, що йде по
        # межі зони відступу, «перекривався» б від кожної нової грані перешкоди в скані.
        self.check_margin = self.safety_margin * float(
            self.declare_parameter("check_margin_ratio", 0.75).value)
        self.use_scan = bool(self.declare_parameter("use_scan_layer", True).value)
        self.scan_max_range = float(self.declare_parameter("scan_max_range", 5.0).value)

        self.planner = create_planner(algorithm, unknown_cost=unknown_cost)
        self.get_logger().info(
            f"Алгоритм {algorithm}: {self.planner.name}, евристика {self.planner.heuristic}, "
            f"сусідів {self.planner.connectivity}, вага {self.planner.weight}; "
            f"відступ {self.safety_margin} м, згладжування "
            f"{'до припинення змін' if self.smoothing_iterations is None else self.smoothing_iterations}")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_msg: Optional[OccupancyGrid] = None
        self.scan_msg: Optional[LaserScan] = None
        self.data_changed = False  # нова карта або новий скан після останньої перевірки
        self.goal: Optional[Point] = None
        self.goal_pending = False
        self.replan_pending = False
        self.path_world: List[Point] = []
        self.plan_id = 0
        self.replans = 0

        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        if self.use_scan:
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mission/goal", self.on_goal, 10)
        self.create_subscription(Empty, "/mission/replan", self.on_replan, 10)
        self.create_subscription(Empty, "/mission/cancel", self.on_cancel, 10)
        self.path_pub = self.create_publisher(Path, "/mission/path", LATCHED_QOS)
        self.info_pub = self.create_publisher(String, "/mission/plan_info", 10)
        self.create_timer(0.2, self.on_timer)
        self.last_check = 0.0

    # ---------------- вхідні дані ----------------
    def on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg
        self.data_changed = True

    def on_scan(self, msg: LaserScan) -> None:
        self.scan_msg = msg
        self.data_changed = True

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.goal_pending = True
        self.get_logger().info(f"Нова ціль ({self.goal[0]:.2f}, {self.goal[1]:.2f})")

    def on_replan(self, _msg: Empty) -> None:
        if self.goal is not None:
            self.replan_pending = True

    def on_cancel(self, _msg: Empty) -> None:
        self.goal = None
        self.goal_pending = False
        self.path_world = []
        self.get_logger().info("Ціль скасовано")

    def current_position(self) -> Optional[Point]:
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                                 rclpy.time.Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    # ---------------- основний цикл ----------------
    def on_timer(self) -> None:
        if self.goal is None:
            return
        if self.map_msg is None:
            self.get_logger().warn("Немає карти /map", throttle_duration_sec=5.0)
            return
        position = self.current_position()
        if position is None:
            self.get_logger().warn(f"Немає TF {self.map_frame}→{self.base_frame}",
                                   throttle_duration_sec=5.0)
            return

        if self.goal_pending:
            self.goal_pending = False
            self.replan_pending = False
            self.plan(position, reason="goal")
            return
        if self.replan_pending:
            self.replan_pending = False
            self.replans += 1
            self.plan(position, reason="replan")
            return

        now = time.monotonic()
        if self.data_changed and self.path_world and now - self.last_check >= self.check_period:
            self.last_check = now
            self.data_changed = False
            if self.path_blocked(position):
                self.replans += 1
                self.get_logger().warn("Шлях перекрито новою перешкодою, перепланування")
                self.publish_info({"event": "blocked", "replans": self.replans})
                self.plan(position, reason="replan")

    def grid_for(self, points: List[Point], margin: Optional[float] = None):
        info = self.map_msg.info
        grid = GridMap(info.width, info.height, info.resolution,
                       info.origin.position.x, info.origin.position.y,
                       tuple(self.map_msg.data))
        grid = expand_to_include(grid, points, self.map_margin)
        grid = with_occupied_points(grid, self.scan_points())
        margin = self.safety_margin if margin is None else margin
        return build_planning_grid(grid, margin, self.occupied_threshold)

    def scan_points(self) -> List[Point]:
        """Точки останнього скану LiDAR у системі карти (порожньо, якщо шар вимкнено)."""
        scan = self.scan_msg
        if not self.use_scan or scan is None:
            return []
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id,
                                                 rclpy.time.Time())
        except TransformException:
            return []
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return scan_endpoints(scan.ranges, scan.angle_min, scan.angle_increment,
                              scan.range_min, scan.range_max, t.x, t.y, yaw,
                              max_range=self.scan_max_range)

    def path_blocked(self, position: Point) -> bool:
        pgrid = self.grid_for([position, self.goal], self.check_margin)
        grid = pgrid.grid
        cells = [grid.world_to_cell(*p) for p in self.path_world]
        # Перевіряємо лише ще не пройдену частину: від дрона до кінця шляху
        nearest = nearest_segment(position, self.path_world)
        here = grid.world_to_cell(*position)
        remaining = cells[nearest + 1:]
        if not remaining:
            return False
        return not (has_line_of_sight(pgrid, here, remaining[0])
                    and path_is_clear(pgrid, remaining))

    def plan(self, position: Point, reason: str) -> None:
        started = time.perf_counter()
        pgrid = self.grid_for([position, self.goal])
        grid = pgrid.grid
        prepared = time.perf_counter()
        start, goal = grid.world_to_cell(*position), grid.world_to_cell(*self.goal)
        result = self.planner.plan(pgrid, start, goal)
        searched = time.perf_counter()

        self.plan_id += 1
        info = {
            "event": "plan", "plan_id": self.plan_id, "reason": reason,
            "algorithm": self.algorithm, "safety_margin": self.safety_margin,
            "smoothing": ("until_stable" if self.smoothing_iterations is None
                          else self.smoothing_iterations),
            "success": result.success, "message": result.message,
            "planning_ms": round((searched - started) * 1000, 1),
            "search_ms": round((searched - prepared) * 1000, 1),
            "expanded": result.expanded,
            "straight_moves": result.straight_moves,
            "diagonal_moves": result.diagonal_moves,
            "replans": self.replans,
        }
        if not result.success:
            self.path_world = []
            self.publish_path([])
            self.get_logger().error(f"Шлях не знайдено: {result.message}")
            self.publish_info(info)
            return

        vertices, iterations = smooth_path(pgrid, result.cells, self.smoothing_iterations)
        points = [grid.cell_to_world(c) for c in vertices]
        # Перша й остання вершини — точні положення дрона і цілі, а не центри клітин
        points[0] = position
        points[-1] = self.goal
        self.path_world = points
        self.publish_path(points)
        info.update({
            "length_m": round(path_length(points), 3),
            "vertices": len(points),
            "turns": count_turns(points),
            "smoothing_iterations": iterations,
        })
        self.publish_info(info)
        self.get_logger().info(
            f"Шлях #{self.plan_id} ({reason}): {info['length_m']} м, {len(points)} вершин, "
            f"{result.expanded} клітин, {info['planning_ms']} мс")

    # ---------------- вихідні дані ----------------
    def publish_path(self, points: List[Point]) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def publish_info(self, info: dict) -> None:
        self.info_pub.publish(String(data=json.dumps(info, ensure_ascii=False)))


def main() -> None:
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
