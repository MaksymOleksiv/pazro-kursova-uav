"""Вузол місії: машина станів, рух за шляхом, безпека і журнал.

Стани: перевірка готовності → pre-arm → GUIDED → arm → зліт → для кожної точки
(запит шляху → рух → зупинка в точці) → посадка → кінець. Будь-яка критична
помилка переводить у безпечне завершення: зупинка і посадка (FR-12).

Вхід:  /ap/v1/status, /odometry, /scan, /map, TF map→base_link,
       /mission/path, /mission/plan_info.
Вихід: /ap/v1/cmd_vel, /mission/goal, /mission/replan, /mission/cancel,
       CSV-журнали і summary.json у results_dir/run_name.
"""
import csv
import json
import math
import os
from datetime import datetime
from enum import Enum, auto
from functools import partial
from typing import Optional, Tuple

import rclpy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.follower import FollowerParams, PathFollower
from ..core.metrics import RunSummary
from ..core.route import WaypointSequence, is_reached, parse_offsets, point_error, to_absolute
from ..core.safety import DataWatchdog, min_range_in_sector, min_valid_range

GUIDED_MODE = 4
LAND_MODE = 9

LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


class State(Enum):
    WAIT_READY = auto()
    PREARM = auto()
    SET_GUIDED = auto()
    ARM = auto()
    TAKEOFF = auto()
    CLIMB = auto()
    REQUEST_PATH = auto()
    WAIT_PATH = auto()
    FOLLOW = auto()
    HOLD = auto()  # зупинка: шлях перекрито, чекаємо новий
    SETTLE = auto()  # зупинка в контрольній точці
    LAND = auto()
    WAIT_LANDED = auto()
    DONE = auto()


FLYING_STATES = {State.CLIMB, State.REQUEST_PATH, State.WAIT_PATH, State.FOLLOW,
                 State.HOLD, State.SETTLE}


class MissionNode(Node):

    def __init__(self) -> None:
        super().__init__("mission_node")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        offsets = parse_offsets(list(p("route_offsets", [5.8, -1.1, 8.2, -0.1, 7.0, 1.4,
                                                           5.2, 0.5, 4.0, -0.4]).value))
        self.offsets = offsets
        self.offset_sign = float(p("offset_sign", -1.0).value)
        self.altitude = float(p("takeoff_altitude", 1.5).value)
        self.tolerance = float(p("tolerance", 0.20).value)
        self.follower_params = FollowerParams(
            max_speed=float(p("max_speed", 0.8).value),
            min_speed=float(p("min_speed", 0.1).value),
            gain=float(p("gain", 0.8).value),
            switch_radius=float(p("switch_radius", 0.3).value),
        )
        self.altitude_gain = float(p("altitude_gain", 0.5).value)
        self.max_vertical_speed = float(p("max_vertical_speed", 0.3).value)
        self.stop_distance = float(p("obstacle_stop_distance", 0.7).value)
        self.stop_sector = math.radians(float(p("obstacle_sector_deg", 30.0).value))
        self.settle_time = float(p("point_settle_time", 1.0).value)
        rate = float(p("control_rate", 10.0).value)
        self.timeouts = {
            "ready": float(p("ready_timeout", 120.0).value),
            "takeoff": float(p("takeoff_timeout", 60.0).value),
            "plan": float(p("plan_timeout", 20.0).value),
            "hold": float(p("hold_timeout", 20.0).value),
            "waypoint": float(p("waypoint_timeout", 150.0).value),
            "mission": float(p("mission_timeout", 900.0).value),
        }
        self.watchdog = DataWatchdog({
            "odometry": float(p("odometry_timeout", 1.0).value),
            "scan": float(p("scan_timeout", 1.0).value),
        })
        run_name = p("run_name", "").value or datetime.now().strftime("run_%Y%m%d_%H%M%S")
        self.run_dir = os.path.join(p("results_dir", "/workspace/results/runs").value, run_name)
        scenario = p("scenario", "T2").value

        self.summary = RunSummary(
            run_name=run_name, scenario=scenario, tolerance=self.tolerance,
            max_speed=self.follower_params.max_speed, takeoff_altitude=self.altitude,
            offset_sign=self.offset_sign)

        # --- стан ---
        self.state = State.WAIT_READY
        self.state_since = self.now()
        self.busy = False  # очікуємо відповідь сервісу
        self.status: Optional[Status] = None
        self.odometry: Optional[Odometry] = None
        self.scan: Optional[LaserScan] = None
        self.map_received = False
        self.route: Optional[WaypointSequence] = None
        self.start_z = 0.0
        self.follower = PathFollower(self.follower_params)
        self.waypoint_started = 0.0
        self.path_requested_at = 0.0
        self.initial_plan_done = False
        self.last_cmd = (0.0, 0.0)
        self.last_telemetry = 0.0

        # --- ROS ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Status, "/ap/v1/status", self.on_status, 10)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED_QOS)
        self.create_subscription(Path, "/mission/path", self.on_path, LATCHED_QOS)
        self.create_subscription(String, "/mission/plan_info", self.on_plan_info, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/mission/goal", 10)
        self.replan_pub = self.create_publisher(Empty, "/mission/replan", 10)
        self.cancel_pub = self.create_publisher(Empty, "/mission/cancel", 10)
        self.prearm_client = self.create_client(Trigger, "/ap/v1/prearm_check")
        self.mode_client = self.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self.arm_client = self.create_client(ArmMotors, "/ap/v1/arm_motors")
        self.takeoff_client = self.create_client(Takeoff, "/ap/v1/experimental/takeoff")

        os.makedirs(self.run_dir, exist_ok=True)
        self.telemetry_file = open(os.path.join(self.run_dir, "telemetry.csv"), "w", newline="")
        self.telemetry = csv.writer(self.telemetry_file)
        self.telemetry.writerow(["t", "state", "x", "y", "z", "vx_cmd", "vy_cmd",
                                 "waypoint", "min_scan"])
        self.events_file = open(os.path.join(self.run_dir, "events.csv"), "w", newline="")
        self.events = csv.writer(self.events_file)
        self.events.writerow(["t", "state", "event", "detail"])

        self.handlers = {
            State.WAIT_READY: self.handle_wait_ready,
            State.PREARM: self.handle_prearm,
            State.SET_GUIDED: self.handle_set_guided,
            State.ARM: self.handle_arm,
            State.TAKEOFF: self.handle_takeoff,
            State.CLIMB: self.handle_climb,
            State.REQUEST_PATH: self.handle_request_path,
            State.WAIT_PATH: self.handle_wait_path,
            State.FOLLOW: self.handle_follow,
            State.HOLD: self.handle_hold,
            State.SETTLE: self.handle_settle,
            State.LAND: self.handle_land,
            State.WAIT_LANDED: self.handle_wait_landed,
        }
        self.create_timer(1.0 / rate, self.control_loop)
        self.event("start", f"маршрут {len(offsets)} точок, допуск {self.tolerance} м, "
                            f"швидкість {self.follower_params.max_speed} м/с, журнал {self.run_dir}")

    # ================= допоміжне =================
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self) -> float:
        return self.now() - self.state_since

    def set_state(self, state: State, detail: str = "") -> None:
        self.state = state
        self.state_since = self.now()
        self.event("state", f"{state.name} {detail}".strip())

    def event(self, name: str, detail: str = "", level: str = "info") -> None:
        text = f"[{self.state.name}] {name}: {detail}"
        # rclpy не дозволяє змінювати рівень журналу в одному місці виклику
        if level == "error":
            self.get_logger().error(text)
        elif level == "warn":
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.events.writerow([f"{self.now():.2f}", self.state.name, name, detail])
        self.events_file.flush()

    def position(self) -> Optional[Tuple[float, float, float]]:
        """x, y у системі карти (TF), висота z — з одометрії."""
        if self.odometry is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                                 rclpy.time.Time())
        except TransformException:
            return None
        return (tf.transform.translation.x, tf.transform.translation.y,
                self.odometry.pose.pose.position.z)

    def yaw(self) -> float:
        q = self.odometry.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def publish_velocity(self, vx: float, vy: float, z: Optional[float] = None) -> None:
        """Горизонтальна швидкість у системі map + утримання висоти зльоту."""
        vz = 0.0
        if z is not None:
            target_z = self.start_z + self.altitude
            vz = max(-self.max_vertical_speed,
                     min(self.max_vertical_speed, self.altitude_gain * (target_z - z)))
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        self.cmd_pub.publish(msg)
        self.last_cmd = (vx, vy)

    def stop(self, z: Optional[float] = None) -> None:
        self.publish_velocity(0.0, 0.0, z)

    def send_goal(self, target: Tuple[float, float]) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x, msg.pose.position.y = float(target[0]), float(target[1])
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def call(self, client, request, on_done) -> None:
        self.busy = True
        future = client.call_async(request)
        future.add_done_callback(partial(self._service_done, on_done))

    def _service_done(self, on_done, future) -> None:
        self.busy = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 — сервіс міг не відповісти
            self.failsafe(f"помилка сервісу: {error}")
            return
        on_done(response)

    def failsafe(self, reason: str) -> None:
        """Безпечне завершення: зупинка і посадка, якщо дрон у повітрі (FR-12)."""
        if self.state in (State.LAND, State.WAIT_LANDED, State.DONE):
            return
        self.summary.failure_reason = reason
        self.event("failsafe", reason, level="error")
        self.cancel_pub.publish(Empty())
        armed = self.status is not None and self.status.armed
        if armed:
            self.stop()
            self.set_state(State.LAND, "аварійна посадка")
        else:
            self.finish(success=False)

    # ================= вхідні дані =================
    def on_status(self, msg: Status) -> None:
        self.status = msg

    def on_odometry(self, msg: Odometry) -> None:
        self.odometry = msg
        self.watchdog.update("odometry", self.now())

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        self.watchdog.update("scan", self.now())
        if self.state in FLYING_STATES:
            self.summary.add_obstacle_distance(
                min_valid_range(msg.ranges, msg.range_min, msg.range_max))

    def on_map(self, _msg: OccupancyGrid) -> None:
        self.map_received = True

    def on_plan_info(self, msg: String) -> None:
        info = json.loads(msg.data)
        if info.get("event") == "blocked":
            if self.state == State.FOLLOW:
                self.stop(self.position()[2] if self.position() else None)
                self.follower.clear()
                self.set_state(State.HOLD, "шлях перекрито, очікуємо новий")
            return
        if info.get("event") == "plan" and self.state in (State.WAIT_PATH, State.HOLD,
                                                          State.FOLLOW):
            # Параметри планувальника — у підсумок запуску (для таблиці експериментів)
            for key in ("algorithm", "safety_margin", "smoothing"):
                self.summary.params.setdefault(key, info.get(key))
            initial = not self.initial_plan_done and info.get("reason") == "goal"
            self.summary.add_plan(info, initial=initial)
            if initial and info.get("success"):
                self.initial_plan_done = True
            self.event("plan", f"#{info.get('plan_id')} {info.get('reason')}: "
                               f"{info.get('message')}, {info.get('length_m')} м, "
                               f"{info.get('planning_ms')} мс, {info.get('expanded')} клітин")

    def on_path(self, msg: Path) -> None:
        if self.state not in (State.WAIT_PATH, State.HOLD, State.FOLLOW) or self.route is None:
            return
        if not msg.poses:
            return  # планувальник не знайшов шлях — чекаємо до тайм-ауту (HOLD/WAIT_PATH)
        target = self.route.current
        last = msg.poses[-1].pose.position
        if math.hypot(last.x - target[0], last.y - target[1]) > 0.01:
            return  # запізнілий шлях до попередньої точки
        points = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.follower.set_path(points)
        if self.state != State.FOLLOW:
            self.set_state(State.FOLLOW, f"шлях із {len(points)} вершин")

    # ================= цикл керування =================
    def control_loop(self) -> None:
        now = self.now()
        if now <= 0.0:
            return  # час симуляції (/clock) ще не надійшов
        if self.state_since <= 0.0:
            self.state_since = now  # відлік тайм-ауту готовності — з першого значення /clock
        pos = self.position()
        if pos is not None and self.state in FLYING_STATES:
            self.summary.traveled.update(pos[:2])
        self.log_telemetry(now, pos)

        if self.state in FLYING_STATES:
            stale = self.watchdog.stale(now)
            if stale:
                self.failsafe(f"немає даних: {', '.join(stale)}")
                return
            if pos is None:
                self.failsafe(f"немає TF {self.map_frame}→{self.base_frame}")
                return
            if self.status is not None and not self.status.armed:
                self.failsafe("неочікуване роззброєння дрона")
                return
            if self.summary.started_at is not None and \
                    now - self.summary.started_at > self.timeouts["mission"]:
                self.failsafe("перевищено час місії")
                return

        handler = self.handlers.get(self.state)
        if handler is not None and not self.busy:
            handler(pos)

    def log_telemetry(self, now: float, pos) -> None:
        if now - self.last_telemetry < 0.2:
            return
        self.last_telemetry = now
        min_scan = ""
        if self.scan is not None:
            r = min_valid_range(self.scan.ranges, self.scan.range_min, self.scan.range_max)
            min_scan = f"{r:.3f}" if math.isfinite(r) else ""
        x, y, z = pos if pos is not None else ("", "", "")
        fmt = (lambda v: f"{v:.3f}" if isinstance(v, float) else v)
        self.telemetry.writerow([f"{now:.2f}", self.state.name, fmt(x), fmt(y), fmt(z),
                                 f"{self.last_cmd[0]:.3f}", f"{self.last_cmd[1]:.3f}",
                                 self.route.index if self.route else "", min_scan])
        self.telemetry_file.flush()  # 5 Гц — дешево; журнал читають скрипти під час польоту

    # ---------- підготовка (FR-1, FR-2) ----------
    def handle_wait_ready(self, pos) -> None:
        missing = []
        for name, client in [("prearm", self.prearm_client), ("mode", self.mode_client),
                             ("arm", self.arm_client), ("takeoff", self.takeoff_client)]:
            if not client.service_is_ready():
                missing.append(f"сервіс {name}")
        if self.status is None:
            missing.append("/ap/v1/status")
        missing += [f"/{name}" for name in self.watchdog.stale(self.now())]
        if not self.map_received:
            missing.append("/map")
        if pos is None:
            missing.append(f"TF {self.map_frame}→{self.base_frame}")
        if self.goal_pub.get_subscription_count() == 0:
            missing.append("planner_node")
        if not missing:
            self.start_z = pos[2]
            targets = to_absolute(self.offsets, pos[:2], self.offset_sign)
            self.route = WaypointSequence(targets)
            self.event("ready", "старт ({:.2f}, {:.2f}), точки: {}".format(
                pos[0], pos[1], ", ".join(f"({x:.2f}, {y:.2f})" for x, y in targets)))
            self.set_state(State.PREARM)
        elif self.elapsed() > self.timeouts["ready"]:
            self.failsafe("система не готова: " + ", ".join(missing))
        else:
            self.get_logger().info("Очікування: " + ", ".join(missing),
                                   throttle_duration_sec=5.0)

    def handle_prearm(self, pos) -> None:
        def done(response):
            if response.success:
                self.set_state(State.SET_GUIDED)
            elif self.elapsed() > self.timeouts["ready"]:
                self.failsafe(f"pre-arm check не пройдено: {response.message}")
            else:
                self.get_logger().warn(f"pre-arm: {response.message}",
                                       throttle_duration_sec=5.0)
        self.call(self.prearm_client, Trigger.Request(), done)

    def handle_set_guided(self, pos) -> None:
        def done(response):
            if response.status and response.curr_mode == GUIDED_MODE:
                self.set_state(State.ARM)
            else:
                self.failsafe(f"не вдалося ввімкнути GUIDED, режим {response.curr_mode}")
        self.call(self.mode_client, ModeSwitch.Request(mode=GUIDED_MODE), done)

    def handle_arm(self, pos) -> None:
        def done(response):
            if response.result:
                self.set_state(State.TAKEOFF)
            else:
                self.failsafe("ArduPilot відхилив arm")
        self.call(self.arm_client, ArmMotors.Request(arm=True), done)

    def handle_takeoff(self, pos) -> None:
        def done(response):
            if response.status:
                self.summary.started_at = self.now()
                self.set_state(State.CLIMB, f"до {self.altitude} м")
            else:
                self.failsafe("ArduPilot відхилив зліт")
        self.call(self.takeoff_client, Takeoff.Request(alt=self.altitude), done)

    def handle_climb(self, pos) -> None:
        if pos[2] - self.start_z >= self.altitude - 0.15:
            self.event("takeoff", f"висота {pos[2] - self.start_z:.2f} м")
            self.set_state(State.REQUEST_PATH)
        elif self.elapsed() > self.timeouts["takeoff"]:
            self.failsafe("перевищено час зльоту")

    # ---------- проходження маршруту (FR-6 … FR-10) ----------
    def handle_request_path(self, pos) -> None:
        self.stop(pos[2])
        target = self.route.current
        self.initial_plan_done = False
        self.follower.clear()
        self.waypoint_started = self.now()
        self.path_requested_at = self.now()
        self.send_goal(target)
        self.event("goal", f"P{self.route.index + 1} ({target[0]:.2f}, {target[1]:.2f})")
        self.set_state(State.WAIT_PATH)

    def handle_wait_path(self, pos) -> None:
        self.stop(pos[2])
        if self.elapsed() > self.timeouts["plan"]:
            self.failsafe(f"шлях до P{self.route.index + 1} не отримано")
        elif self.now() - self.path_requested_at > 3.0:
            # Карта могла оновитися — повторний запит (напр., ціль була в невідомій зоні)
            self.path_requested_at = self.now()
            self.send_goal(self.route.current)

    def handle_follow(self, pos) -> None:
        target = self.route.current
        if is_reached(pos[:2], target, self.tolerance):
            self.stop(pos[2])
            self.event("reached", f"P{self.route.index + 1}, відстань "
                                  f"{point_error(pos[:2], target):.3f} м")
            self.set_state(State.SETTLE)
            return
        if self.now() - self.waypoint_started > self.timeouts["waypoint"]:
            self.failsafe(f"P{self.route.index + 1} не досягнуто вчасно")
            return
        vx, vy = self.follower.step(pos[:2])
        if self.obstacle_ahead(vx, vy):
            self.stop(pos[2])
            self.follower.clear()
            self.replan_pub.publish(Empty())
            self.set_state(State.HOLD, f"перешкода ближче {self.stop_distance} м за LiDAR")
            return
        self.publish_velocity(vx, vy, pos[2])

    def obstacle_ahead(self, vx: float, vy: float) -> bool:
        """FR-10: перешкода в секторі напрямку руху ближче за stop_distance."""
        if self.scan is None or math.hypot(vx, vy) < 1e-3:
            return False
        direction = math.atan2(vy, vx) - self.yaw()  # у системі корпусу (= base_scan)
        s = self.scan
        distance = min_range_in_sector(s.ranges, s.angle_min, s.angle_increment, direction,
                                       self.stop_sector, s.range_min, s.range_max)
        return distance < self.stop_distance

    def handle_hold(self, pos) -> None:
        self.stop(pos[2])
        if self.elapsed() > self.timeouts["hold"]:
            self.failsafe("новий шлях не знайдено після блокування")

    def handle_settle(self, pos) -> None:
        self.stop(pos[2])
        if self.elapsed() < self.settle_time:
            return
        index = self.route.index + 1
        error = self.route.mark_reached(pos[:2])
        self.summary.point_errors.append(error)
        self.event("point", f"P{index} зафіксовано, похибка {error:.3f} м")
        if self.route.finished:
            self.cancel_pub.publish(Empty())
            self.summary.success = True
            self.set_state(State.LAND, "маршрут пройдено")
        else:
            self.set_state(State.REQUEST_PATH)

    # ---------- посадка (FR-11) ----------
    def handle_land(self, pos) -> None:
        def done(response):
            if response.status and response.curr_mode == LAND_MODE:
                self.set_state(State.WAIT_LANDED)
            else:
                self.event("land_retry", f"режим {response.curr_mode}", level="warn")
        self.call(self.mode_client, ModeSwitch.Request(mode=LAND_MODE), done)

    def handle_wait_landed(self, pos) -> None:
        if self.status is not None and not self.status.flying:
            self.event("landed", "посадку виконано")
            self.finish(success=self.summary.success)
        elif self.elapsed() > self.timeouts["takeoff"]:
            self.event("land_timeout", "дрон досі в повітрі", level="error")
            self.finish(success=False)

    def finish(self, success: bool) -> None:
        self.summary.success = success
        self.summary.finished_at = self.now()
        data = self.summary.to_dict()
        with open(os.path.join(self.run_dir, "summary.json"), "w") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        self.set_state(State.DONE, "успішно" if success else "з помилкою")
        self.get_logger().info("Підсумок: " + json.dumps(data, ensure_ascii=False))

    def close(self) -> None:
        self.telemetry_file.close()
        self.events_file.close()


def main() -> None:
    rclpy.init()
    node = MissionNode()
    try:
        # Вузол завершується сам після посадки, щоб не надсилати команд (NFR-4)
        while rclpy.ok() and node.state != State.DONE:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.summary.failure_reason = "перервано користувачем"
        node.finish(success=False)
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
