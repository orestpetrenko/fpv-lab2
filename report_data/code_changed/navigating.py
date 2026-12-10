import math
import time
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class GoToTargetHandler(FlightStateHandler):
    """Політ до цілі (варіант 42) по опорних точках з обходом стін."""

    # Опорні точки як зсуви (dx, dy) від початкового положення, м.
    # Остання точка маршруту (сама ціль) додається автоматично.
    ROUTE_OFFSETS = [
        (1.6, 0.0),
        (1.6, 4.8),
        (0.0, 4.8),
        (0.0, 7.8),
        (-2.5, 7.8),
        (-2.5, 5.5),
        (-5.5, 5.5),
        (-5.5, -0.8),
    ]
    WAYPOINT_TOLERANCE = 0.4    # допуск для проміжних точок, м
    MIN_WAYPOINT_SPEED = 0.5    # швидкість не нижча на проміжних точках
    NAVIGATION_TIMEOUT = 900.0  # с, за годинником комп'ютера
    LOG_PERIOD = 2.0            # с, період повідомлень про прогрес

    def __init__(self):
        self._started_at = None
        self._settle_started_at = None
        self._last_log_at = 0.0
        self._route = []
        self._index = 0

    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly during navigation")
            return

        if node.odometry is None:
            return

        position = node.odometry.pose.pose.position
        now = time.monotonic()

        if node.target_position is None:
            self._begin(node, position, now)

        vz = self._vertical(node, position)

        if now - self._started_at > self.NAVIGATION_TIMEOUT:
            node.publish_velocity(0.0, 0.0, vz)
            node.fail("Target was not reached before the navigation timeout")
            return

        goal_x, goal_y = self._route[self._index]
        error_x = goal_x - position.x
        error_y = goal_y - position.y
        distance = math.hypot(error_x, error_y)
        is_last = self._index == len(self._route) - 1

        if not is_last and distance <= self.WAYPOINT_TOLERANCE:
            self._index += 1
            node.get_logger().info(
                f"Waypoint {self._index}/{len(self._route)} reached: "
                f"x={position.x:.2f} y={position.y:.2f}"
            )
            return

        if is_last and distance <= node.POSITION_TOLERANCE:
            self._hold_and_finish(node, position, now, vz)
            return

        # Вийшли за допуск: скидаємо відлік стабілізації
        self._settle_started_at = None

        speed = min(node.MAX_SPEED, node.KP * distance)
        if not is_last:
            speed = max(speed, self.MIN_WAYPOINT_SPEED)
        node.publish_velocity(
            speed * error_x / distance,
            speed * error_y / distance,
            vz,
        )

        if now - self._last_log_at >= self.LOG_PERIOD:
            self._last_log_at = now
            altitude = position.z - node.ground_z
            node.get_logger().info(
                f"Waypoint {self._index + 1}/{len(self._route)}: "
                f"x={position.x:.2f} y={position.y:.2f} alt={altitude:.2f}, "
                f"distance {distance:.2f} m, speed {speed:.2f} m/s"
            )

    def _vertical(self, node, position) -> float:
        """Вертикальна швидкість для утримання висоти польоту."""
        target_z = node.ground_z + node.TAKEOFF_ALTITUDE
        vz = node.ALTITUDE_KP * (target_z - position.z)
        limit = node.MAX_VERTICAL_SPEED
        return max(-limit, min(limit, vz))

    def _begin(self, node, position, now) -> None:
        x0, y0 = position.x, position.y
        node.start_position = (x0, y0)
        node.target_position = (
            x0 - node.TARGET_DELTA_X,
            y0 - node.TARGET_DELTA_Y,
        )
        self._route = [
            (x0 + dx, y0 + dy) for dx, dy in self.ROUTE_OFFSETS
        ] + [node.target_position]
        self._index = 0
        self._started_at = now
        self._settle_started_at = None
        self._last_log_at = 0.0
        node.get_logger().info(f"Start position: x0={x0:.3f} y0={y0:.3f}")
        node.get_logger().info(
            f"Target position: x={node.target_position[0]:.3f} "
            f"y={node.target_position[1]:.3f} "
            f"(dx={node.TARGET_DELTA_X}, dy={node.TARGET_DELTA_Y})"
        )
        node.get_logger().info(
            f"Route has {len(self._route)} waypoints (walls bypass)"
        )

    def _hold_and_finish(self, node, position, now, vz) -> None:
        node.publish_velocity(0.0, 0.0, vz)

        if self._settle_started_at is None:
            self._settle_started_at = now
            node.get_logger().info(
                "Target tolerance reached, stopping horizontal motion"
            )
            return

        if now - self._settle_started_at < node.SETTLE_TIME:
            return

        target_x, target_y = node.target_position
        error = math.hypot(position.x - target_x, position.y - target_y)
        node.get_logger().info(
            f"Actual position before landing: "
            f"x={position.x:.3f} y={position.y:.3f} z={position.z:.3f}"
        )
        node.get_logger().info(
            f"Target: x={target_x:.3f} y={target_y:.3f}"
        )
        node.get_logger().info(f"Positioning error: {error:.3f} m")
        node.state = FlightState.LANDING
