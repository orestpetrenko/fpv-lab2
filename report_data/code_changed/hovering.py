import time
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class HoveringHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly during flight")
            return

        if node.odometry is None or node.ground_z is None:
            return

        altitude = node.odometry.pose.pose.position.z - node.ground_z

        # Спочатку чекаємо, поки дрон набере задану висоту
        if not node.altitude_reached:
            if altitude >= node.TAKEOFF_ALTITUDE - node.ALTITUDE_TOLERANCE:
                node.altitude_reached = True
                node.hover_started_at = time.monotonic()
                node.get_logger().info(
                    f"Takeoff altitude reached: {altitude:.2f} m"
                )
            elif (
                time.monotonic() - node.hover_started_at
                > node.TAKEOFF_TIMEOUT
            ):
                node.fail("Takeoff altitude was not reached in time")
            else:
                node.get_logger().info(
                    f"Climbing, altitude {altitude:.2f} m",
                    throttle_duration_sec=3.0,
                )
            return

        # Потім зависаємо задану кількість секунд
        elapsed = time.monotonic() - node.hover_started_at
        if elapsed >= node.HOVER_DURATION:
            node.get_logger().info(
                "Hover completed, starting flight to the target"
            )
            node.state = FlightState.NAVIGATING
