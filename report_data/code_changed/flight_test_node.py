from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff

from .flight_state import FlightState
from .handlers import HANDLERS


class FlightTestNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9
    TAKEOFF_ALTITUDE = 2.0
    HOVER_DURATION = 10.0
    ALTITUDE_TOLERANCE = 0.15
    TAKEOFF_TIMEOUT = 240.0
    ALTITUDE_KP = 1.0
    MAX_VERTICAL_SPEED = 0.5

    # Варіант 42: зсув цілі відносно початкового положення
    TARGET_DELTA_X = 6.4
    TARGET_DELTA_Y = 0.8

    # Параметри польоту до цілі
    POSITION_TOLERANCE = 0.25  # допустима похибка, м
    MAX_SPEED = 1.0            # максимальна швидкість, м/с
    KP = 0.6                   # коефіцієнт: швидкість = KP * відстань
    SETTLE_TIME = 2.0          # час стабілізації після зупинки, с

    def __init__(self):
        super().__init__("flight_test")

        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status = None
        self.odometry = None
        self.hover_started_at = None
        self.start_position = None
        self.target_position = None
        self.ground_z = None
        self.altitude_reached = False
        self._handlers = HANDLERS

        self.status_subscription = self.create_subscription(
            Status,
            "/ap/v1/status",
            self.status_callback,
            10,
        )
        self.odometry_subscription = self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            10,
        )

        self.cmd_vel_publisher = self.create_publisher(
            TwistStamped,
            "/ap/v1/cmd_vel",
            10,
        )

        self.prearm_client = self.create_client(
            Trigger,
            "/ap/v1/prearm_check",
        )
        self.mode_client = self.create_client(
            ModeSwitch,
            "/ap/v1/mode_switch",
        )
        self.arm_client = self.create_client(
            ArmMotors,
            "/ap/v1/arm_motors",
        )
        self.takeoff_client = self.create_client(
            Takeoff,
            "/ap/v1/experimental/takeoff",
        )

        self.timer = self.create_timer(0.2, self.control_loop)

        self.get_logger().info("Flight test node started")
        self.get_logger().info("Waiting for ArduPilot and ROS services...")

    def status_callback(self, message):
        self.status = message

    def odometry_callback(self, message):
        self.odometry = message
        if self.ground_z is None:
            self.ground_z = message.pose.pose.position.z

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def control_loop(self):
        handler = self._handlers.get(self.state)
        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)
        self.get_logger().info(f"Requesting flight mode {mode}")

    def publish_velocity(self, vx, vy, vz=0.0):
        """Команда швидкості в системі ENU (кадр map), м/с."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.linear.z = float(vz)
        self.cmd_vel_publisher.publish(message)

    def fail(self, message):
        self.get_logger().error(message)
        self.state = FlightState.ERROR
