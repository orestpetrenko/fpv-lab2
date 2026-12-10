import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node("scan_probe")
box = []
node.create_subscription(LaserScan, "/scan", box.append, qos_profile_sensor_data)
while not box:
    rclpy.spin_once(node, timeout_sec=1.0)
scan = box[0]

sectors = {}
for i, r in enumerate(scan.ranges):
    if not math.isfinite(r) or r < scan.range_min:
        continue
    deg = math.degrees(scan.angle_min + i * scan.angle_increment)
    deg = (deg + 180.0) % 360.0 - 180.0
    key = int(round(deg / 45.0)) * 45
    if key == -180:
        key = 180
    sectors[key] = min(sectors.get(key, 99.0), r)

names = {
    0: "+x (схід)",
    45: "+x +y",
    90: "+y (північ)",
    135: "-x +y",
    180: "-x (ЦІЛЬ, захід)",
    -135: "-x -y",
    -90: "-y (південь)",
    -45: "+x -y",
}
print("frame:", scan.header.frame_id, " range_max:", scan.range_max)
for key in (180, 135, -135, 90, -90, 45, -45, 0):
    value = sectors.get(key)
    text = "вільно" if value is None else f"{value:.2f} м"
    print(f"{key:>5} град  {names[key]:<18} {text}")

node.destroy_node()
rclpy.shutdown()
