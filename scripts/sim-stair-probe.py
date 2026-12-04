"""Bounded simulation-only velocity probe; stops on tilt, fall, or target distance."""
import math
import time
import argparse
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

parser = argparse.ArgumentParser()
parser.add_argument('--speed', type=float, default=0.12)
parser.add_argument('--distance', type=float, default=0.7)
parser.add_argument('--duration', type=float, default=40)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('sim_stair_probe')
pub = node.create_publisher(Twist, '/cmd_vel', 1)
state = [None]
start = time.monotonic()
origin = None
origin_y = None
last_state_time = [0.0]
def receive(msg):
    state[0] = msg
    last_state_time[0] = time.monotonic()
node.create_subscription(Odometry, '/g1_sensor_relay/base_state', receive, 10)
settling = None
previous_speed = 0.0
previous_time = start
try:
    while time.monotonic() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        msg = state[0]
        if msg is None:
            continue
        if time.monotonic() - last_state_time[0] > 0.5:
            print('STOP stale odometry', flush=True)
            break
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        tilt = math.acos(max(-1., min(1., 1 - 2*(q.x*q.x + q.y*q.y))))
        if origin is None:
            origin = p.x
            origin_y = p.y
            print(f'start x={p.x:.3f} z={p.z:.3f}', flush=True)
        ground = min(2.4, max(0.0, math.ceil((p.x - 3.0) / 0.3) * 0.12)) if abs(p.y) < 1 else 0.0
        if p.z - ground < 0.45 or tilt > 0.45 or abs(p.y - origin_y) > 0.5:
            print(f'STOP unstable x={p.x:.3f} z={p.z:.3f} tilt={tilt:.3f}', flush=True)
            break
        if p.x - origin >= args.distance and settling is None:
            settling = time.monotonic()
            print(f'target reached; observing stop for 8 seconds x={p.x:.3f} z={p.z:.3f}', flush=True)
        if settling is not None and time.monotonic() - settling > 8:
            print('stop stability check passed', flush=True)
            break
        command = Twist()
        now = time.monotonic()
        desired = args.speed if settling is None else 0.0
        delta = 0.3 * (now - previous_time)
        previous_speed += max(-delta, min(delta, desired - previous_speed))
        previous_time = now
        command.linear.x = previous_speed
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        command.angular.z = max(-0.35, min(0.35, -1.2*yaw))
        command.linear.y = max(-0.12, min(0.12, -0.5*(p.y-origin_y)))
        pub.publish(command)
    if state[0]:
        print(f'final pose: {state[0].pose.pose}', flush=True)
finally:
    for _ in range(10):
        pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
