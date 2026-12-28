#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Position-only Palletrone DDS sample; dry run unless --publish is explicit.

Never creates VehicleCommand messages, arms, changes mode, or manages landing.
Publishing a goal CAN move an already armed vehicle in Offboard mode.
Read Documentation/palletrone_offboard_position.md before using on a vehicle.
"""
import argparse
import math
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, required=True, help="absolute local NED X [m]")
    parser.add_argument("--y", type=float, required=True, help="absolute local NED Y [m]")
    parser.add_argument("--z", type=float, required=True, help="absolute local NED Z [m], down positive")
    parser.add_argument("--yaw", type=float, default=math.nan, help="NED yaw [rad]; default NaN holds entry heading")
    parser.add_argument("--publish", action="store_true", help="actually start ROS publishers (default: print only)")
    parser.add_argument("--goal-delay", type=float, default=0.0, help="seconds of heartbeat before first position message")
    parser.add_argument("--goal-count", type=int, default=0, help="number of goal messages; 0 repeats at 10 Hz")
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in (args.x, args.y, args.z)):
        parser.error("XYZ must be finite")
    if not (math.isnan(args.yaw) or math.isfinite(args.yaw)):
        parser.error("yaw must be finite or NaN")
    if not math.isfinite(args.goal_delay) or args.goal_delay < 0 or args.goal_count < 0:
        parser.error("goal-delay and goal-count must be nonnegative")
    print(f"local NED position={[args.x, args.y, args.z]} m, yaw={args.yaw} rad; heartbeat=10 Hz")
    if not args.publish:
        print("Dry run: no ROS imports, graph, publishers, or vehicle commands. Use --publish to send setpoints.")
        return

    # Lazy imports ensure even a machine without ROS can inspect the dry run.
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint

    rclpy.init(args=[])
    node = Node("palletrone_position_input_example")
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    mode_pub = node.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", qos)
    goal_pub = node.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos)
    start = time.monotonic()
    sent = 0

    def send():
        nonlocal sent
        # The PX4 uXRCE client translates this ROS clock to PX4 monotonic time.
        stamp = node.get_clock().now().nanoseconds // 1000
        mode = OffboardControlMode()
        mode.timestamp = stamp
        mode.position = True
        mode.velocity = mode.acceleration = mode.attitude = mode.body_rate = False
        mode.thrust_and_torque = mode.direct_actuator = False
        mode_pub.publish(mode)
        if time.monotonic() - start < args.goal_delay:
            return
        if args.goal_count and sent >= args.goal_count:
            return  # heartbeat deliberately continues after the last position message
        goal = TrajectorySetpoint()
        goal.timestamp = stamp
        goal.position = [args.x, args.y, args.z]
        goal.velocity = goal.acceleration = goal.jerk = [math.nan, math.nan, math.nan]
        goal.yaw = args.yaw
        goal.yawspeed = math.nan
        goal_pub.publish(goal)
        sent += 1

    node.create_timer(0.1, send)
    node.get_logger().info("Publishing setpoints only. Mode/arming remain under operator control.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
