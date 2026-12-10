#!/usr/bin/env python3
"""Send a request to the grasp planning service (/grasp_planning) and print the best grasps.

    ros2 run grasp_planner grasp_plan_client.py --object mug 0.5 0.0 0.1
    ros2 run grasp_planner grasp_plan_client.py --object mug 0.5 0 0.1 --object earmuffs 0.4 0.2 0.1 0 0 0.707 0.707 --top 10

Each --object is: LABEL X Y Z [QX QY QZ QW], the object pose in --frame (identity rotation if omitted).
"""
import argparse
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node

from planning_interfaces.srv import GraspPlan


def object_pose(values, frame_id: str) -> TransformStamped:
    """TransformStamped from [x, y, z] or [x, y, z, qx, qy, qz, qw]."""
    x, y, z = values[:3]
    qx, qy, qz, qw = values[3:] if len(values) == 7 else (0.0, 0.0, 0.0, 1.0)
    t = TransformStamped()
    t.header.frame_id = frame_id
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = qx, qy, qz, qw
    return t


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Request ranked grasps from /grasp_planning.")
    parser.add_argument("--object", action="append", nargs="+", required=True, metavar="LABEL X Y Z [QX QY QZ QW]",
                        help="object label and pose; repeat for several objects")
    parser.add_argument("--frame", default="base_link", help="frame of the object poses (default: base_link)")
    parser.add_argument("--top", type=int, default=5, help="number of grasps to print (default: 5, 0 = all)")
    parser.add_argument("--timeout", type=float, default=10.0, help="seconds to wait for the service (default: 10)")
    args = parser.parse_args(argv)

    labels, poses = [], []
    for obj in args.object:
        label, values = obj[0], obj[1:]
        if len(values) not in (3, 7):
            parser.error(f"--object {' '.join(obj)}: expected LABEL X Y Z [QX QY QZ QW]")
        try:
            values = [float(v) for v in values]
        except ValueError:
            parser.error(f"--object {' '.join(obj)}: the pose values must be numbers")
        labels.append(label)
        poses.append(object_pose(values, args.frame))
    return args, labels, poses


def main():
    args, labels, poses = parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node("grasp_plan_client")
    logger = node.get_logger()
    try:
        client = node.create_client(GraspPlan, "grasp_planning")
        if not client.wait_for_service(timeout_sec=args.timeout):
            logger.error("/grasp_planning not available: is the grasp planner launched? "
                         "(ros2 launch grasp_planner grasp_planner.launch.py)")
            return 1

        request = GraspPlan.Request()
        request.labels = labels
        request.w_h_objs = poses

        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future)
        response = future.result()

        if not response.success:
            logger.error(f"No grasps: {response.message}")
            return 1
        if response.message:
            logger.warn(response.message)  # e.g. skipped objects

        shown = response.grasps if args.top <= 0 else response.grasps[:args.top]
        logger.info(f"{len(response.grasps)} grasps, best first (showing {len(shown)}):")
        for rank, grasp in enumerate(shown, start=1):
            p = grasp.w_h_ee.transform.translation
            q = grasp.w_h_ee.transform.rotation
            logger.info(
                f"  #{rank} {grasp.info.label} (object {grasp.info.object_id}) grasp_id={grasp.info.grasp_id} "
                f"score={grasp.score:.2f} mode={grasp.grasp_mode} "
                f"pos=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) quat_xyzw=({q.x:.3f}, {q.y:.3f}, {q.z:.3f}, {q.w:.3f}) "
                f"in {grasp.w_h_ee.header.frame_id}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
