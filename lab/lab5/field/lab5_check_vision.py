"""Read-only, 12-second Lab 5 vision check for ROS 2 Humble."""
import argparse
import math
import statistics
import time
from collections import Counter

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def describe(ages):
    if not ages:
        return "no messages"
    return f"min {min(ages):.3f}, median {statistics.median(ages):.3f}, max {max(ages):.3f} s"


def run(stage, tag, check_stream=False):
    node = rclpy.create_node("lab5_stationary_vision_check")
    start_stamp = None
    start_wall = end_wall = last_accepted = 0
    sources = Counter()
    tag_ages = {}
    fresh_times = []
    fresh_until = []
    image_ages = {}
    info_ages = {}
    image_frames = set()
    info_frames = set()

    def observing():
        return start_stamp is not None and time.monotonic() <= end_wall

    def age(ns):
        return (node.get_clock().now().nanoseconds - ns) / 1e9

    def on_tf(msg):
        nonlocal last_accepted
        if not observing():
            return
        for tf in msg.transforms:
            if tf.child_frame_id.lstrip("/") != tag:
                continue
            parent = tf.header.frame_id.lstrip("/")
            sources[parent] += 1
            if parent != "camera":
                continue
            ns = stamp_ns(tf.header)
            delay = age(ns)
            tag_ages.setdefault(ns, delay)
            t, q = tf.transform.translation, tf.transform.rotation
            finite = all(math.isfinite(v) for v in (t.x, t.y, t.z, q.x, q.y, q.z, q.w))
            if (ns > last_accepted and -0.05 <= delay <= 0.35 and finite
                    and t.z > 0 and math.hypot(q.x, q.y, q.z, q.w) >= 1e-9):
                arrival = time.monotonic()
                fresh_times.append(arrival)
                fresh_until.append(arrival + max(0.0, 0.35 - max(0.0, delay)))
                last_accepted = ns

    def capture(msg, ages, frames):
        if observing():
            ns = stamp_ns(msg.header)
            ages.setdefault(ns, age(ns))
            frames.add(msg.header.frame_id)

    try:
        if stage == "tag":
            node.create_subscription(TFMessage, "/tf", on_tf, qos_profile_sensor_data)
        else:
            image_topic = "/camera/image_raw" if stage == "raw" else "/camera/image_rect"
            node.create_subscription(Image, image_topic,
                                     lambda msg: capture(msg, image_ages, image_frames), qos_profile_sensor_data)
            node.create_subscription(CameraInfo, "/camera/camera_info",
                                     lambda msg: capture(msg, info_ages, info_frames), qos_profile_sensor_data)
        warmup = time.monotonic() + 2
        while time.monotonic() < warmup:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f"Measuring {stage} for 12 seconds ...", flush=True)
        start_stamp = last_accepted = node.get_clock().now().nanoseconds
        start_wall = time.monotonic()
        end_wall = start_wall + 12
        while time.monotonic() < end_wall:
            rclpy.spin_once(node, timeout_sec=0.05)

        if stage == "tag":
            print(f"Tag {tag} parent frames (message counts): {dict(sources)}")
            print(f"Distinct camera -> {tag} stamps: {len(tag_ages)}; age: {describe(tag_ages.values())}")
            print(f"Fresh increasing frames in 12 s: {len(fresh_times)}")
            boundaries = [start_wall, *fresh_times, end_wall]
            gap = max(b - a for a, b in zip(boundaries, boundaries[1:]))
            print(f"Longest interval without a fresh frame, including window edges: {gap:.2f} s")
            if check_stream:
                if len(fresh_times) < 2:
                    print("NO STREAM: keep the whole test tag visible and check the sensor log.")
                    return 1
                # The last accepted observation continues to be usable until its capture is 0.35 s old.
                # Test from the first fresh frame and report actual loss of coverage between observations.
                lost = max([0.0, end_wall - fresh_until[-1]] +
                           [start - end for start, end in zip(fresh_times[1:], fresh_until)])
                print(f"Longest gap after the previous tag measurement expired: {lost:.2f} s")
                if lost > 0.0 or fresh_times[0] - start_wall > 0.35:
                    print("INTERMITTENT: the route could enter WAIT_TARGET with the stationary tag in view.")
                    return 1
                print("TAG STREAM OK")
            return 0 if fresh_times else 1

        pairs = len(image_ages.keys() & info_ages.keys())
        print(f"{image_topic}: {len(image_ages)} distinct stamps; frames {sorted(image_frames)}; age: {describe(image_ages.values())}")
        print(f"/camera/camera_info: {len(info_ages)} distinct stamps; frames {sorted(info_frames)}; age: {describe(info_ages.values())}")
        print(f"Image and CameraInfo with exactly the same stamp in this window: {pairs}")
        return 0 if pairs else 1
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("tag", "raw", "rect"), default="tag")
    parser.add_argument("--tag", choices=("1", "2", "3"), default="1", help="Tag ID for the tag stage")
    parser.add_argument("--check-stream", action="store_true", help="Check continuity against the route's 0.35 s observation lifetime")
    args = parser.parse_args()
    rclpy.init(args=[])
    try:
        return run(args.stage, args.tag, args.check_stream)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
