#!/usr/bin/env python3
"""Watches the streams an episode would record and writes their rates to a small file.

    python3 robot/stream_monitor.py --status-file FILE /topic/a /topic/b ...

Started by the service through the same ROS set-up as the recorder.  It only counts messages
(they are never decoded), so it is cheap; for camera streams it also notes when the last
complete picture (key frame) arrived.  The control page uses this to check that everything
is delivering before a recording starts.  A ROS program costs about half a processor core
on the robot's head computer even when idle, so the service runs this as a short check
(--duration) now and then instead of leaving it on.
"""
import argparse
import json
import os
import sys
import time


def h265_has_keyframe(buf):
    """True if an Annex-B H.265 chunk holds parameter sets (a decoder can start here)."""
    i = buf.find(b"\x00\x00\x01")
    while 0 <= i < len(buf) - 3:
        if (buf[i + 3] >> 1) & 0x3F == 33:            # sequence parameter set
            return True
        if i > 400:                                   # parameter sets come first, if at all
            return False
        i = buf.find(b"\x00\x00\x01", i + 3)
    return False


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--status-file", required=True)
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="measure for this long, write the result once, keep the file and exit (0 = run on)")
    ap.add_argument("topics", nargs="+")
    a = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = Node("nova_teleop_stream_monitor")
    stats = {t: {"n": 0, "bytes": 0, "last": 0.0, "key": 0.0, "type": ""} for t in a.topics}
    subscribed = set()

    def subscribe_new():
        known = dict(node.get_topic_names_and_types())
        for t in a.topics:
            if t in subscribed or t not in known:
                continue
            try:
                cls = get_message(known[t][0])
            except Exception as e:                    # message type not installed here
                stats[t]["type"] = "unknown type: %s" % e
                subscribed.add(t)
                continue
            video = known[t][0].endswith("CompressedVideo")

            def cb(raw, t=t, video=video):
                s = stats[t]
                s["n"] += 1
                s["bytes"] += len(raw)
                s["last"] = time.time()
                if video and h265_has_keyframe(bytes(raw[:600])):
                    s["key"] = s["last"]
            node.create_subscription(cls, t, cb, qos_profile_sensor_data, raw=True)
            stats[t]["type"] = known[t][0]
            subscribed.add(t)

    state = {"last_write": time.time()}

    def write():
        now = time.time()
        dt = max(now - state["last_write"], 1e-3)
        out = {"t": now, "topics": {}}
        for t, s in stats.items():
            out["topics"][t] = {"hz": round(s["n"] / dt, 1), "kb_s": round(s["bytes"] / dt / 1000, 1),
                                "age_s": round(now - s["last"], 2) if s["last"] else None,
                                "keyframe_age_s": round(now - s["key"], 2) if s["key"] else None,
                                "seen": t in subscribed and not s["type"].startswith("unknown")}
            s["n"] = s["bytes"] = 0
        tmp = a.status_file + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(out, fh)
        os.replace(tmp, a.status_file)
        state["last_write"] = now

    if a.duration > 0:                      # one-off check: settle, measure, write, leave the file
        end = time.time() + 1.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        subscribe_new()
        end = time.time() + 0.7             # let the subscriptions connect
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        for s in stats.values():
            s["n"] = s["bytes"] = 0
        state["last_write"] = time.time()
        end = time.time() + a.duration
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        write()
        return 0
    subscribe_new()
    node.create_timer(a.interval, write)
    node.create_timer(3.0, subscribe_new)
    try:
        rclpy.spin(node)          # one long spin: far cheaper than many short spin_once calls
    except KeyboardInterrupt:
        pass
    finally:
        try:
            os.remove(a.status_file)
        except OSError:
            pass


if __name__ == "__main__":
    sys.exit(main())
