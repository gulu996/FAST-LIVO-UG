#!/usr/bin/env python3
"""Observe existing ROS topics only. No serial access or parameter writes."""
import copy
import hashlib
import io
import json
from pathlib import Path
import threading
import time

import rospy
from sensor_time_msgs.msg import RawSerialFrame
from uwb_serial_driver.msg import UwbRangeArray


def canonical_bytes(message):
    message = copy.deepcopy(message)
    message.header.seq = 0  # ROS publisher transport counter is not device sequence.
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


class TopicAudit:
    def __init__(self):
        self.root = Path(rospy.get_param("~run_dir"))
        self.root.mkdir(parents=True, exist_ok=True)
        self.stream = (self.root / "ros_messages.jsonl").open("x", buffering=1)
        self.lock = threading.Lock()
        self.closed = False
        self.counts, self.first, self.last = {}, {}, {}
        self.hashes = {"/uwb/ranges": [], "/uwb/backend_ranges": []}
        self.types = {}
        self.subscribers = []
        for topic, cls in (("/uwb/raw", RawSerialFrame), ("/uwb/ranges", UwbRangeArray),
                           ("/uwb/backend_ranges", UwbRangeArray)):
            self.types[topic] = dict(type=cls._type, md5=cls._md5sum)
            self.subscribers.append(rospy.Subscriber(topic, cls, self.callback, topic, queue_size=2000))
        rospy.on_shutdown(self.close)

    def callback(self, message, topic):
        now = time.monotonic_ns()
        data = canonical_bytes(message)
        with self.lock:
            if self.closed:
                return
            self.counts[topic] = self.counts.get(topic, 0) + 1
            self.first.setdefault(topic, now)
            self.last[topic] = now
            if topic in self.hashes:
                self.hashes[topic].append(hashlib.sha256(data).hexdigest())
            row = dict(topic=topic, observed_monotonic_ns=now, serialized_hex=data.hex())
            self.stream.write(json.dumps(row) + "\n")

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.stream.close()
            summary = dict(types=self.types, counts=self.counts,
                           hz={topic: (count - 1) * 1e9 / max(1, self.last[topic] - self.first[topic])
                               for topic, count in self.counts.items()},
                           ranges_backend_identical=(bool(self.hashes["/uwb/ranges"])
                               and self.hashes["/uwb/ranges"] == self.hashes["/uwb/backend_ranges"]))
            with (self.root / "ros_topics.json").open("x") as stream:
                json.dump(summary, stream, indent=2)


if __name__ == "__main__":
    rospy.init_node("uwb3_topic_audit")
    audit = TopicAudit()
    rospy.spin()
