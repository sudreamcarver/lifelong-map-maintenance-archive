#!/usr/bin/env python3
"""Relay TF messages while dropping selected parent->child transforms."""

import rospy
from tf2_msgs.msg import TFMessage


def _parse_drop_pairs(raw_pairs):
    pairs = set()
    for raw_pair in raw_pairs:
        text = str(raw_pair).strip()
        if not text:
            continue
        if "->" in text:
            parent, child = text.split("->", 1)
        elif ":" in text:
            parent, child = text.split(":", 1)
        else:
            rospy.logwarn("Ignoring malformed TF drop pair '%s'", text)
            continue
        pairs.add((parent.strip(), child.strip()))
    return pairs


class TfFilterRelay:
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/bag_tf")
        self.output_topic = rospy.get_param("~output_topic", "/tf")
        self.drop_pairs = _parse_drop_pairs(
            rospy.get_param("~drop_pairs", ["map->odom"]))
        self.dropped = 0
        self.forwarded = 0

        self.publisher = rospy.Publisher(
            self.output_topic, TFMessage, queue_size=100)
        self.subscriber = rospy.Subscriber(
            self.input_topic, TFMessage, self._callback, queue_size=100)

        rospy.loginfo(
            "TF filter relay %s -> %s dropping %s",
            self.input_topic,
            self.output_topic,
            sorted("%s->%s" % pair for pair in self.drop_pairs),
        )

    def _callback(self, message):
        kept = []
        for transform in message.transforms:
            pair = (transform.header.frame_id, transform.child_frame_id)
            if pair in self.drop_pairs:
                self.dropped += 1
                continue
            kept.append(transform)

        if kept:
            self.publisher.publish(TFMessage(kept))
            self.forwarded += len(kept)

        total = self.dropped + self.forwarded
        if total and total % 10000 == 0:
            rospy.loginfo(
                "TF filter forwarded=%d dropped=%d",
                self.forwarded,
                self.dropped,
            )


def main():
    rospy.init_node("tf_filter_relay")
    TfFilterRelay()
    rospy.spin()


if __name__ == "__main__":
    main()
