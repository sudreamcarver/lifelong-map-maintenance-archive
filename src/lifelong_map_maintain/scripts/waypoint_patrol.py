#!/usr/bin/env python3
"""Run a deterministic, repeatable move_base waypoint patrol."""

import json
import math
import os
import pathlib
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler


STATE_NAMES = {
    GoalStatus.PENDING: "PENDING",
    GoalStatus.ACTIVE: "ACTIVE",
    GoalStatus.PREEMPTED: "PREEMPTED",
    GoalStatus.SUCCEEDED: "SUCCEEDED",
    GoalStatus.ABORTED: "ABORTED",
    GoalStatus.REJECTED: "REJECTED",
    GoalStatus.PREEMPTING: "PREEMPTING",
    GoalStatus.RECALLING: "RECALLING",
    GoalStatus.RECALLED: "RECALLED",
    GoalStatus.LOST: "LOST",
}


class WaypointPatrol:
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.action_name = rospy.get_param("~move_base_action", "/move_base")
        self.start_delay = max(0.0, float(
            rospy.get_param("~start_delay", 5.0)))
        self.server_timeout = max(0.1, float(
            rospy.get_param("~server_timeout", 60.0)))
        self.goal_timeout = max(0.1, float(
            rospy.get_param("~goal_timeout", 60.0)))
        self.dwell_time = max(0.0, float(
            rospy.get_param("~dwell_time", 3.0)))
        self.loop = bool(rospy.get_param("~loop", True))
        self.max_cycles = max(0, int(rospy.get_param("~max_cycles", 0)))
        self.continue_on_failure = bool(
            rospy.get_param("~continue_on_failure", True))
        target_x = float(rospy.get_param("~target_x", 0.0))
        target_y = float(rospy.get_param("~target_y", 0.0))
        values = rospy.get_param("~waypoints", [])
        if values:
            self.waypoints = self.load_waypoints(values)
        else:
            self.waypoints = self.load_offsets(
                rospy.get_param("~waypoint_offsets", []),
                target_x, target_y)
        self.publisher = rospy.Publisher(
            "/experiment/patrol_status", String, queue_size=20, latch=True)
        self.client = actionlib.SimpleActionClient(
            self.action_name, MoveBaseAction)
        self.event_path = None
        result_dir = str(rospy.get_param("~result_dir", "")).strip()
        if result_dir:
            directory = pathlib.Path(result_dir).expanduser().resolve()
            directory.mkdir(parents=True, exist_ok=True)
            self.event_path = directory / "patrol_events.jsonl"
            self.event_path.touch(exist_ok=False)
        rospy.on_shutdown(self.client.cancel_all_goals)

    @staticmethod
    def load_waypoints(values):
        if not isinstance(values, list) or not values:
            raise ValueError("~waypoints must be a non-empty YAML list")
        result = []
        for index, value in enumerate(values):
            if not isinstance(value, dict) or "x" not in value or "y" not in value:
                raise ValueError(
                    "waypoint {} must contain x and y".format(index))
            result.append({
                "name": str(value.get("name", "waypoint_{}".format(index))),
                "x": float(value["x"]),
                "y": float(value["y"]),
                "yaw": float(value.get("yaw", 0.0)),
            })
        return result

    @staticmethod
    def load_offsets(values, target_x, target_y):
        if not isinstance(values, list) or not values:
            raise ValueError(
                "~waypoints or ~waypoint_offsets must be a non-empty list")
        result = []
        for index, value in enumerate(values):
            if not isinstance(value, dict) or "dx" not in value or "dy" not in value:
                raise ValueError(
                    "waypoint offset {} must contain dx and dy".format(index))
            dx, dy = float(value["dx"]), float(value["dy"])
            # By default the robot faces from the observation point toward
            # the target object.
            yaw = float(value.get("yaw", math.atan2(-dy, -dx)))
            result.append({
                "name": str(value.get("name", "waypoint_{}".format(index))),
                "x": target_x + dx,
                "y": target_y + dy,
                "yaw": yaw,
            })
        return result

    def emit(self, event, **values):
        record = {
            "schema_version": "1.0",
            "event": event,
            "event_time": rospy.Time.now().to_sec(),
        }
        record.update(values)
        payload = json.dumps(record, sort_keys=True)
        self.publisher.publish(String(data=payload))
        if self.event_path is not None:
            with self.event_path.open("a", encoding="utf-8") as stream:
                stream.write(payload + "\n")
                stream.flush()
                os.fsync(stream.fileno())

    def make_goal(self, waypoint):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = waypoint["x"]
        goal.target_pose.pose.position.y = waypoint["y"]
        quaternion = quaternion_from_euler(0.0, 0.0, waypoint["yaw"])
        goal.target_pose.pose.orientation.x = quaternion[0]
        goal.target_pose.pose.orientation.y = quaternion[1]
        goal.target_pose.pose.orientation.z = quaternion[2]
        goal.target_pose.pose.orientation.w = quaternion[3]
        return goal

    def run(self):
        rospy.loginfo("Waiting up to %.1f s for move_base action '%s'",
                      self.server_timeout, self.action_name)
        # A newly launched Gazebo may publish its first /clock sample with a
        # large value.  A single ROS-time timeout can therefore expire
        # immediately (for example, 0 -> 171 s).  Bound the overall wait with
        # monotonic wall time and use short ROS-time probes instead.
        deadline = time.monotonic() + self.server_timeout
        server_ready = False
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.client.wait_for_server(rospy.Duration(1.0)):
                server_ready = True
                break
        if not server_ready:
            rospy.logfatal("move_base action is unavailable: %s",
                           self.action_name)
            self.emit("server_timeout", action=self.action_name)
            return 2
        self.emit("patrol_ready", waypoint_count=len(self.waypoints))
        if self.start_delay:
            rospy.loginfo("Automatic patrol starts in %.1f simulation seconds",
                          self.start_delay)
            try:
                rospy.sleep(self.start_delay)
            except rospy.ROSInterruptException:
                return 0

        cycle = 0
        while not rospy.is_shutdown():
            cycle += 1
            self.emit("cycle_started", cycle=cycle)
            for index, waypoint in enumerate(self.waypoints):
                if rospy.is_shutdown():
                    return 0
                self.emit(
                    "goal_started", cycle=cycle, waypoint_index=index,
                    waypoint=waypoint)
                self.client.send_goal(self.make_goal(waypoint))
                completed = self.client.wait_for_result(
                    rospy.Duration(self.goal_timeout))
                if not completed:
                    self.client.cancel_goal()
                    # The formal runner stops after the target session count.
                    # wait_for_result then returns false because ROS is
                    # shutting down, which is not a navigation timeout.
                    if rospy.is_shutdown():
                        self.emit(
                            "goal_cancelled_shutdown", cycle=cycle,
                            waypoint_index=index, waypoint=waypoint)
                        return 0
                    self.emit(
                        "goal_timeout", cycle=cycle, waypoint_index=index,
                        waypoint=waypoint, timeout=self.goal_timeout)
                    rospy.logwarn("Patrol goal '%s' timed out",
                                  waypoint["name"])
                    if not self.continue_on_failure:
                        return 3
                    continue

                state = self.client.get_state()
                state_name = STATE_NAMES.get(state, str(state))
                self.emit(
                    "goal_finished", cycle=cycle, waypoint_index=index,
                    waypoint=waypoint, state=state_name,
                    success=(state == GoalStatus.SUCCEEDED))
                if state != GoalStatus.SUCCEEDED:
                    rospy.logwarn("Patrol goal '%s' finished as %s",
                                  waypoint["name"], state_name)
                    if not self.continue_on_failure:
                        return 4
                    continue
                rospy.loginfo("Patrol reached '%s' (%.2f, %.2f, %.1f deg)",
                              waypoint["name"], waypoint["x"], waypoint["y"],
                              math.degrees(waypoint["yaw"]))
                if self.dwell_time:
                    try:
                        rospy.sleep(self.dwell_time)
                    except rospy.ROSInterruptException:
                        return 0
            self.emit("cycle_finished", cycle=cycle)
            if not self.loop or (self.max_cycles and cycle >= self.max_cycles):
                self.emit("patrol_finished", cycles=cycle)
                return 0
        return 0


def main():
    rospy.init_node("waypoint_patrol")
    try:
        patrol = WaypointPatrol()
    except (KeyError, TypeError, ValueError, OSError) as exception:
        rospy.logfatal("Invalid waypoint patrol configuration: %s", exception)
        return 1
    return patrol.run()


if __name__ == "__main__":
    raise SystemExit(main())
