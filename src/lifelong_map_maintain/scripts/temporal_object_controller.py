#!/usr/bin/env python3
"""Spawn one deterministic Gazebo obstacle and optionally remove it later."""

import pathlib

import rospy
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler
import json


def main():
    rospy.init_node("temporal_object_controller")
    model_name = rospy.get_param("~model_name", "temporal_test_box")
    model_file = pathlib.Path(rospy.get_param("~model_file"))
    spawn_after = max(0.0, float(rospy.get_param("~spawn_after", 5.0)))
    lifetime = float(rospy.get_param("~lifetime", 20.0))
    reference_frame = rospy.get_param("~reference_frame", "world")
    event_topic = rospy.get_param(
        "~event_topic", "/experiment/ground_truth_event")
    size_x = float(rospy.get_param("~size_x", 0.5))
    size_y = float(rospy.get_param("~size_y", 0.5))
    event_pub = rospy.Publisher(event_topic, String, queue_size=10, latch=True)

    pose = Pose()
    pose.position.x = float(rospy.get_param("~x", -2.5))
    pose.position.y = float(rospy.get_param("~y", 2.0))
    pose.position.z = float(rospy.get_param("~z", 0.0))
    yaw = float(rospy.get_param("~yaw", 0.0))
    quaternion = quaternion_from_euler(0.0, 0.0, yaw)
    pose.orientation.x, pose.orientation.y = quaternion[0], quaternion[1]
    pose.orientation.z, pose.orientation.w = quaternion[2], quaternion[3]

    if not model_file.is_file():
        rospy.logfatal("Temporal object model does not exist: %s", model_file)
        return 2
    model_xml = model_file.read_text(encoding="utf-8")

    rospy.loginfo("Waiting for Gazebo spawn service")
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    if spawn_after > 0.0:
        rospy.loginfo("Temporal object '%s' will appear in %.3f s",
                      model_name, spawn_after)
        rospy.sleep(spawn_after)
    if rospy.is_shutdown():
        return 0

    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    response = spawn(model_name, model_xml, "", pose, reference_frame)
    if not response.success:
        rospy.logerr("Failed to spawn '%s': %s", model_name,
                     response.status_message)
        return 1
    spawn_time = rospy.Time.now().to_sec()
    event_pub.publish(String(data=json.dumps({
        "schema_version": "1.0",
        "event_id": model_name + "_spawn",
        "model_name": model_name,
        "operation": "spawn",
        "polarity": "addition",
        "event_time": spawn_time,
        "pose": {"x": pose.position.x, "y": pose.position.y,
                 "z": pose.position.z, "yaw": yaw},
        "size": {"x": size_x, "y": size_y},
        "success": True,
    }, sort_keys=True)))
    rospy.loginfo("EVENT spawn model=%s pose=(%.3f, %.3f, %.3f) yaw=%.3f",
                  model_name, pose.position.x, pose.position.y,
                  pose.position.z, yaw)

    # A negative lifetime makes this a persistent structural addition.
    if lifetime < 0.0:
        rospy.loginfo("Temporal object '%s' is persistent", model_name)
        rospy.spin()
        return 0

    rospy.loginfo("Temporal object '%s' will disappear in %.3f s",
                  model_name, lifetime)
    rospy.sleep(lifetime)
    if rospy.is_shutdown():
        return 0
    rospy.wait_for_service("/gazebo/delete_model")
    remove = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
    response = remove(model_name)
    if not response.success:
        rospy.logerr("Failed to delete '%s': %s", model_name,
                     response.status_message)
        return 1
    event_pub.publish(String(data=json.dumps({
        "schema_version": "1.0",
        "event_id": model_name + "_delete",
        "model_name": model_name,
        "operation": "delete",
        "polarity": "addition",
        "event_time": rospy.Time.now().to_sec(),
        "pose": {"x": pose.position.x, "y": pose.position.y,
                 "z": pose.position.z, "yaw": yaw},
        "size": {"x": size_x, "y": size_y},
        "success": True,
    }, sort_keys=True)))
    rospy.loginfo("EVENT delete model=%s", model_name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
