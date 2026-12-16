#!/usr/bin/env python3
"""Delete one model already present in Gazebo and publish removal truth."""

import json

import rospy
from gazebo_msgs.srv import DeleteModel
from std_msgs.msg import String


def main():
    rospy.init_node("persistent_object_removal_controller")
    model_name = rospy.get_param("~model_name", "unit_cylinder")
    remove_after = max(
        0.0, float(rospy.get_param("~remove_after", 150.0)))
    event_topic = rospy.get_param(
        "~event_topic", "/experiment/ground_truth_event")
    pose = {
        "x": float(rospy.get_param("~x", 1.78393)),
        "y": float(rospy.get_param("~y", -1.24038)),
        "z": float(rospy.get_param("~z", 0.5)),
        "yaw": float(rospy.get_param("~yaw", 0.0)),
    }
    size = {
        "x": float(rospy.get_param("~size_x", 1.0)),
        "y": float(rospy.get_param("~size_y", 1.0)),
    }
    event_pub = rospy.Publisher(event_topic, String, queue_size=10, latch=True)

    rospy.loginfo("Waiting for Gazebo delete service")
    try:
        rospy.wait_for_service("/gazebo/delete_model")
        if remove_after > 0.0:
            rospy.loginfo("Model '%s' will be removed in %.3f s",
                          model_name, remove_after)
            rospy.sleep(remove_after)
    except rospy.ROSInterruptException:
        return 0
    if rospy.is_shutdown():
        return 0

    remove = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
    try:
        response = remove(model_name)
    except rospy.ServiceException as exception:
        rospy.logerr("Delete service failed for '%s': %s",
                     model_name, exception)
        return 1
    if not response.success:
        rospy.logerr("Failed to delete '%s': %s", model_name,
                     response.status_message)
        return 1

    event_time = rospy.Time.now().to_sec()
    event = {
        "schema_version": "1.0",
        "event_id": model_name + "_persistent_removal",
        "model_name": model_name,
        "operation": "remove",
        "polarity": "removal",
        "event_time": event_time,
        "pose": pose,
        "size": size,
        "success": True,
    }
    event_pub.publish(String(data=json.dumps(event, sort_keys=True)))
    rospy.loginfo("EVENT remove model=%s pose=(%.5f, %.5f) size=(%.3f, %.3f)",
                  model_name, pose["x"], pose["y"], size["x"], size["y"])

    # Keep the latched truth publisher alive until the experiment stops.
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
