#!/usr/bin/env python3
"""
Localization from the simulator's true pose, for simulation tests that are not about localization.

In simulation the robot's estimated pose can drift (the simulated base slips while turning, and the particle filter
follows the odometry), so the arm aims next to the table and grasp tests show the drift instead of what they test.
With SIM_TRUE_POSE=true this node replaces the world model's localization: it publishes the map -> odom transform so
that map -> base is the true pose the simulator publishes. This is what ROS's fake_localization does; it is a separate
node here to need no extra system package.

Robot-independent: the truth topic and the frame names are parameters. The simulator's world frame is assumed to be the
map frame, shifted by the optional ~world_to_map offset.

    rosrun robot_launch_files sim_true_pose_localization.py _truth_topic:=measurements_ground_truth

Parameters:
    ~truth_topic (str, "measurements_ground_truth"): nav_msgs/Odometry with the robot's true pose in the world frame
    ~map_frame (str, "map"), ~odom_frame (str, "odom"), ~base_frame (str, "base_footprint")
    ~world_to_map (dict x, y, yaw, all 0): where the map is in the simulator's world frame
    ~transform_tolerance (float, 0.1 s): how far ahead the transform is stamped, so that lookups at "now" find it
"""
import math

import numpy
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf.transformations import (euler_from_quaternion, inverse_matrix, quaternion_from_matrix, quaternion_matrix,
                                translation_from_matrix)


def matrix(x, y, z, quaternion):
    """4x4 homogeneous matrix of a translation and a quaternion (x, y, z, w)"""
    m = quaternion_matrix(quaternion)
    m[0:3, 3] = (x, y, z)
    return m


def map_to_odom(map_to_base, odom_to_base):
    """
    The map -> odom transform that makes map -> base equal the true pose: map->odom = map->base * (odom->base)^-1.

    Example: the robot truly at (2, 1) facing +x, odometry saying (1.5, 1) facing +x -> map->odom is a shift of (0.5, 0).

    :param map_to_base: 4x4 matrix of the true pose of the base in the map
    :param odom_to_base: 4x4 matrix of the base in the odometry frame
    :return: 4x4 matrix
    """
    return numpy.dot(map_to_base, inverse_matrix(odom_to_base))


class SimTruePoseLocalization(object):
    def __init__(self):
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.tolerance = rospy.Duration(rospy.get_param("~transform_tolerance", 0.1))
        offset = rospy.get_param("~world_to_map", {})
        yaw = offset.get("yaw", 0.0)
        # map -> world: the inverse of where the map is in the world
        self.map_to_world = inverse_matrix(matrix(offset.get("x", 0.0), offset.get("y", 0.0), 0.0,
                                                  (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))))
        self.buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buffer)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.warned = False
        rospy.Subscriber(rospy.get_param("~truth_topic", "measurements_ground_truth"), Odometry, self.on_truth,
                         queue_size=1)

    def on_truth(self, msg):
        """Publish map -> odom for the true pose in `msg`"""
        try:
            t = self.buffer.lookup_transform(self.odom_frame, self.base_frame, rospy.Time(0)).transform
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException) as e:
            if not self.warned:
                rospy.logwarn("Waiting for {} -> {}: {}".format(self.odom_frame, self.base_frame, e))
                self.warned = True
            return
        odom_to_base = matrix(t.translation.x, t.translation.y, t.translation.z,
                              (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        world_to_base = matrix(p.x, p.y, p.z, (q.x, q.y, q.z, q.w))
        result = map_to_odom(numpy.dot(self.map_to_world, world_to_base), odom_to_base)

        out = TransformStamped()
        out.header.stamp = rospy.Time.now() + self.tolerance
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.odom_frame
        x, y, z = translation_from_matrix(result)
        out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = x, y, z
        qx, qy, qz, qw = quaternion_from_matrix(result)
        out.transform.rotation.x, out.transform.rotation.y, out.transform.rotation.z, out.transform.rotation.w = \
            qx, qy, qz, qw
        self.broadcaster.sendTransform(out)


if __name__ == "__main__":
    rospy.init_node("sim_true_pose_localization")
    rospy.loginfo("Localization from the simulator's true pose (SIM_TRUE_POSE): the map pose is the true pose")
    SimTruePoseLocalization()
    rospy.spin()
