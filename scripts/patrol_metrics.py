#!/usr/bin/env python3
import json
import math
import os
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray

from eas_5022231170.msg import ObstacleStatus


class PatrolMetrics:
    def __init__(self):
        rospy.init_node("patrol_metrics", anonymous=False)

        self.summary_output = rospy.get_param("~summary_output", "")
        self.min_path_step = float(rospy.get_param("~min_path_step", 0.04))

        self.amcl_path = Path()
        self.amcl_path.header.frame_id = "map"
        self.odom_path = Path()
        self.odom_path.header.frame_id = "odom"

        self.amcl_distance = 0.0
        self.odom_distance = 0.0
        self.prev_amcl = None
        self.prev_odom = None

        self.min_obstacle_seen = float("inf")
        self.warning_events = 0
        self.danger_events = 0
        self.last_safety_level = "SAFE"

        self.mission_start_time = None
        self.latest_mission_payload = None

        self.amcl_path_pub = rospy.Publisher("/patrol_path_amcl", Path, queue_size=5)
        self.odom_path_pub = rospy.Publisher("/patrol_path_odom", Path, queue_size=5)
        self.marker_pub = rospy.Publisher("/patrol_waypoints_markers", MarkerArray, queue_size=5, latch=True)

        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self._amcl_cb, queue_size=20)
        rospy.Subscriber("/odom", Odometry, self._odom_cb, queue_size=20)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self._obstacle_cb, queue_size=20)
        rospy.Subscriber("/patrol_status", String, self._status_cb, queue_size=10)

        rospy.loginfo("patrol_metrics active (publishing /patrol_path_amcl, /patrol_path_odom, /patrol_waypoints_markers)")

    def _amcl_cb(self, msg):
        pos = msg.pose.pose.position
        if self.prev_amcl is not None:
            step = math.hypot(pos.x - self.prev_amcl[0], pos.y - self.prev_amcl[1])
            if step < self.min_path_step:
                return
            self.amcl_distance += step

        self.prev_amcl = (pos.x, pos.y)
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = "map"
        ps.pose = msg.pose.pose
        self.amcl_path.header.stamp = msg.header.stamp
        self.amcl_path.poses.append(ps)
        self.amcl_path_pub.publish(self.amcl_path)

    def _odom_cb(self, msg):
        pos = msg.pose.pose.position
        if self.prev_odom is not None:
            step = math.hypot(pos.x - self.prev_odom[0], pos.y - self.prev_odom[1])
            if step < self.min_path_step:
                return
            self.odom_distance += step

        self.prev_odom = (pos.x, pos.y)
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = "odom"
        ps.pose = msg.pose.pose
        self.odom_path.header.stamp = msg.header.stamp
        self.odom_path.poses.append(ps)
        self.odom_path_pub.publish(self.odom_path)

    def _obstacle_cb(self, msg):
        if msg.min_distance < self.min_obstacle_seen:
            self.min_obstacle_seen = msg.min_distance
        if msg.safety_level != self.last_safety_level:
            if msg.safety_level == "WARNING":
                self.warning_events += 1
            elif msg.safety_level == "DANGER":
                self.danger_events += 1
            self.last_safety_level = msg.safety_level

    def _publish_markers(self, payload):
        waypoints = payload.get("waypoints", [])
        results_by_idx = {r["index"]: r for r in payload.get("results", [])}
        current_idx = payload.get("current_index", 0)
        state = payload.get("state", "")

        arr = MarkerArray()
        now = rospy.Time.now()

        for wp in waypoints:
            idx = wp["index"]
            res = results_by_idx.get(idx)

            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = now
            sphere.ns = "patrol_points"
            sphere.id = idx
            sphere.type = Marker.CYLINDER
            sphere.action = Marker.ADD
            sphere.pose.position.x = wp["x"]
            sphere.pose.position.y = wp["y"]
            sphere.pose.position.z = 0.05
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.28
            sphere.scale.y = 0.28
            sphere.scale.z = 0.10
            sphere.color.a = 0.85

            if res is not None:
                if res["reached"]:
                    sphere.color.r, sphere.color.g, sphere.color.b = (0.15, 0.78, 0.28)
                else:
                    sphere.color.r, sphere.color.g, sphere.color.b = (0.88, 0.20, 0.20)
            elif idx == current_idx and state in ("NAVIGATING", "RETURNING_HOME"):
                sphere.color.r, sphere.color.g, sphere.color.b = (0.95, 0.72, 0.10)
            elif wp.get("is_home"):
                sphere.color.r, sphere.color.g, sphere.color.b = (0.55, 0.25, 0.85)
            else:
                sphere.color.r, sphere.color.g, sphere.color.b = (0.15, 0.48, 0.88)

            arr.markers.append(sphere)

            label = Marker()
            label.header.frame_id = "map"
            label.header.stamp = now
            label.ns = "patrol_labels"
            label.id = 100 + idx
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = wp["x"]
            label.pose.position.y = wp["y"]
            label.pose.position.z = 0.35
            label.pose.orientation.w = 1.0
            label.scale.z = 0.22
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            tag = "HOME" if wp.get("is_home") else f"WP{idx}"
            label.text = f"{tag}: {wp['room']}"
            arr.markers.append(label)

        self.marker_pub.publish(arr)

    def _status_cb(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return

        self.latest_mission_payload = payload
        state = payload.get("state", "")

        if state == "STARTING":
            self.mission_start_time = payload.get("timestamp", rospy.Time.now().to_sec())
            self.amcl_path.poses = []
            self.odom_path.poses = []
            self.amcl_distance = 0.0
            self.odom_distance = 0.0
            self.prev_amcl = None
            self.prev_odom = None
            self.min_obstacle_seen = float("inf")
            self.warning_events = 0
            self.danger_events = 0

        self._publish_markers(payload)

        if state == "COMPLETED":
            end_time = payload.get("timestamp", rospy.Time.now().to_sec())
            total_sec = end_time - self.mission_start_time if self.mission_start_time else 0.0
            summary = {
                "total_duration_sec": round(total_sec, 2),
                "amcl_path_length_m": round(self.amcl_distance, 3),
                "odom_path_length_m": round(self.odom_distance, 3),
                "min_obstacle_distance_m": round(self.min_obstacle_seen, 3)
                if math.isfinite(self.min_obstacle_seen)
                else None,
                "warning_events": self.warning_events,
                "danger_events": self.danger_events,
                "results": payload.get("results", []),
            }
            rospy.loginfo(
                "Mission metrics: duration=%.1f s, AMCL dist=%.2f m, Odom dist=%.2f m, min_obs=%.2f m",
                summary["total_duration_sec"],
                summary["amcl_path_length_m"],
                summary["odom_path_length_m"],
                summary["min_obstacle_distance_m"] or -1.0,
            )
            if self.summary_output:
                out_dir = os.path.dirname(self.summary_output)
                if out_dir and not os.path.exists(out_dir):
                    os.makedirs(out_dir)
                with open(self.summary_output, "w", encoding="utf-8") as fh:
                    json.dump(summary, fh, indent=2)
                rospy.loginfo("Saved mission summary to %s", self.summary_output)


if __name__ == "__main__":
    try:
        PatrolMetrics()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
