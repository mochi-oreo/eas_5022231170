#!/usr/bin/env python3
import json
import threading
import rospy
import actionlib
from std_msgs.msg import String
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus
from tf.transformations import quaternion_from_euler

from eas_5022231170.msg import ObstacleStatus
from eas_5022231170.srv import StartPatrol, StartPatrolResponse


class MissionManager:
    def __init__(self):
        rospy.init_node("mission_manager", anonymous=False)

        self.auto_start = bool(rospy.get_param("~auto_start", True))
        self.start_delay = float(rospy.get_param("~start_delay", 5.0))
        self.pause_sec = float(rospy.get_param("/waypoint_pause_sec", 1.5))
        self.goal_timeout = float(rospy.get_param("/goal_timeout_sec", 120.0))

        self.status_pub = rospy.Publisher("/patrol_status", String, queue_size=10, latch=True)
        self.amcl_received = False
        self.latest_obstacle = None
        self.mission_active = False
        self.mission_lock = threading.Lock()
        self.cancel_requested = False

        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self._amcl_cb, queue_size=5)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self._obstacle_cb, queue_size=10)

        self.move_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("mission_manager waiting for move_base action server...")
        self.move_client.wait_for_server()
        rospy.loginfo("Connected to move_base action server.")

        self.clear_costmaps = None
        try:
            rospy.wait_for_service("/move_base/clear_costmaps", timeout=5.0)
            self.clear_costmaps = rospy.ServiceProxy("/move_base/clear_costmaps", Empty)
        except rospy.ROSException:
            rospy.logwarn("Service /move_base/clear_costmaps unavailable; continuing without it.")

        self.patrol_srv = rospy.Service("/start_patrol", StartPatrol, self.handle_start_patrol)
        rospy.loginfo("Service /start_patrol ready.")

        if self.auto_start:
            threading.Thread(target=self._auto_start_worker, daemon=True).start()

    def _amcl_cb(self, _msg):
        self.amcl_received = True

    def _obstacle_cb(self, msg):
        self.latest_obstacle = msg

    def _load_waypoints_from_param(self):
        raw_points = rospy.get_param("/patrol_points", [])
        home_raw = rospy.get_param("/home_point", None)
        return_home = bool(rospy.get_param("/return_to_start", True))

        waypoints = []
        for idx, pt in enumerate(raw_points):
            waypoints.append(
                {
                    "index": idx + 1,
                    "room": str(pt.get("room", f"Titik {idx + 1}")),
                    "x": float(pt["x"]),
                    "y": float(pt["y"]),
                    "yaw": float(pt.get("yaw", 0.0)),
                    "is_home": False,
                }
            )

        if return_home and home_raw is not None:
            waypoints.append(
                {
                    "index": len(waypoints) + 1,
                    "room": str(home_raw.get("room", "Titik Awal")),
                    "x": float(home_raw["x"]),
                    "y": float(home_raw["y"]),
                    "yaw": float(home_raw.get("yaw", 0.0)),
                    "is_home": True,
                }
            )
        return waypoints

    def _publish_status(self, state, current_idx, waypoints, results, note=""):
        payload = {
            "timestamp": rospy.Time.now().to_sec(),
            "state": state,
            "current_index": current_idx,
            "note": note,
            "waypoints": waypoints,
            "results": results,
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

    def _build_goal(self, wp):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = wp["x"]
        goal.target_pose.pose.position.y = wp["y"]
        goal.target_pose.pose.position.z = 0.0

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, wp["yaw"])
        goal.target_pose.pose.orientation.x = qx
        goal.target_pose.pose.orientation.y = qy
        goal.target_pose.pose.orientation.z = qz
        goal.target_pose.pose.orientation.w = qw
        return goal

    def _navigate_single_waypoint(self, wp):
        max_attempts = 2
        for attempt in range(1, max_attempts + 1):
            if rospy.is_shutdown() or self.cancel_requested:
                return False, "CANCELLED", attempt

            goal = self._build_goal(wp)
            rospy.loginfo(
                "Sending goal #%d (%s): x=%.2f, y=%.2f, yaw=%.2f rad (attempt %d/%d)",
                wp["index"],
                wp["room"],
                wp["x"],
                wp["y"],
                wp["yaw"],
                attempt,
                max_attempts,
            )
            self.move_client.send_goal(goal)
            finished = self.move_client.wait_for_result(rospy.Duration(self.goal_timeout))

            if not finished:
                self.move_client.cancel_goal()
                rospy.logwarn("Goal #%d timed out after %.1f s.", wp["index"], self.goal_timeout)
                state_label = "TIMEOUT"
            else:
                state = self.move_client.get_state()
                if state == GoalStatus.SUCCEEDED:
                    return True, "SUCCEEDED", attempt
                state_label = f"STATUS_{state}"
                rospy.logwarn("Goal #%d did not succeed (%s).", wp["index"], state_label)

            if attempt < max_attempts and self.clear_costmaps is not None:
                try:
                    rospy.loginfo("Clearing costmaps before retry.")
                    self.clear_costmaps()
                    rospy.sleep(1.0)
                except rospy.ServiceException as exc:
                    rospy.logwarn("Failed to clear costmaps: %s", exc)

        return False, state_label, max_attempts

    def _run_patrol(self, waypoints):
        with self.mission_lock:
            self.mission_active = True
            self.cancel_requested = False

        results = []
        mission_start = rospy.Time.now().to_sec()
        self._publish_status("STARTING", 0, waypoints, results, "Patrol mission initialized.")

        for wp in waypoints:
            if rospy.is_shutdown() or self.cancel_requested:
                break

            phase = "RETURNING_HOME" if wp["is_home"] else "NAVIGATING"
            self._publish_status(phase, wp["index"], waypoints, results, f"Heading to {wp['room']}")

            wp_start = rospy.Time.now().to_sec()
            ok, outcome, attempts = self._navigate_single_waypoint(wp)
            wp_duration = rospy.Time.now().to_sec() - wp_start

            obs_dist = self.latest_obstacle.min_distance if self.latest_obstacle else -1.0
            entry = {
                "index": wp["index"],
                "room": wp["room"],
                "x": wp["x"],
                "y": wp["y"],
                "yaw": wp["yaw"],
                "is_home": wp["is_home"],
                "reached": ok,
                "outcome": outcome,
                "attempts": attempts,
                "duration_sec": round(wp_duration, 2),
                "nearest_obstacle_at_arrival_m": round(obs_dist, 3),
            }
            results.append(entry)

            rospy.loginfo(
                "Waypoint #%d (%s): %s in %.1f s (attempts=%d)",
                wp["index"],
                wp["room"],
                "TERCAPAI" if ok else "GAGAL",
                wp_duration,
                attempts,
            )

            self._publish_status(
                "REACHED" if ok else "FAILED",
                wp["index"],
                waypoints,
                results,
                f"{wp['room']}: {outcome}",
            )

            if ok and not wp["is_home"] and self.pause_sec > 0.0:
                rospy.sleep(self.pause_sec)

        total_time = rospy.Time.now().to_sec() - mission_start
        reached_count = sum(1 for r in results if r["reached"])
        summary_note = (
            f"Mission finished: {reached_count}/{len(waypoints)} waypoints reached "
            f"in {total_time:.1f} s."
        )
        rospy.loginfo("%s", summary_note)
        self._publish_status("COMPLETED", len(waypoints), waypoints, results, summary_note)

        with self.mission_lock:
            self.mission_active = False

    def _auto_start_worker(self):
        rospy.loginfo("Waiting for AMCL pose before auto-starting patrol...")
        wait_start = rospy.Time.now()
        while not rospy.is_shutdown() and not self.amcl_received:
            if (rospy.Time.now() - wait_start).to_sec() > 20.0:
                rospy.logwarn("AMCL pose wait timed out after 20 s; starting anyway.")
                break
            rospy.sleep(0.25)

        if self.start_delay > 0.0:
            rospy.loginfo("Auto-starting patrol in %.1f s...", self.start_delay)
            rospy.sleep(self.start_delay)

        if rospy.is_shutdown():
            return

        waypoints = self._load_waypoints_from_param()
        if not waypoints:
            rospy.logerr("No patrol waypoints found on parameter server (/patrol_points).")
            return
        self._run_patrol(waypoints)

    def handle_start_patrol(self, req):
        if self.mission_active:
            return StartPatrolResponse(
                success=False,
                message="A patrol mission is already in progress.",
                total_waypoints=0,
            )

        waypoints = []
        if len(req.waypoints) > 0:
            for idx, pose2d in enumerate(req.waypoints):
                room = (
                    req.room_names[idx]
                    if idx < len(req.room_names) and req.room_names[idx]
                    else f"Custom Titik {idx + 1}"
                )
                waypoints.append(
                    {
                        "index": idx + 1,
                        "room": room,
                        "x": float(pose2d.x),
                        "y": float(pose2d.y),
                        "yaw": float(pose2d.theta),
                        "is_home": False,
                    }
                )
            if req.return_to_start:
                home_raw = rospy.get_param("/home_point", {"room": "Titik Awal", "x": -3.0, "y": 1.0, "yaw": 0.0})
                waypoints.append(
                    {
                        "index": len(waypoints) + 1,
                        "room": str(home_raw.get("room", "Titik Awal")),
                        "x": float(home_raw["x"]),
                        "y": float(home_raw["y"]),
                        "yaw": float(home_raw.get("yaw", 0.0)),
                        "is_home": True,
                    }
                )
        elif req.use_param_if_empty:
            waypoints = self._load_waypoints_from_param()
        else:
            return StartPatrolResponse(
                success=False,
                message="Waypoints empty and use_param_if_empty is false.",
                total_waypoints=0,
            )

        if not waypoints:
            return StartPatrolResponse(
                success=False,
                message="No waypoints available to execute.",
                total_waypoints=0,
            )

        threading.Thread(target=self._run_patrol, args=(waypoints,), daemon=True).start()
        return StartPatrolResponse(
            success=True,
            message=f"Patrol started with {len(waypoints)} waypoints.",
            total_waypoints=len(waypoints),
        )


if __name__ == "__main__":
    try:
        MissionManager()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
