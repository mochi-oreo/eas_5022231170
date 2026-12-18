#!/usr/bin/env python3
import math
import rospy
from sensor_msgs.msg import LaserScan
from eas_5022231170.msg import ObstacleStatus


class SafetyMonitor:
    def __init__(self):
        rospy.init_node("safety_monitor", anonymous=False)
        self.warning_dist = float(rospy.get_param("~warning_distance", 0.55))
        self.danger_dist = float(rospy.get_param("~danger_distance", 0.28))

        self.pub = rospy.Publisher("/obstacle_status", ObstacleStatus, queue_size=10)
        self.sub = rospy.Subscriber("/scan", LaserScan, self.scan_callback, queue_size=10)
        self.last_level = "SAFE"

        rospy.loginfo(
            "safety_monitor active (warning < %.2f m, danger < %.2f m)",
            self.warning_dist,
            self.danger_dist,
        )

    @staticmethod
    def _classify_sector(angle_deg):
        if -45.0 <= angle_deg <= 45.0:
            return "FRONT"
        if 45.0 < angle_deg <= 135.0:
            return "LEFT"
        if -135.0 <= angle_deg < -45.0:
            return "RIGHT"
        return "REAR"

    def scan_callback(self, msg):
        min_dist = float("inf")
        min_idx = -1

        for idx, dist in enumerate(msg.ranges):
            if math.isfinite(dist) and msg.range_min < dist < msg.range_max:
                if dist < min_dist:
                    min_dist = dist
                    min_idx = idx

        status = ObstacleStatus()
        status.header = msg.header

        if min_idx < 0:
            status.min_distance = msg.range_max
            status.min_angle_deg = 0.0
            status.obstacle_detected = False
            status.safety_level = "SAFE"
            status.sector = "NONE"
        else:
            angle_rad = msg.angle_min + min_idx * msg.angle_increment
            # Normalize to [-180, 180] so 0 deg is straight ahead, +left, -right.
            angle_deg = math.degrees(math.atan2(math.sin(angle_rad), math.cos(angle_rad)))

            status.min_distance = float(min_dist)
            status.min_angle_deg = float(angle_deg)
            status.sector = self._classify_sector(angle_deg)

            if min_dist < self.danger_dist:
                status.obstacle_detected = True
                status.safety_level = "DANGER"
            elif min_dist < self.warning_dist:
                status.obstacle_detected = True
                status.safety_level = "WARNING"
            else:
                status.obstacle_detected = False
                status.safety_level = "SAFE"

        if status.safety_level != self.last_level:
            rospy.loginfo(
                "Safety level changed: %s -> %s (%.2f m at %.1f deg, %s)",
                self.last_level,
                status.safety_level,
                status.min_distance,
                status.min_angle_deg,
                status.sector,
            )
            self.last_level = status.safety_level

        self.pub.publish(status)


if __name__ == "__main__":
    try:
        SafetyMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
