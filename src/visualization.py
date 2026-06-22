"""RViz marker helpers."""

from visualization_msgs.msg import Marker, MarkerArray


class MarkerPublisher:
    """Publish goal, linear velocity, and angular velocity markers."""

    def __init__(self, goal_pub, linear_pub, angular_pub):
        self.goal_pub = goal_pub
        self.linear_pub = linear_pub
        self.angular_pub = angular_pub

    def publish(self, goal_x: float, goal_y: float, action):
        self._publish_goal_marker(goal_x, goal_y)
        self._publish_velocity_marker(self.linear_pub, abs(action[0]), y=0.0)
        self._publish_velocity_marker(self.angular_pub, abs(action[1]), y=0.2)

    def _publish_goal_marker(self, goal_x: float, goal_y: float):
        marker = self._base_marker()
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.01
        marker.pose.position.x = goal_x
        marker.pose.position.y = goal_y
        marker.pose.position.z = 0.0

        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        self.goal_pub.publish(marker_array)

    def _publish_velocity_marker(self, publisher, scale_x: float, y: float):
        marker = self._base_marker()
        marker.scale.x = scale_x
        marker.scale.y = 0.1
        marker.scale.z = 0.01
        marker.pose.position.x = 10.0
        marker.pose.position.y = y
        marker.pose.position.z = 0.0

        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        publisher.publish(marker_array)

    @staticmethod
    def _base_marker() -> Marker:
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.type = marker.CUBE
        marker.action = marker.ADD
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.pose.orientation.w = 1.0
        return marker
