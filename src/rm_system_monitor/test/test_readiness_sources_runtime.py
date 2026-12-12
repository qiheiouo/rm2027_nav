"""Check the two sensor requirements in the actual readiness summary."""
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2

from rm_system_monitor.readiness_monitor import ReadinessMonitor


@pytest.mark.parametrize("kind, obstacle_cls", [("pointcloud2", PointCloud2), ("laserscan", LaserScan)])
def test_sensor_leases_are_independent(monkeypatch, kind, obstacle_cls):
    rclpy.init(args=["--ros-args", "-p", f"obstacle_type:={kind}"])
    monitor = ReadinessMonitor()
    try:
        published = []
        monkeypatch.setattr(monitor._publisher, "publish", published.append)

        def missing():
            monitor._publish()
            return {"lio", "obstacle_input"}.intersection(published[-1].missing_requirements)

        odom, obstacle = Odometry(), obstacle_cls()
        odom.header.stamp = monitor.get_clock().now().to_msg()
        monitor._on_odom(odom)
        obstacle.header.stamp = monitor.get_clock().now().to_msg()
        obstacle.header.stamp.sec -= 10
        monitor._on_obstacle(obstacle)
        assert missing() == {"obstacle_input"}

        # Equal timestamps across sensors are valid. Replays within one stream are not.
        obstacle.header.stamp = odom.header.stamp
        monitor._on_obstacle(obstacle)
        assert not missing()
        monitor._on_odom(odom)
        assert missing() == {"lio"}
        odom.header.stamp = monitor.get_clock().now().to_msg()
        monitor._on_odom(odom)
        monitor._on_obstacle(obstacle)
        assert missing() == {"obstacle_input"}
        obstacle.header.stamp = monitor.get_clock().now().to_msg()
        monitor._on_obstacle(obstacle)
        assert not missing()
        obstacle.header.stamp.sec += 10
        monitor._on_obstacle(obstacle)
        assert missing() == {"obstacle_input"}
    finally:
        monitor.destroy_node()
        rclpy.shutdown()
