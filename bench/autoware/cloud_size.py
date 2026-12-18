#!/usr/bin/env python3
"""Sizes of /perception/obstacle_segmentation/pointcloud. Run on its own, not in a measured run."""
import statistics
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

rclpy.init()
node = rclpy.create_node("cloud_size")
sizes = []
node.create_subscription(PointCloud2, "/perception/obstacle_segmentation/pointcloud",
                         lambda m: (sizes.append(len(m.data)),
                                    print(len(sizes), m.width * m.height, len(m.data),
                                          round(statistics.median(sizes)), flush=True)),
                         qos_profile_sensor_data)
rclpy.spin(node)
