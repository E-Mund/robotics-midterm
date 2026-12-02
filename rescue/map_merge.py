"""
ROS node: give each robot's Nav2 a map that also contains what the other
robot has explored.

Subscribes:
    /map, /tb2/map                   nav_msgs/OccupancyGrid
    /odom, /tb2/odom                 nav_msgs/Odometry

Publishes (transient local):
    /merged_map, /tb2/merged_map     nav_msgs/OccupancyGrid

Each output is that robot's own map, with cells it has not seen filled in
from the other robot's map. The own map has priority because each SLAM draws
the other robot as an obstacle. Both maps are already in the Gazebo world
frame, so cells line up without any alignment step. Cells either robot has
driven over are then marked free, which removes the other robot where a SLAM
map has kept it as a wall.
"""

from array import array

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

TOPICS = ("/map", "/tb2/map")
# Cells this close to where either robot has driven are free. Each SLAM keeps
# the other robot as wall cells wherever it saw it, which can close a corridor.
DRIVEN_RADIUS = 0.25
RESOLUTION = 0.05


class MapMerge(Node):
    def __init__(self):
        super().__init__("map_merge")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps = {}
        self.pubs = {}
        self.driven = set()  # (col, row) world cells a robot has covered
        self.driven_cells = np.empty((0, 2), int)
        n = round(DRIVEN_RADIUS / RESOLUTION)
        self.disc = [(c, r) for c in range(-n, n + 1) for r in range(-n, n + 1)
                     if c * c + r * r <= n * n]
        for topic in TOPICS:
            self.create_subscription(
                Odometry, topic.replace("map", "odom"), self.odom, 10)
        for topic in TOPICS:
            self.create_subscription(
                OccupancyGrid, topic, lambda msg, t=topic: self.callback(t, msg), latched
            )
            self.pubs[topic] = self.create_publisher(
                OccupancyGrid, topic.replace("map", "merged_map"), latched
            )

    def callback(self, topic, msg):
        self.maps[topic] = msg
        for own in self.maps:
            self.pubs[own].publish(self.merge(own))

    def odom(self, msg):
        # Odometry is in the Gazebo world frame, like the maps.
        col = round(msg.pose.pose.position.x / RESOLUTION)
        row = round(msg.pose.pose.position.y / RESOLUTION)
        if (col, row) not in self.driven:
            self.driven.update((col + c, row + r) for c, r in self.disc)
            self.driven_cells = np.array(list(self.driven))

    def merge(self, own):
        # Own map last, so it overwrites the other robot's cells.
        maps = [m for t, m in self.maps.items() if t != own] + [self.maps[own]]
        res = maps[-1].info.resolution
        x0 = min(m.info.origin.position.x for m in maps)
        y0 = min(m.info.origin.position.y for m in maps)
        x1 = max(m.info.origin.position.x + m.info.width * res for m in maps)
        y1 = max(m.info.origin.position.y + m.info.height * res for m in maps)

        out = OccupancyGrid()
        out.header = maps[-1].header
        out.info.resolution = res
        out.info.width = round((x1 - x0) / res) + 1
        out.info.height = round((y1 - y0) / res) + 1
        out.info.origin.position.x = x0
        out.info.origin.position.y = y0

        grid = np.full((out.info.height, out.info.width), -1, np.int8)
        for m in maps:
            col = round((m.info.origin.position.x - x0) / res)
            row = round((m.info.origin.position.y - y0) / res)
            cells = np.frombuffer(m.data, np.int8).reshape(m.info.height, m.info.width)
            view = grid[row:row + m.info.height, col:col + m.info.width]
            np.copyto(view, cells, where=cells != -1)

        cols = self.driven_cells[:, 0] - round(x0 / res)
        rows = self.driven_cells[:, 1] - round(y0 / res)
        inside = (cols >= 0) & (rows >= 0) & (cols < out.info.width) & (rows < out.info.height)
        grid[rows[inside], cols[inside]] = 0

        out.data = array("b", grid.tobytes())
        return out


def main():
    rclpy.init()
    try:
        rclpy.spin(MapMerge())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
