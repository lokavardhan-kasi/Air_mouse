import math

import numpy as np


class MapProcessor:
    """Process a ROS 2 OccupancyGrid and provide coordinate conversions."""

    def __init__(self, occupied_threshold=65):
        if not 1 <= occupied_threshold <= 100:
            raise ValueError("occupied_threshold must be between 1 and 100")

        self.occupied_threshold = occupied_threshold

        self.width = 0
        self.height = 0
        self.resolution = 0.0

        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_yaw = 0.0

        self.occupancy = None
        self.free_mask = None
        self.occupied_mask = None
        self.unknown_mask = None

        self.frame_id = None
        self.stamp = None
        self.ready = False

    def update(self, map_msg):
        """Load and classify an incoming nav_msgs/OccupancyGrid."""

        info = map_msg.info

        width = int(info.width)
        height = int(info.height)
        resolution = float(info.resolution)

        if width <= 0 or height <= 0:
            raise ValueError("Map width and height must be positive")

        if not math.isfinite(resolution) or resolution <= 0.0:
            raise ValueError("Map resolution must be positive and finite")

        data = np.asarray(map_msg.data, dtype=np.int16)

        if data.size != width * height:
            raise ValueError(
                f"Invalid map data size: expected {width * height}, "
                f"received {data.size}"
            )

        self.width = width
        self.height = height
        self.resolution = resolution

        self.origin_x = float(info.origin.position.x)
        self.origin_y = float(info.origin.position.y)

        q = info.origin.orientation
        self.origin_yaw = self._quaternion_to_yaw(
            q.x, q.y, q.z, q.w
        )

        # OccupancyGrid data is row-major: rows are y, columns are x.
        self.occupancy = data.reshape((height, width)).copy()

        self.unknown_mask = self.occupancy < 0
        self.occupied_mask = (
            self.occupancy >= self.occupied_threshold
        )
        self.free_mask = (
            (self.occupancy >= 0)
            & (self.occupancy < self.occupied_threshold)
        )

        self.frame_id = map_msg.header.frame_id
        self.stamp = map_msg.header.stamp
        self.ready = True

        return True

    @staticmethod
    def _quaternion_to_yaw(x, y, z, w):
        """Convert a quaternion to its yaw angle."""

        return math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z)
        )

    def world_to_grid(self, world_x, world_y):
        """Convert map-frame coordinates to (grid_x, grid_y).

        Returns None if the position lies outside the map.
        """

        self._require_map()

        dx = world_x - self.origin_x
        dy = world_y - self.origin_y

        # Rotate world coordinates into the map's local grid frame.
        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)

        local_x = cos_yaw * dx + sin_yaw * dy
        local_y = -sin_yaw * dx + cos_yaw * dy

        grid_x = math.floor(local_x / self.resolution)
        grid_y = math.floor(local_y / self.resolution)

        if not self.is_inside(grid_x, grid_y):
            return None

        return int(grid_x), int(grid_y)

    def grid_to_world(self, grid_x, grid_y):
        """Convert a grid cell to its map-frame centre coordinates."""

        self._require_map()

        if not self.is_inside(grid_x, grid_y):
            raise IndexError("Grid cell is outside the map")

        local_x = (grid_x + 0.5) * self.resolution
        local_y = (grid_y + 0.5) * self.resolution

        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)

        world_x = (
            self.origin_x
            + cos_yaw * local_x
            - sin_yaw * local_y
        )
        world_y = (
            self.origin_y
            + sin_yaw * local_x
            + cos_yaw * local_y
        )

        return world_x, world_y

    def is_inside(self, grid_x, grid_y):
        """Check whether a grid coordinate is within map bounds."""

        return (
            0 <= grid_x < self.width
            and 0 <= grid_y < self.height
        )

    def _require_map(self):
        if not self.ready:
            raise RuntimeError("No occupancy map has been received")

    def get_map_summary(self):
        """Return basic map statistics for diagnostics."""

        self._require_map()

        total = self.width * self.height

        return {
            "width": self.width,
            "height": self.height,
            "resolution": self.resolution,
            "frame_id": self.frame_id,
            "free_cells": int(np.count_nonzero(self.free_mask)),
            "occupied_cells": int(np.count_nonzero(self.occupied_mask)),
            "unknown_cells": int(np.count_nonzero(self.unknown_mask)),
            "total_cells": total,
        }
