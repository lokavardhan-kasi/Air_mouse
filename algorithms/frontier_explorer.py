import numpy as np


class FrontierExplorer:
    """Detect and cluster frontiers in a 2D occupancy grid."""

    def __init__(self, min_cluster_size=3):
        if min_cluster_size < 1:
            raise ValueError("min_cluster_size must be at least 1")

        self.min_cluster_size = int(min_cluster_size)

    def detect_frontier_mask(
        self,
        free_mask,
        unknown_mask,
        inflated_mask=None
    ):
        """Find free cells adjacent to unknown cells.

        Adjacency uses the four cardinal directions.

        Returns:
            Boolean NumPy array where True indicates a frontier cell.
        """

        free = np.asarray(free_mask, dtype=bool)
        unknown = np.asarray(unknown_mask, dtype=bool)

        if free.ndim != 2 or unknown.ndim != 2:
            raise ValueError("Map masks must be 2D arrays")

        if free.shape != unknown.shape:
            raise ValueError("Free and unknown masks must have equal shapes")

        if inflated_mask is not None:
            inflated = np.asarray(inflated_mask, dtype=bool)

            if inflated.shape != free.shape:
                raise ValueError("Inflated mask must match map dimensions")

            traversable = free & ~inflated
        else:
            traversable = free.copy()

        frontier = np.zeros(free.shape, dtype=bool)

        # A free cell is a frontier if one of its four neighbours is unknown.
        frontier[1:, :] |= unknown[:-1, :]
        frontier[:-1, :] |= unknown[1:, :]
        frontier[:, 1:] |= unknown[:, :-1]
        frontier[:, :-1] |= unknown[:, 1:]

        frontier &= traversable

        return frontier

    def cluster_frontiers(self, frontier_mask):
        """Group frontier cells using 8-connected neighbourhoods.

        Returns:
            A list of dictionaries containing:
            - cells: list of (x, y) grid coordinates
            - centroid: (x, y) floating-point grid coordinate
            - representative: (x, y) actual frontier cell
            - size: number of cells in the cluster
        """

        frontier = np.asarray(frontier_mask, dtype=bool)

        if frontier.ndim != 2:
            raise ValueError("frontier_mask must be a 2D array")

        height, width = frontier.shape
        visited = np.zeros(frontier.shape, dtype=bool)

        clusters = []

        # Eight-connected neighbours.
        neighbours = [
            (-1, -1), (0, -1), (1, -1),
            (-1, 0),           (1, 0),
            (-1, 1),  (0, 1),  (1, 1),
        ]

        for start_y, start_x in np.argwhere(frontier):

            if visited[start_y, start_x]:
                continue

            queue = [(int(start_x), int(start_y))]
            visited[start_y, start_x] = True

            cells = []
            head = 0

            while head < len(queue):
                x, y = queue[head]
                head += 1

                cells.append((x, y))

                for dx, dy in neighbours:
                    nx = x + dx
                    ny = y + dy

                    if not (0 <= nx < width and 0 <= ny < height):
                        continue

                    if frontier[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        queue.append((nx, ny))

            if len(cells) < self.min_cluster_size:
                continue

            centroid_x = sum(x for x, _ in cells) / len(cells)
            centroid_y = sum(y for _, y in cells) / len(cells)

            # Select an actual frontier cell nearest to the centroid.
            representative = min(
                cells,
                key=lambda cell: (
                    (cell[0] - centroid_x) ** 2
                    + (cell[1] - centroid_y) ** 2
                )
            )

            clusters.append({
                "cells": cells,
                "centroid": (centroid_x, centroid_y),
                "representative": representative,
                "size": len(cells),
            })

        clusters.sort(key=lambda cluster: cluster["size"], reverse=True)

        return clusters

    def find_frontiers(
        self,
        free_mask,
        unknown_mask,
        inflated_mask=None
    ):
        """Detect frontier cells and return their clusters."""

        frontier_mask = self.detect_frontier_mask(
            free_mask,
            unknown_mask,
            inflated_mask
        )

        clusters = self.cluster_frontiers(frontier_mask)

        return frontier_mask, clusters
