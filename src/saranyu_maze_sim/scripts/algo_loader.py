"""
algo_loader: plug your own path-planning code into the mission without touching the package.

The mission loads its algorithms from ONE folder (default: ~/Documents/saranyu_drone_sim/algorithms):

  explore_algo   (default frontier_explorer.py)  decides WHERE to go next.
                 Needs a class (or module) with
                     find_frontiers(free_mask, unknown_mask, inflated_mask=None)
                 returning (frontier_mask, clusters); each cluster a dict with at least
                 "cells": [(x, y), ...] (grid cells). "representative" / "size" are used if present.
                 Optional: select_frontier(clusters, robot_cell) -> index of the cluster to visit
                 (otherwise the nearest reachable cluster is visited).

  path_algo      (default astar.py)  decides HOW to get there: to every frontier and back home.
                 Needs a class (or module) with
                     plan(obstacle_mask, start, goal) -> [(x, y), ...] or None
                 obstacle_mask: 2D bool array, True = blocked, indexed [y, x].
                 start, goal: (x, y) grid cells. Path includes start and goal.

  map_algo       (default map_processor.py)  turns /map into masks and converts metres <-> cells.
                 Needs a class with update(OccupancyGrid), free_mask, occupied_mask, unknown_mask,
                 world_to_grid(x, y), grid_to_world(gx, gy), resolution, origin_x, origin_y,
                 width, height, frame_id. If missing, the package's copy is used.

Drop a new file in the folder and start the simulation with explore_algo:=<file> or
path_algo:=<file> (file name without .py). Nothing to build.
"""

import importlib.util
import inspect
import os


def load_module(folder, name):
    """Import <folder>/<name>.py under a private name. Returns (module, path)."""
    path = os.path.join(os.path.expanduser(folder), name if name.endswith('.py') else name + '.py')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{path} not found')
    spec = importlib.util.spec_from_file_location(f'saranyu_user_{os.path.basename(path)[:-3]}', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, path


def _construct(cls, **wanted):
    """Instantiate cls passing only the keyword arguments its __init__ accepts."""
    try:
        params = inspect.signature(cls).parameters
    except (TypeError, ValueError):
        return cls()
    kw = {k: v for k, v in wanted.items() if k in params}
    return cls(**kw)


def _find(mod, method):
    """A class in mod that has `method` (defined in that file), else the module if it has it."""
    for _, obj in inspect.getmembers(mod, inspect.isclass):
        if obj.__module__ == mod.__name__ and callable(getattr(obj, method, None)):
            return obj
    if callable(getattr(mod, method, None)):
        return mod
    return None


def frontier_finder(mod, min_cluster_size):
    """-> (find(free, unknown, inflated) -> (mask, clusters), select or None, description)."""
    target = _find(mod, 'find_frontiers')
    if target is None:
        raise AttributeError('no find_frontiers(free_mask, unknown_mask, inflated_mask) in the file')
    obj = target if inspect.ismodule(target) else _construct(target, min_cluster_size=min_cluster_size)
    select = getattr(obj, 'select_frontier', None)
    name = target.__name__ if not inspect.ismodule(target) else 'module'
    return obj.find_frontiers, (select if callable(select) else None), name


def path_planner(mod):
    """-> (plan(obstacle_mask, start, goal) -> cells or None, description)."""
    target = _find(mod, 'plan')
    if target is None:
        raise AttributeError('no plan(obstacle_mask, start, goal) in the file')
    obj = target if inspect.ismodule(target) else _construct(target, allow_diagonal=True)
    name = target.__name__ if not inspect.ismodule(target) else 'module'
    return obj.plan, name


def map_processor_class(mod):
    """-> the class with update() and world_to_grid() in mod."""
    for _, obj in inspect.getmembers(mod, inspect.isclass):
        if obj.__module__ == mod.__name__ and hasattr(obj, 'update') and hasattr(obj, 'world_to_grid'):
            return obj
    raise AttributeError('no class with update() and world_to_grid() in the file')
