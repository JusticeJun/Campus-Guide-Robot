"""Stored obstacles keep their clearance when live obstacle clearance shrinks."""

import math
from pathlib import Path

import numpy as np
import pytest
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid

from rover_navigation.path_validation import (
    apply_obstacle_clearance, path_is_clear, shared_footprint,
)
from rover_navigation.static_clearance_node import buffered_cells


def test_live_and_stored_corridor_share_margin_without_double_buffer():
    params = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_rtab.yaml').read_text())
    apply_obstacle_clearance(params, lidar_obstacles=True)
    footprint, padding = shared_footprint(params)
    assert padding == 0.20
    for name in ('local_costmap', 'global_costmap'):
        assert params[name][name]['ros__parameters']['static_layer']['map_topic'] == (
            '/navigation/static_clearance_map')
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 100
    grid.info.resolution = 0.05
    grid.info.origin.orientation.w = 1.0
    cells = np.zeros((100, 100), np.int8)
    rows = (np.arange(100) + 0.5) * 0.05
    cells[abs(rows - 2.0) >= 0.45, :] = 100  # 0.9 m corridor
    grid.data = cells.flatten().tolist()
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = pose.pose.position.y = 2.0
    pose.pose.orientation.w = 1.0
    assert path_is_clear([pose], grid, footprint, padding)
    buffered = buffered_cells(grid.data, 100, 100, 0.05, 0.0)
    grid.data = buffered.flatten().tolist()
    assert path_is_clear([pose], grid, footprint, padding)


def test_static_buffer_blocks_unknown_without_changing_source_map():
    cells = np.zeros((60, 60), np.int8)
    cells[30, 30], cells[30, 29] = 100, -1
    before = cells.copy()
    result = buffered_cells(cells.flatten(), 60, 60, 0.05, 0.15)
    assert np.array_equal(cells, before)
    assert result[30, 29] == 100
    assert result[30, 33] == 100
    assert result[30, 40] == 0
    # Rotating the map/rover cannot remove the extra Euclidean margin.
    for angle in np.linspace(0, 2 * math.pi, 50):
        dx, dy = round(3 * math.cos(angle)), round(3 * math.sin(angle))
        assert result[30 + dy, 30 + dx] == 100


def test_invalid_static_map_is_not_published_as_free_space():
    with pytest.raises(ValueError):
        buffered_cells([0], 2, 2, 0.05, 0.15)


def test_unknown_ground_is_blocked_even_without_extra_obstacle_margin():
    cells = np.array([0, -1, 100, 0], dtype=np.int8)
    result = buffered_cells(cells, 2, 2, .05, 0.)
    assert result.ravel().tolist() == [0, 100, 100, 0]
    assert cells.tolist() == [0, -1, 100, 0]


def test_single_cell_hole_and_seam_are_repaired_without_editing_source():
    cells = np.zeros((30, 30), dtype=np.int8)
    cells[5, 5] = -1
    cells[15, 3:27] = -1
    before = cells.copy()
    result = buffered_cells(cells.ravel(), 30, 30, .05, 0.)
    assert np.all(result == 0)
    assert np.array_equal(cells, before)


def test_repair_does_not_open_wide_unknown_or_obstacle_edges():
    cells = np.zeros((30, 30), dtype=np.int8)
    cells[3:5, 3:5] = -1  # Even a two-cell-wide hole stays blocked.
    cells[10:20, 10:20] = -1
    cells[24, 5] = -1
    cells[24, 6] = 1  # Uncertain occupancy also vetoes repair.
    cells[0, 5] = -1
    result = buffered_cells(cells.ravel(), 30, 30, .05, 0.)
    assert np.all(result[cells < 0] == 100)
    assert result[24, 6] == 1


def test_repair_is_single_pass_and_limited_to_five_centimetre_cells():
    cells = np.zeros((12, 12), dtype=np.int8)
    cells[4, 3:6] = -1
    cells[5, 4] = -1
    result = buffered_cells(cells.ravel(), 12, 12, .05, 0.)
    assert result[4, 3] == result[4, 5] == 0
    assert result[4, 4] == result[5, 4] == 100  # No second fill pass.
    cells[:] = 0
    cells[5, 5] = -1
    assert buffered_cells(cells.ravel(), 12, 12, .1, 0.)[5, 5] == 100


def test_repair_uses_original_neighbours_across_processing_bands():
    cells = np.zeros((134, 10), dtype=np.int8)
    cells[128:130, 4] = -1
    cells[130, [3, 5]] = -1
    result = buffered_cells(cells.ravel(), 10, 134, .05, 0.)
    assert result[128, 4] == 0
    assert result[129, 4] == 100  # Three original neighbours were unknown.
    assert (cells[128:130, 4] == -1).all()


@pytest.mark.parametrize('yaw', [0., math.pi])
def test_repaired_seam_allows_vehicle_footprint_in_either_heading(yaw):
    params = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_rtab.yaml').read_text())
    apply_obstacle_clearance(params, lidar_obstacles=True)
    footprint, padding = shared_footprint(params)
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 100
    grid.info.resolution = .05
    grid.info.origin.orientation.w = 1.
    cells = np.zeros((100, 100), dtype=np.int8)
    cells[10:90, 40] = -1
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = pose.pose.position.y = 2.
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    grid.data = cells.ravel().tolist()
    assert not path_is_clear([pose], grid, footprint, padding)
    grid.data = buffered_cells(cells.ravel(), 100, 100, .05, 0.).ravel().tolist()
    assert path_is_clear([pose], grid, footprint, padding)
