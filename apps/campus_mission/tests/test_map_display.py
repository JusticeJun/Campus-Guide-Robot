import io

import pytest
import numpy as np
from PIL import Image
import yaml

from campus_mission.catalog import Catalog, Pose


def make_map(tmp_path):
    Image.fromarray(np.array([[0, 205, 254], [254, 254, 254]], dtype=np.uint8)).save(tmp_path/'map.pgm')
    path = tmp_path/'rtabmap.yaml'
    path.write_text(yaml.safe_dump({'image': 'map.pgm', 'resolution': .05,
        'origin': [-1, -2, .3], 'negate': 0, 'occupied_thresh': .65, 'free_thresh': .196}))
    return path


@pytest.mark.parametrize('negate', [0, 1])
def test_all_grayscale_levels_preserve_exact_occupancy_thresholds(tmp_path, negate):
    pixels = np.arange(256, dtype=np.uint8).reshape(16, 16)
    Image.fromarray(pixels).save(tmp_path/'map.pgm')
    free, occupied = 50 / 255, 180 / 255
    path = tmp_path/'rtabmap.yaml'
    path.write_text(yaml.safe_dump({'image': 'map.pgm', 'resolution': .05,
        'origin': [0, 0, 0], 'negate': negate, 'free_thresh': free, 'occupied_thresh': occupied}))
    catalog = Catalog(path, tmp_path/'places.yaml', render_assets=False)
    probability = (pixels if negate else 255 - pixels) / 255.
    expected = np.where(probability > occupied, 100, np.where(probability < free, 0, -1))
    np.testing.assert_array_equal(catalog.occupancy, expected)
    assert catalog.occupancy.dtype == np.int8


@pytest.mark.parametrize("style", ["occupancy", "schematic"])
def test_display_never_changes_navigation_or_coordinates(tmp_path, style):
    path = make_map(tmp_path)
    before = Catalog(path, tmp_path/'places.yaml')
    (tmp_path/'display.yaml').write_text(yaml.safe_dump({'map_fingerprint': before.fingerprint,
        'frame_id': 'map', 'style': style,
        'regions': [{'kind': 'building', 'points': [[-1,-2],[0,-2],[0,-1],[-1,-1]]}] if style == 'schematic' else [],
        'labels': [{'name': '입구', 'x': -1, 'y': -2}]}))
    after = Catalog(path, tmp_path/'places.yaml')
    assert after.fingerprint == before.fingerprint and after.grid_hash == before.grid_hash
    assert np.array_equal(after.occupancy, before.occupancy)
    assert after.world_to_pixel(Pose(x=-1, y=-2, yaw=0)) == before.world_to_pixel(Pose(x=-1, y=-2, yaw=0))
    png = Image.open(io.BytesIO(after.display_png))
    assert png.size == after.image.size
    assert len(set(png.getdata())) == 3
    assert after.describe()['display']['labels'][0]['name'] == '입구'
    assert after.display['style'] == style
    if style == 'schematic':
        assert after.display['regions'][0]['points'] == [[-1,-2],[0,-2],[0,-1],[-1,-1]]


def test_new_map_rejects_stale_background_and_labels(tmp_path):
    path = make_map(tmp_path)
    (tmp_path/'display.yaml').write_text(yaml.safe_dump({'map_fingerprint': 'old', 'frame_id': 'map',
        'image': 'old.png', 'labels': [{'name': 'old place', 'x': 0, 'y': 0}]}))
    c = Catalog(path, tmp_path/'places.yaml')
    assert c.display['labels'] == [] and c.display['warning']
    assert c.occupancy[0].tolist() == [100, -1, 0]
