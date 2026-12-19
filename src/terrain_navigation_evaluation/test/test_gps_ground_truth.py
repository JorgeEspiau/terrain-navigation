"""Test the georeferencing and the surface sampled under a simulated UAV."""

import math

from builtin_interfaces.msg import Time
import numpy as np
from osgeo import gdal
from pyproj import CRS
import pytest
from sensor_msgs.msg import NavSatStatus
from terrain_navigation_evaluation.gps_ground_truth import gps_fix, TerrainMap
from terrain_navigation_evaluation.terrain_surface import surface_height
import yaml


def test_mesh_triangles_and_boundaries():
    """Match both half-cells, the diagonal, the last vertex and out-of-map behaviour."""
    z = np.array([[0, 2], [4, 20]], dtype=float)
    assert surface_height(z, 0.25, 0.25) == 1.5
    assert surface_height(z, 0.75, 0.75) == 11.5
    assert surface_height(z, 0.5, 0.5) == 3
    assert surface_height(z, 1, 1) == 20
    assert math.isnan(surface_height(z, -0.001, 1))
    assert math.isnan(surface_height(z, 1, 1.001))


def test_vertical_projection(tmp_path):
    """Project the UTM origin and preserve horizontal coordinates during a climb."""
    path = tmp_path / 'map.yaml'
    config = dict(crs='EPSG:25830', gazebo_origin_m=[500000, 4100000, 12.0],
                  mesh_step_m=2.0, size_m=4.0)
    path.write_text(yaml.safe_dump(config))
    ds = gdal.GetDriverByName('GTiff').Create(
        str(tmp_path / 'surface.tif'), 3, 3, 1, gdal.GDT_Float32)
    ds.SetProjection(CRS.from_epsg(25830).to_wkt())
    ds.SetGeoTransform((499997, 2, 0, 4100003, 0, -2))
    ds.GetRasterBand(1).WriteArray(np.arange(9).reshape(3, 3) + 10)
    ds = None
    terrain = TerrainMap(path)
    lat, lon, alt, surface = terrain.project(0, 0, 32)
    assert lon == pytest.approx(-3.0)
    assert alt - surface == 30.0
    assert terrain.project(0, 0, 42) == (lat, lon, alt + 10, surface)
    north, east, _, surface = terrain.project(2, 2, 0)
    assert north > lat and east > lon
    assert surface == 12
    assert math.isnan(terrain.project(3, 0, 0)[3])
    config['gazebo_origin_m'][0] += 1
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='origins or scales'):
        TerrainMap(path)


def test_fix_stamp_and_status():
    """Keep simulated time and signal missing ground data without stale coordinates."""
    stamp = Time(sec=8, nanosec=4000000)
    fix = gps_fix(stamp, 'drone0/base_link', 37.4, -5.9, 61.0)
    assert fix.header.stamp == stamp
    assert fix.status.status == NavSatStatus.STATUS_FIX
    assert (fix.latitude, fix.longitude, fix.altitude) == (37.4, -5.9, 61.0)
    missing = gps_fix(stamp, 'earth', 37.4, -5.9, math.nan, False)
    assert missing.status.status == NavSatStatus.STATUS_NO_FIX
    assert math.isnan(missing.altitude)
