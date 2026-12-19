#!/usr/bin/env python3
"""Geolocate simulated poses and their vertical projections on a generated terrain."""

import math
from pathlib import Path

from geometry_msgs.msg import PointStamped, PoseStamped
import numpy as np
from osgeo import gdal
from pyproj import CRS, Transformer
from pyproj.exceptions import ProjError
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64
from terrain_navigation_evaluation.terrain_surface import surface_height
import yaml


class TerrainMap:
    """Load the metric map once and convert Gazebo coordinates to geographic fixes."""

    def __init__(self, path):
        """Validate the grid against the vertex registration of the exported TIFF."""
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
        self.east, self.north, self.altitude = config['gazebo_origin_m']
        self.step = config['mesh_step_m']
        crs = CRS.from_user_input(config['crs'])
        self.to_wgs84 = Transformer.from_crs(crs, 4326, always_xy=True)
        raster = gdal.Open(str(path.with_name('surface.tif')))
        if raster is None or not crs.equals(CRS.from_wkt(raster.GetProjection())):
            raise ValueError('surface.tif must use the CRS of map.yaml')
        self.center = (raster.RasterXSize - 1) / 2
        radius = (self.center + 0.5) * self.step
        expected = (self.east - radius, self.step, 0, self.north + radius, 0, -self.step)
        if (self.step <= 0 or self.center < 1 or raster.RasterYSize != raster.RasterXSize
                or not math.isclose(2 * self.center * self.step, config['size_m'])
                or not np.allclose(raster.GetGeoTransform(), expected, rtol=0, atol=1e-6)):
            raise ValueError('surface.tif and map.yaml have different origins or scales')
        band = raster.GetRasterBand(1)
        self.z = band.ReadAsArray().astype(float)
        self.z[band.GetMaskBand().ReadAsArray() == 0] = np.nan

    def project(self, x, y, z):
        """Return latitude, longitude, UAV and surface heights in the map datum."""
        lon, lat = self.to_wgs84.transform(self.east + x, self.north + y, errcheck=True)
        ground = surface_height(self.z, self.center - y / self.step, self.center + x / self.step)
        return lat, lon, self.altitude + z, ground


def gps_fix(stamp, frame, lat, lon, altitude, valid=True):
    """Build a simulated reference fix, preserving the original pose timestamp."""
    msg = NavSatFix()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.status.status = NavSatStatus.STATUS_FIX if valid else NavSatStatus.STATUS_NO_FIX
    msg.status.service = NavSatStatus.SERVICE_GPS
    msg.latitude = lat if valid else math.nan
    msg.longitude = lon if valid else math.nan
    msg.altitude = altitude if valid else math.nan
    return msg


class GPSGroundTruth(Node):
    """Publish evaluation data separately from the onboard sensor topics."""

    def __init__(self):
        """Configure one instance per UAV."""
        super().__init__('gps_ground_truth')
        path = self.declare_parameter('map_file', '').value
        self.terrain = TerrainMap(Path(path))
        self.base = self.get_namespace().strip('/') + '/base_link'
        # NavSatFix requires ellipsoidal heights. Do not silently use a null shift.
        try:
            self.geoid = Transformer.from_crs(
                'EPSG:4326+5773', 'EPSG:4979', always_xy=True, allow_ballpark=False)
        except ProjError:
            self.geoid = None
            self.get_logger().warning('EGM96 unavailable. GPS altitudes will be NaN.')
        self.gps = self.create_publisher(NavSatFix, 'ground_truth/gps', 5)
        self.ground_gps = self.create_publisher(NavSatFix, 'ground_truth/ground_gps', 5)
        self.height = self.create_publisher(Float64, 'ground_truth/height_agl', 5)
        self.point = self.create_publisher(PointStamped, 'ground_truth/ground_point', 5)
        self.create_subscription(PoseStamped, 'ground_truth/pose', self.on_pose,
                                 qos_profile_sensor_data)
        self.get_logger().info(f'GPS ground truth from {path}')

    def on_pose(self, msg):
        """Project the UAV vertically, independent of attitude and gimbal orientation."""
        p = msg.pose.position
        if msg.header.frame_id.lstrip('/') != 'earth' or not np.isfinite([p.x, p.y, p.z]).all():
            self.get_logger().warning('Expected a finite pose in earth', throttle_duration_sec=5)
            return
        lat, lon, altitude, ground = self.terrain.project(p.x, p.y, p.z)
        offset = self.geoid.transform(lon, lat, 0.0)[2] if self.geoid else math.nan
        if not math.isfinite(offset):
            offset = math.nan
        stamp = msg.header.stamp
        self.gps.publish(gps_fix(stamp, self.base, lat, lon, altitude + offset))
        valid = math.isfinite(ground)
        self.ground_gps.publish(gps_fix(stamp, 'earth', lat, lon, ground + offset, valid))
        self.height.publish(Float64(data=altitude - ground if valid else math.nan))
        if valid:
            point = PointStamped()
            point.header = msg.header
            point.point.x = p.x
            point.point.y = p.y
            point.point.z = ground - self.terrain.altitude
            self.point.publish(point)


def main():
    """Run until the simulation stops."""
    rclpy.init()
    node = GPSGroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
