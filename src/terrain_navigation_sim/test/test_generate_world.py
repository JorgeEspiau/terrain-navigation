"""Integration checks with small synthetic maps independent of local PNOA downloads."""

from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from osgeo import gdal
from PIL import Image
from pyproj import CRS, Transformer
import yaml


SCRIPT = Path(__file__).parents[1] / 'scripts/generate_world.py'


def make_inputs(tmp_path, offset=0):
    """Create a metric DEM and geographic RGB raster at the same location."""
    dem = tmp_path / 'elevation.tif'
    rgb = tmp_path / 'colour.tif'
    x, y = 500000, 3100000
    lon, lat = Transformer.from_crs(32628, 4326, always_xy=True).transform(x, y)
    driver = gdal.GetDriverByName('GTiff')
    ds = driver.Create(str(dem), 20, 20, 1, gdal.GDT_Float32)
    ds.SetProjection(CRS.from_epsg(32628).to_wkt())
    ds.SetGeoTransform((x - 10, 1, 0, y + 10, 0, -1))
    ds.GetRasterBand(1).Fill(42)
    ds = driver.Create(str(rgb), 20, 20, 3, gdal.GDT_Byte)
    ds.SetProjection(CRS.from_epsg(4326).to_wkt())
    ds.SetGeoTransform((lon - 0.0001 + offset, 0.00001, 0, lat + 0.0001, 0, -0.00001))
    rows, cols = np.indices((20, 20))
    ds.GetRasterBand(1).WriteArray((rows < 10).astype(np.uint8) * 255)
    ds.GetRasterBand(2).WriteArray((cols > 9).astype(np.uint8) * 255)
    ds.GetRasterBand(3).Fill(10)
    ds = None
    return [sys.executable, str(SCRIPT), '--dem', str(dem), '--ortho', str(rgb),
            '--size', '12', '--step', '2', '--pixels', '16',
            '--output', str(tmp_path / 'site')]


class WorldTest(unittest.TestCase):
    """Test complete world generation with temporary input data."""

    def setUp(self):
        """Keep all generated assets in an isolated directory."""
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp_path = Path(tmp.name)

    def test_world(self):
        """Check CRS alignment, texture orientation, local origin and AS2 file references."""
        tmp_path = self.tmp_path
        subprocess.run(make_inputs(tmp_path), check=True)
        directory = tmp_path / 'site'
        config = yaml.safe_load((directory / 'world.yaml').read_text())
        scene = ET.parse(directory / (config['world_name'] + '.sdf')).find('world')
        assert scene.get('name') == config['world_name']
        assert scene.find('include') is None
        assert config['origin']['altitude'] == 42
        assert abs(config['origin']['longitude'] + 15) < 1e-6
        assert config['drones'][0]['xyz'] == [0, 0, 0.3]
        assert scene.findtext('.//collision/geometry/mesh/uri') == 'terrain.obj'
        assert scene.findtext('.//visual/geometry/mesh/uri') == 'terrain.obj'
        obj = (directory / 'terrain.obj').read_text().splitlines()
        assert [float(x) for x in obj[2].split()[1:]] == [-6, 6, 0]
        assert [float(x) for x in obj[3].split()[1:]] == [0, 1]
        assert sum(line.startswith('f ') for line in obj) == 72
        rgb = Image.open(directory / 'texture.png')
        assert rgb.getpixel((0, 0)) == (255, 0, 10)
        assert rgb.getpixel((15, 15)) == (0, 255, 10)

    def test_wrong_area(self):
        """Reject geographically distant data before writing any world files."""
        tmp_path = self.tmp_path
        result = subprocess.run(make_inputs(tmp_path, 1), capture_output=True, text=True)
        assert result.returncode != 0
        assert 'no cubre' in result.stderr
        assert not (tmp_path / 'site').exists()

    def test_refine_without_rescaling(self):
        """Check registration, sensor selection and identical pose at higher resolution."""
        command = make_inputs(self.tmp_path)
        subprocess.run(command, check=True)
        reference = self.tmp_path / 'site/world.yaml'
        original = yaml.safe_load(reference.read_text())
        original['drones'][0]['xyz'] = [2, -2, 0.3]
        reference.write_text(yaml.safe_dump(original))
        target = self.tmp_path / 'detailed'
        command[-1] = str(target)
        command[command.index('--step') + 1] = '1'
        command[command.index('--pixels') + 1] = '32'
        subprocess.run(command + ['--reference-world', str(reference), '--lidar-visual'],
                       check=True)
        world = yaml.safe_load((target / 'world.yaml').read_text())
        assert world['origin'] == original['origin']
        assert world['drones'][0]['xyz'] == [2, -2, 0.3]
        payload = world['drones'][0]['payload']
        assert {p['model_type'] for p in payload} == {'gimbal_speed', 'lidar_3d'}
        metadata = yaml.safe_load((target / 'map.yaml').read_text())
        np.testing.assert_allclose(metadata['gazebo_origin_m'], [500000, 3100000, 42])
        assert metadata['mesh_step_m'] == 1
        assert metadata['texture_m_per_pixel'] == 12 / 32
        for file, start, end in [('surface.tif', 0.5, 12.5), ('texture.vrt', 0, 32)]:
            ds = gdal.Open(str(target / file))
            assert ds.GetSpatialRef().GetAuthorityCode(None) == '32628'
            gt = ds.GetGeoTransform()
            np.testing.assert_allclose(gdal.ApplyGeoTransform(gt, start, start),
                                       [499994, 3100006], atol=1e-6, rtol=0)
            np.testing.assert_allclose(gdal.ApplyGeoTransform(gt, end, end),
                                       [500006, 3099994], atol=1e-6, rtol=0)
        assert ds.ReadAsArray(0, 0, 1, 1).flatten().tolist() == [255, 0, 10]


if __name__ == '__main__':
    unittest.main()
