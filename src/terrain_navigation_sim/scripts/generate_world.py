#!/usr/bin/env python3
"""Build a georeferenced Aerostack2 world from PNOA elevation, LiDAR and RGB data."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from jinja2 import Template
import numpy as np
from osgeo import gdal
from PIL import Image
from pyproj import CRS, Transformer
from terrain_navigation_evaluation.terrain_surface import surface_height
import yaml


gdal.UseExceptions()


@dataclass
class Grid:
    """Square map in metres, with its northern edge in the first array row."""

    crs: CRS
    x: float
    y: float
    size: float
    cells: int

    @property
    def step(self):
        """Return the distance between adjacent mesh vertices."""
        return self.size / self.cells

    def bounds(self, padding=0):
        """Get west, south, east and north coordinates."""
        r = self.size / 2 + padding
        return self.x - r, self.y - r, self.x + r, self.y + r


def transform(source, target, x, y):
    """Use longitude/easting first regardless of the EPSG axis order."""
    return Transformer.from_crs(source, target, always_xy=True).transform(x, y, errcheck=True)


def make_grid(args, dem, cloud):
    """Use the cloud CRS for PDAL, or a local UTM zone for raster-only worlds."""
    if cloud:
        wkt = cloud.get('srs', {}).get('horizontal')
        if not wkt and not args.lidar_crs:
            raise ValueError('LiDAR sin CRS. Indica --lidar-crs EPSG:XXXXX.')
        crs = CRS.from_user_input(args.lidar_crs or wkt)
        if not crs.is_projected or crs.axis_info[0].unit_conversion_factor != 1:
            raise ValueError('El LiDAR debe estar proyectado en metros, por ejemplo UTM.')
        b = cloud['bounds']
        x, y = [(b['min' + axis] + b['max' + axis]) / 2 for axis in 'xy']
        if args.center:
            x, y = transform(4326, crs, *reversed(args.center))
        half = args.size / 2
        if (x + half <= b['minx'] or x - half >= b['maxx'] or
                y + half <= b['miny'] or y - half >= b['maxy']):
            raise ValueError('El recorte no coincide con el LiDAR.')
    else:
        if args.center:
            lat, lon = args.center
        else:
            xy = gdal.ApplyGeoTransform(
                dem.GetGeoTransform(), dem.RasterXSize / 2, dem.RasterYSize / 2)
            lon, lat = transform(dem.GetProjection(), 4326, *xy)
        zone = min(60, math.floor((lon + 180) / 6) + 1)
        crs = CRS.from_epsg((32600 if lat >= 0 else 32700) + zone)
        x, y = transform(4326, crs, lon, lat)
    cells = 2 * math.ceil(args.size / (2 * args.step))
    if not 4 <= cells <= 1024:
        raise ValueError('Ajusta --size y --step para obtener de 4 a 1024 celdas por lado.')
    return Grid(crs, x, y, args.size, cells)


def raster(path, bands):
    """Check that the input really is a georeferenced raster."""
    ds = gdal.Open(str(path))
    if not ds.GetProjection() or ds.RasterCount < bands:
        raise ValueError(f'{path} necesita CRS y al menos {bands} banda(s).')
    return ds


def warp(ds, grid, pixels, padding=0):
    """Resample to the requested area and reject missing coverage."""
    cropped = gdal.Warp(
        '', ds, format='MEM', dstSRS=grid.crs.to_wkt(),
        outputBounds=grid.bounds(padding), width=pixels, height=pixels,
        resampleAlg='bilinear', dstAlpha=True, errorThreshold=0)
    if not np.all(cropped.GetRasterBand(cropped.RasterCount).ReadAsArray()):
        raise ValueError(f'{ds.GetDescription()} no cubre todo el recorte. '
                         'Revisa --center y --size o los píxeles sin datos.')
    return cropped


def lidar_band(path, grid, dimension):
    """Rasterize a single LAS dimension using PDAL in streaming mode."""
    elevation = dimension == 'Z'
    pixels = grid.cells + 1 if elevation else grid.cells
    west, south, _, _ = grid.bounds(grid.step / 2 if elevation else 0)
    with TemporaryDirectory() as tmp:
        target = str(Path(tmp) / 'band.tif')
        pipeline = [
            str(path.resolve()),
            {'type': 'filters.range', 'limits': 'Classification![7:7],Classification![18:18]'},
            {'type': 'writers.gdal', 'filename': target, 'dimension': dimension,
             'resolution': grid.step, 'origin_x': west, 'origin_y': south,
             'width': pixels, 'height': pixels, 'radius': grid.step / math.sqrt(2),
             'output_type': 'max' if elevation else 'mean',
             'data_type': 'float', 'nodata': -9999},
        ]
        print(f'Procesando LiDAR ({dimension})…', flush=True)
        subprocess.run(['pdal', 'pipeline', '--stdin', '--stream'], check=True,
                       input=json.dumps(pipeline), text=True)
        ds = gdal.Open(target, gdal.GA_Update)
        if not elevation:
            # Interpolate gaps such as water only in the approximate colour texture.
            gdal.FillNodata(ds.GetRasterBand(1), None, pixels * 2, 0)
        data = ds.ReadAsArray()
        ds = None
    data[data == -9999] = np.nan
    if not np.isfinite(data).any():
        raise ValueError('Sin puntos LiDAR válidos en el recorte.')
    return data


def texture(args, grid, cloud):
    """Prefer a real orthophoto, otherwise approximate RGB from laser returns."""
    if args.ortho:
        ds = raster(args.ortho, 3)
        if ds.GetRasterBand(1).DataType != gdal.GDT_Byte:
            raise ValueError('Se requiere una ortofoto RGB de 8 bits por canal.')
        rgb = warp(ds, grid, args.pixels).ReadAsArray()[:3]
    else:
        channels = ('Red', 'Green', 'Blue')
        if not cloud or not set(channels).issubset(re.split(r',\s*', cloud['dimensions'])):
            raise ValueError('Indica --ortho o proporciona un LiDAR con RGB.')
        rgb = np.stack([lidar_band(args.lidar, grid, d) for d in channels])
        if rgb.max() > 255:
            rgb /= 256
    return Image.fromarray(rgb.transpose(1, 2, 0).astype(np.uint8))


def spawn_point(z, grid):
    """Find a nearby flat 3x3 neighbourhood for the initial UAV pose."""
    patches = np.lib.stride_tricks.sliding_window_view(z, (3, 3))
    spread = np.pad(np.ptp(patches, axis=(2, 3)), 1, constant_values=np.inf)
    rows, cols = np.indices(z.shape) - grid.cells // 2
    distance = np.hypot(rows, cols)
    flat = (spread <= 0.3) & (distance * grid.step <= 50)
    if not flat.any():
        print('Sin zona plana cercana. Comprueba el punto de despegue en Gazebo.')
        return grid.cells // 2, grid.cells // 2
    return np.unravel_index(np.argmin(np.where(flat, distance, np.inf)), z.shape)


def write_mesh(directory, grid, z):
    """Write north-up texture coordinates and upward-facing metric triangles."""
    (directory / 'terrain.mtl').write_text(
        'newmtl pnoa\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd texture.png\n')
    n = grid.cells
    dy, dx = np.gradient(z, grid.step)
    length = np.sqrt(1 + dx ** 2 + dy ** 2)
    with (directory / 'terrain.obj').open('w') as stream:
        stream.write('mtllib terrain.mtl\no terrain\n')
        for r, c in np.ndindex(z.shape):
            x = (c - n // 2) * grid.step
            y = (n // 2 - r) * grid.step
            stream.write(f'v {x:.5f} {y:.5f} {z[r, c]:.4f}\nvt {c/n:.8f} {1-r/n:.8f}\n')
            normal = (-dx[r, c], dy[r, c], 1)
            stream.write('vn ' + ' '.join(f'{v/length[r, c]:.6f}' for v in normal) + '\n')
        stream.write('usemtl pnoa\n')
        for r, c in np.ndindex((n, n)):
            i = r * (n + 1) + c + 1
            a, b, d, e = (f'{j}/{j}/{j}' for j in (i, i + 1, i + n + 1, i + n + 2))
            stream.write(f'f {a} {d} {b}\nf {b} {d} {e}\n')


def reference_pose(reference, grid, z):
    """Keep the original coordinate frame and check clearance over the new mesh."""
    data = yaml.safe_load(reference.read_text())
    origin = data['origin']
    x, y = transform(4326, grid.crs, origin['longitude'], origin['latitude'])
    if math.hypot(x - grid.x, y - grid.y) > 0.01:
        raise ValueError('El centro del mundo de referencia no coincide con el recorte.')
    xyz = data['drones'][0]['xyz']
    c = grid.cells / 2 + xyz[0] / grid.step
    r = grid.cells / 2 - xyz[1] / grid.step
    ground = surface_height(z, r, c)
    if not math.isfinite(ground):
        raise ValueError('El punto inicial de referencia está fuera del recorte.')
    if origin['altitude'] + xyz[2] <= ground:
        raise ValueError('El punto inicial quedaría dentro de la nueva superficie.')
    return origin, xyz


def write_maps(directory, grid, z, image, altitude):
    """Expose the exact rendered texture and height vertices in projected coordinates."""
    # VRT references the PNG without copying or recompressing the RGB pixels.
    west, south, east, north = grid.bounds()
    gdal.Translate(str(directory / 'texture.vrt'), str(directory / 'texture.png'),
                   format='VRT', outputSRS=grid.crs.to_wkt(),
                   outputBounds=(west, north, east, south))
    side = grid.cells + 1
    dem = gdal.GetDriverByName('GTiff').Create(
        str(directory / 'surface.tif'), side, side, 1, gdal.GDT_Float32,
        options=['TILED=YES', 'COMPRESS=DEFLATE', 'PREDICTOR=3'])
    dem.SetProjection(grid.crs.to_wkt())
    # Surface pixels are centred on vertices, including both boundary vertices.
    left, _, _, top = grid.bounds(grid.step / 2)
    dem.SetGeoTransform((left, grid.step, 0, top, 0, -grid.step))
    dem.GetRasterBand(1).WriteArray(z)
    dem.GetRasterBand(1).SetUnitType('m')
    dem.SetMetadataItem('AREA_OR_POINT', 'Point')
    dem = None
    metadata = {
        'crs': grid.crs.to_string(),
        'gazebo_origin_m': [grid.x, grid.y, altitude],
        'size_m': grid.size,
        'mesh_step_m': grid.step,
        'texture_m_per_pixel': grid.size / image.width,
    }
    (directory / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))


def write_world(directory, grid, z, image, reference=None, lidar_visual=False):
    """Reuse the installed simulator plugins and the project drone payload."""
    name = 'terrain_' + re.sub('[^a-zA-Z0-9_]', '_', directory.name)
    config = get_package_share_path('terrain_navigation_sim') / 'config/world.yaml'
    world = yaml.safe_load(config.read_text())
    drone = world['drones'][0]
    if reference:
        origin, drone['xyz'] = reference_pose(reference, grid, z)
    else:
        row, col = spawn_point(z, grid)
        lon, lat = transform(grid.crs, 4326, grid.x, grid.y)
        origin = dict(latitude=lat, longitude=lon, altitude=float(z[row, col]))
        drone['xyz'][:2] = [float((col - grid.cells // 2) * grid.step),
                            float((grid.cells // 2 - row) * grid.step)]
    altitude = origin['altitude']
    if lidar_visual:
        drone['payload'] = [p for p in drone['payload'] if p['model_type'] != 'gps']
        drone['payload'].append(dict(model_name='lidar', model_type='lidar_3d',
                                     xyz=[0.26, 0, 0.04], rpy=[0, math.radians(15), 0]))
    world.update(world_name=name, origin=origin)
    template = get_package_share_path('as2_gazebo_assets') / 'worlds/empty.sdf.jinja'
    root = ET.fromstring(Template(template.read_text()).render(use_origin=True, origin=origin))
    scene = root.find('world')
    scene.set('name', name)
    for include in scene.findall('include'):
        if include.findtext('uri') == 'model://ground_plane':
            scene.remove(include)
    model = ET.SubElement(scene, 'model', name='terrain')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='surface')
    for kind in ('visual', 'collision'):
        element = ET.SubElement(link, kind, name=kind)
        mesh = ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = 'terrain.obj'
    directory.mkdir(parents=True, exist_ok=True)
    write_mesh(directory, grid, z - altitude)
    image.save(directory / 'texture.png')
    write_maps(directory, grid, z, image, altitude)
    ET.indent(root)
    ET.ElementTree(root).write(directory / f'{name}.sdf', encoding='utf-8')
    (directory / 'world.yaml').write_text(yaml.safe_dump(world, sort_keys=False))
    print(f"Origen WGS84 ({origin['latitude']:.7f}, {origin['longitude']:.7f}), "
          f"cota {altitude:.2f} m. UAV {drone['xyz']}")
    print(f'ros2 launch terrain_navigation_sim simulation.launch.py '
          f'world:="{directory / "world.yaml"}"')


def generate(args):
    """Align the inputs, merge surface heights, and export a complete world."""
    dem = raster(args.dem, 1)
    cloud = None
    if args.lidar:
        cloud = json.loads(subprocess.check_output(
            ['pdal', 'info', '--summary', str(args.lidar)]))['summary']
    grid = make_grid(args, dem, cloud)
    # Pixel centres coincide with vertices. Texture edges coincide with mesh edges.
    ds = warp(dem, grid, grid.cells + 1, grid.step / 2)
    z = ds.GetRasterBand(1).ReadAsArray().astype(np.float32)
    if not np.isfinite(z).all():
        raise ValueError('El modelo de elevación contiene datos no válidos.')
    image = texture(args, grid, cloud)
    if cloud:
        heights = lidar_band(args.lidar, grid, 'Z')
        np.copyto(z, heights, where=np.isfinite(heights))
        print(f'Vertices con datos LiDAR: {np.isfinite(heights).mean():.2%}')
    write_world(args.output.resolve(), grid, z, image, args.reference_world, args.lidar_visual)


def main():
    """Parse command line options."""
    parser = argparse.ArgumentParser(description='Genera un mundo PNOA para Gazebo y AS2.')
    parser.add_argument('--dem', required=True, type=Path, help='GeoTIFF MDS o MDT en metros')
    parser.add_argument('--lidar', type=Path, help='Nube LAS/LAZ en coordenadas métricas')
    parser.add_argument('--lidar-crs', help='CRS del LiDAR si falta o es incorrecto')
    parser.add_argument('--ortho', type=Path, help='Ortofoto RGB GeoTIFF de 8 bits')
    parser.add_argument('--output', type=Path, required=True, help='Directorio del mundo')
    parser.add_argument('--reference-world', type=Path,
                        help='world.yaml con el origen y posición inicial que se conservarán')
    parser.add_argument('--lidar-visual', action='store_true',
                        help='UAV con cámara y LiDAR 3D sin receptor GPS')
    parser.add_argument('--center', type=float, nargs=2, metavar=('LAT', 'LON'),
                        help='Centro WGS84, por defecto el del LiDAR o del DEM')
    parser.add_argument('--size', type=float, default=1000, help='Lado en metros (1000)')
    parser.add_argument('--step', type=float, default=2, help='Paso máximo en metros (2)')
    parser.add_argument('--pixels', type=int, default=2048, help='Lado de la ortofoto (2048 px)')
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.step, args.size)):
        parser.error('--size y --step deben ser positivos y finitos.')
    if not 1 <= args.pixels <= 8192:
        parser.error('--pixels debe estar entre 1 y 8192.')
    if args.center and not (abs(args.center[0]) <= 90 and abs(args.center[1]) <= 180):
        parser.error('Indica --center LAT LON en grados WGS84.')
    try:
        generate(args)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
