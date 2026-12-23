#!/usr/bin/env python3
"""
Generate a static Gazebo terrain model (relief + satellite texture) for a scene yaml.

The terrain covers every object and drone of the scene plus a margin, and lives in the world
frame of the scene: ENU meters anchored at `origin`, z=0 at the origin altitude.

It is split into square tiles so that physics only tests the collision tile under each drone and
the renderer can cull what is out of view. Tiles that are entirely sea are skipped: the world
template already has an ocean.

Models are cached by content (origin, extent, resolution...), so a scene is only generated once
and changing its origin generates a new one. The model directory is the last line of stdout.

Usage:
    generate_terrain.py config/montana_viena.yaml
    generate_terrain.py config/montana_viena.yaml --spacing 30 --no-texture
"""

import argparse
import hashlib
import json
import math
import os
import shutil
import sys
import tempfile
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

# Bump when the generated files change, to invalidate the cached models
FORMAT_VERSION = 4

# Same sources as the GCS 3D view (MapTerrainGround.jsx)
DEM_URL = 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png'
IMAGERY_URL = 'https://mt1.google.com/vt/lyrs=s&hl=en&x={x}&y={y}&z={z}'
DEM_ZOOM = 14
TILE_PX = 256

MAX_TRIANGLES = 2_000_000
MAX_TEXTURE_PX = 8192
SEABED_SIZE_M = 30000  # same as the coast_waves model
HEIGHT_TOLERANCE_M = 2.0  # objects closer than this to the ground get it leveled under them
SEA_LEVEL_M = 0.3  # lower ground is sea: the shore of the DEM is a fringe of a few centimeters
SEABED_DEPTH_M = 2.0  # the DEM is 0 m on the sea, which would stick out of the ocean of the world

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
WGS84_E2 = WGS84_F * (2 - WGS84_F)


def log(message):
    print(message, file=sys.stderr, flush=True)


# --- Geodesy -----------------------------------------------------------------

def geodetic_to_ecef(lat, lon, alt):
    n = WGS84_A / np.sqrt(1 - WGS84_E2 * np.sin(lat) ** 2)
    return ((n + alt) * np.cos(lat) * np.cos(lon),
            (n + alt) * np.cos(lat) * np.sin(lon),
            (n * (1 - WGS84_E2) + alt) * np.sin(lat))


def enu_to_geodetic(east, north, up, origin):
    """ENU meters at origin (lat deg, lon deg, alt) -> lat deg, lon deg, alt.

    Same conversion as the Gazebo NavSat sensor, so a drone over a point of the terrain reports
    the coordinates of that point.
    """
    lat0, lon0 = math.radians(origin[0]), math.radians(origin[1])
    x0, y0, z0 = geodetic_to_ecef(lat0, lon0, origin[2])
    sin_lat, cos_lat = math.sin(lat0), math.cos(lat0)
    sin_lon, cos_lon = math.sin(lon0), math.cos(lon0)
    x = x0 - sin_lon * east - sin_lat * cos_lon * north + cos_lat * cos_lon * up
    y = y0 + cos_lon * east - sin_lat * sin_lon * north + cos_lat * sin_lon * up
    z = z0 + cos_lat * north + sin_lat * up

    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1 - WGS84_E2))
    for _ in range(4):
        n = WGS84_A / np.sqrt(1 - WGS84_E2 * np.sin(lat) ** 2)
        alt = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - WGS84_E2 * n / (n + alt)))
    return np.degrees(lat), np.degrees(np.arctan2(y, x)), alt


def lat_lon_to_pixel(lat, lon, zoom):
    """Global Web Mercator pixel coordinates (float) at a zoom level."""
    size = TILE_PX * 2 ** zoom
    lat_rad = np.radians(lat)
    px = (np.asarray(lon) + 180) / 360 * size
    py = (1 - np.arcsinh(np.tan(lat_rad)) / math.pi) / 2 * size
    return px, py


# --- Map tiles ---------------------------------------------------------------

def fetch_tile(url_template, zoom, x, y, cache_dir):
    """Return the path of a map tile, downloading it if it is not cached."""
    source = hashlib.sha256(url_template.encode()).hexdigest()[:8]
    path = cache_dir / 'tiles' / source / str(zoom) / str(x) / f'{y}.img'
    if path.exists():
        return path
    request = urllib.request.Request(url_template.format(z=zoom, x=x, y=y),
                                     headers={'User-Agent': 'Mozilla/5.0'})
    for attempt in range(3):
        try:
            with urllib.request.urlopen(request, timeout=20) as response:
                data = response.read()
            break
        except OSError as error:
            if attempt == 2:
                raise RuntimeError(f'could not download tile {zoom}/{x}/{y}: {error}') from error
    path.parent.mkdir(parents=True, exist_ok=True)
    # Write and rename, so an interrupted run never leaves a truncated tile in the cache
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(data)
    os.replace(tmp.name, path)
    return path


class Mosaic:
    """Map tiles covering a set of points, sampled bilinearly by lat/lon."""

    def __init__(self, url_template, zoom, lat, lon, cache_dir):
        self.zoom = zoom
        px, py = lat_lon_to_pixel(lat, lon, zoom)
        # One extra pixel per side for the bilinear neighbours
        x0, x1 = (int(v // TILE_PX) for v in (px.min() - 1, px.max() + 1))
        y0, y1 = (int(v // TILE_PX) for v in (py.min() - 1, py.max() + 1))
        self.offset = (x0 * TILE_PX, y0 * TILE_PX)
        tiles = [(x, y) for y in range(y0, y1 + 1) for x in range(x0, x1 + 1)]
        log(f'  zoom {zoom}: {len(tiles)} map tiles')
        with ThreadPoolExecutor(8) as pool:
            paths = list(pool.map(
                lambda t: fetch_tile(url_template, zoom, t[0], t[1], cache_dir), tiles))
        self.data = np.zeros(((y1 - y0 + 1) * TILE_PX, (x1 - x0 + 1) * TILE_PX, 3), np.uint8)
        for (x, y), path in zip(tiles, paths):
            row, col = (y - y0) * TILE_PX, (x - x0) * TILE_PX
            with Image.open(path) as image:
                self.data[row:row + TILE_PX, col:col + TILE_PX] = np.asarray(image.convert('RGB'))

    def decode_terrarium(self):
        """RGB -> meters over sea level. Must run before sampling: RGB cannot be interpolated."""
        rgb = self.data.astype(np.float64)
        self.data = (rgb[..., 0] * 256 + rgb[..., 1] + rgb[..., 2] / 256 - 32768)[..., None]

    def sample(self, lat, lon):
        px, py = lat_lon_to_pixel(lat, lon, self.zoom)
        # The value of a pixel is that of its center
        fx, fy = px - self.offset[0] - 0.5, py - self.offset[1] - 0.5
        x, y = np.floor(fx).astype(int), np.floor(fy).astype(int)
        sx, sy = (fx - x)[..., None], (fy - y)[..., None]
        top = self.data[y, x] * (1 - sx) + self.data[y, x + 1] * sx
        bottom = self.data[y + 1, x] * (1 - sx) + self.data[y + 1, x + 1] * sx
        return top * (1 - sy) + bottom * sy


# --- Scene -------------------------------------------------------------------

def load_scene(path):
    with open(path) as file:
        scene = yaml.safe_load(file)
    origin = scene.get('origin')
    if not origin or len(origin) != 3:
        raise ValueError(f'{path}: needs `origin: [lat, lon, alt]`')
    entities = {
        name: (entity.get('type'), [float(v) for v in entity['pose']['xyz']])
        for name, entity in scene.items()
        if isinstance(entity, dict) and 'xyz' in (entity.get('pose') or {})
    }
    return [float(v) for v in origin], entities


def terrain_bounds(entities, margin, tile):
    """West, south, east, north of the scene (and its origin) plus a margin, in whole tiles."""
    xy = np.array([[0.0, 0.0]] + [xyz[:2] for _, xyz in entities.values()])
    low = np.floor((xy.min(0) - margin) / tile).astype(int) * tile
    high = np.ceil((xy.max(0) + margin) / tile).astype(int) * tile
    return [int(v) for v in (*low, *high)]


def interpolate_grid(heights, bounds, spacing, x, y):
    fx, fy = (x - bounds[0]) / spacing, (y - bounds[1]) / spacing
    col = min(int(fx), heights.shape[1] - 2)
    row = min(int(fy), heights.shape[0] - 2)
    sx, sy = fx - col, fy - row
    cell = heights[row:row + 2, col:col + 2]
    return float(np.array([1 - sy, sy]) @ cell @ np.array([1 - sx, sx]))


def check_entities(entities, heights, bounds, spacing):
    """Warn about entities whose z does not match the ground of the generated terrain."""
    mismatches = []
    for name, (_, (x, y, z)) in entities.items():
        ground = interpolate_grid(heights, bounds, spacing, x, y)
        if abs(z - ground) > HEIGHT_TOLERANCE_M:
            state = 'above' if z > ground else 'BELOW'
            mismatches.append(
                f'  {name}: z={z:.1f}, ground={ground:.1f} ({abs(z - ground):.1f} m {state})')
    if mismatches:
        log(f'[WARNING] {len(mismatches)} of {len(entities)} entities are more than '
            f'{HEIGHT_TOLERANCE_M:g} m off the ground:')
        log('\n'.join(mismatches))
    else:
        log(f'All {len(entities)} entities are within {HEIGHT_TOLERANCE_M:g} m of the ground')


def level_ground(entities, heights, amsl, sea, bounds, args):
    """Sink the sea and flatten the collision cell under each object on land to the object's z.

    The z of the scene and this terrain interpolate the elevation differently, and a few
    centimeters are enough to bury a base. Where cells of several objects meet the lowest wins,
    so nothing is buried.
    """
    west, south, _, _ = bounds
    step = args.collision_spacing // args.spacing
    leveled = np.full_like(heights, np.inf)
    for kind, (x, y, z) in entities.values():
        ground = interpolate_grid(heights, bounds, args.spacing, x, y)
        # The DEM is exactly 0 offshore, where objects need no ground
        offshore = interpolate_grid(amsl, bounds, args.spacing, x, y) < 0.05
        if kind != 'object' or offshore or abs(z - ground) > HEIGHT_TOLERANCE_M:
            continue
        row = int((y - south) // args.collision_spacing) * step
        col = int((x - west) // args.collision_spacing) * step
        cell = np.s_[row:row + step + 1, col:col + step + 1]
        leveled[cell] = np.minimum(leveled[cell], z)
    return np.where(np.isfinite(leveled), leveled, heights - SEABED_DEPTH_M * sea)


# --- Model files -------------------------------------------------------------

def write_obj(path, x, y, z, normals, uv=None):
    """Write a height grid (rows south to north, columns west to east) as an OBJ mesh.

    Collision meshes need normals too: DART drops meshes without them and then ODE aborts.
    """
    rows, cols = z.shape
    grid_x, grid_y = np.meshgrid(x, y)
    index = np.arange(1, rows * cols + 1).reshape(rows, cols)
    sw, se = index[:-1, :-1].ravel(), index[:-1, 1:].ravel()
    nw, ne = index[1:, :-1].ravel(), index[1:, 1:].ravel()
    # Counterclockwise seen from above: faces point up
    faces = np.concatenate([np.stack([sw, se, ne], 1), np.stack([sw, ne, nw], 1)])
    with open(path, 'w') as file:
        file.write('mtllib terrain.mtl\nusemtl terrain\n')
        np.savetxt(file, np.stack([grid_x.ravel(), grid_y.ravel(), z.ravel()], 1), 'v %.2f %.2f %.3f')
        np.savetxt(file, normals.reshape(-1, 3), 'vn %.4f %.4f %.4f')
        if uv is None:
            np.savetxt(file, np.repeat(faces, 2, axis=1), 'f %d//%d %d//%d %d//%d')
        else:
            np.savetxt(file, uv.reshape(-1, 2), 'vt %.6f %.6f')
            np.savetxt(file, np.repeat(faces, 3, axis=1), 'f %d/%d/%d %d/%d/%d %d/%d/%d')


def grid_normals(heights, spacing):
    """Normals of the whole grid, so the shading has no seams between tiles."""
    slope_y, slope_x = np.gradient(heights, spacing)
    normals = np.stack([-slope_x, -slope_y, np.ones_like(heights)], -1)
    return normals / np.linalg.norm(normals, axis=-1, keepdims=True)


def write_texture(path, bounds, origin, zoom, url, cache_dir):
    """Satellite image resampled from Web Mercator to the ENU rectangle of the terrain."""
    west, south, east, north = bounds
    resolution = 2 * math.pi * WGS84_A * math.cos(math.radians(origin[0])) / (TILE_PX * 2 ** zoom)
    width, height = (min(MAX_TEXTURE_PX, round(size / resolution))
                     for size in (east - west, north - south))
    x = west + (np.arange(width) + 0.5) * (east - west) / width
    y = north - (np.arange(height) + 0.5) * (north - south) / height
    grid_x, grid_y = np.meshgrid(x, y)
    lat, lon, _ = enu_to_geodetic(grid_x, grid_y, 0.0, origin)
    mosaic = Mosaic(url, zoom, lat, lon, cache_dir)
    image = np.empty((height, width, 3), np.uint8)
    for rows in np.array_split(np.arange(height), max(1, height // 512)):  # bounds the memory
        image[rows] = np.round(mosaic.sample(lat[rows], lon[rows]))
    Image.fromarray(image).save(path)
    log(f'  texture: {width}x{height} px')
    return image


def sdf_material(texture, color):
    if texture is None:
        return f'<ambient>{color} 1</ambient><diffuse>{color} 1</diffuse><specular>0 0 0 1</specular>'
    return ('<diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>'
            f'<albedo_map>materials/{texture}</albedo_map>'
            '<roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr>')


def write_sdf(path, name, tiles, textured, seabed_z):
    material = sdf_material('aerial.png' if textured else None, '0.35 0.4 0.25')
    parts = [f'<?xml version="1.0"?>\n<sdf version="1.9">\n  <model name="{name}">\n'
             '    <static>true</static>\n    <link name="ground">\n']
    for tile in tiles:
        parts.append(
            f'      <visual name="visual_{tile}"><cast_shadows>false</cast_shadows><geometry><mesh>'
            f'<uri>meshes/visual_{tile}.obj</uri></mesh></geometry>'
            f'<material>{material}</material></visual>\n'
            f'      <collision name="collision_{tile}"><geometry><mesh>'
            f'<uri>meshes/collision_{tile}.obj</uri></mesh></geometry></collision>\n')
    if seabed_z is not None:
        # The ocean of the world is translucent: without a bottom, the skipped tiles look paler
        parts.append(
            f'      <visual name="seabed"><pose>0 0 {seabed_z:.1f} 0 0 0</pose>'
            '<cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal>'
            f'<size>{SEABED_SIZE_M} {SEABED_SIZE_M}</size></plane></geometry><material>'
            f'{sdf_material("seabed.png" if textured else None, "0.05 0.12 0.17")}</material></visual>\n')
    parts.append('    </link>\n  </model>\n</sdf>\n')
    path.write_text(''.join(parts))


def write_model(directory, name, args, origin, bounds, heights, sea, occupied):
    west, south, east, north = bounds
    (directory / 'meshes').mkdir()
    # Placeholder that keeps the OBJ loader quiet: the actual material is in model.sdf
    (directory / 'meshes' / 'terrain.mtl').write_text('newmtl terrain\nKd 1 1 1\n')
    normals = grid_normals(heights, args.spacing)
    cells = args.tile // args.spacing
    step = args.collision_spacing // args.spacing
    tiles, skipped, triangles = [], 0, [0, 0]
    for row in range((north - south) // args.tile):
        for col in range((east - west) // args.tile):
            area = np.s_[row * cells:(row + 1) * cells + 1, col * cells:(col + 1) * cells + 1]
            if sea[area].all() and (row, col) not in occupied:
                skipped += 1
                continue
            tile = f'{row}_{col}'
            z = heights[area]
            x = west + col * args.tile + np.arange(cells + 1) * args.spacing
            y = south + row * args.tile + np.arange(cells + 1) * args.spacing
            u, v = np.meshgrid((x - west) / (east - west), (y - south) / (north - south))
            write_obj(directory / 'meshes' / f'visual_{tile}.obj', x, y, z,
                      normals[area], np.stack([u, v], -1))
            write_obj(directory / 'meshes' / f'collision_{tile}.obj',
                      x[::step], y[::step], z[::step, ::step], normals[area][::step, ::step])
            triangles[0] += 2 * cells ** 2
            triangles[1] += 2 * (cells // step) ** 2
            tiles.append(tile)
    log(f'  {len(tiles)} tiles of {args.tile} m ({skipped} of open sea skipped), '
        f'{triangles[0]} visual and {triangles[1]} collision triangles')

    if args.texture:
        (directory / 'materials').mkdir()
        image = write_texture(directory / 'materials' / 'aerial.png', bounds, origin,
                              args.texture_zoom, args.imagery_url, args.cache_dir)
        if sea.any():
            # Bottom with the usual color of the sea in the image, whose rows go north to south
            rows, cols = np.nonzero(sea[::-1])
            rows = rows * (image.shape[0] - 1) // (sea.shape[0] - 1)
            cols = cols * (image.shape[1] - 1) // (sea.shape[1] - 1)
            color = np.median(image[rows, cols], axis=0).astype(np.uint8)
            Image.fromarray(np.full((8, 8, 3), color)).save(directory / 'materials' / 'seabed.png')
    write_sdf(directory / 'model.sdf', name, tiles, args.texture,
              # Flat, so it has to be under the ocean at its corners, which curve down 35 m
              heights.min() - 40 if sea.any() else None)
    (directory / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n'
        '  <description>Generated by generate_terrain.py</description>\n</model>\n')


def parse_args():
    cache_home = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache')
    parser = argparse.ArgumentParser(description='Generate the Gazebo terrain of a scene yaml')
    parser.add_argument('scene', help='scene yaml with `origin: [lat, lon, alt]`')
    parser.add_argument('--margin', type=float, default=500, help='meters around the scene')
    parser.add_argument('--tile', type=int, default=480, help='tile side in meters')
    parser.add_argument('--spacing', type=int, default=15, help='meters between visual vertices')
    parser.add_argument('--collision-spacing', type=int, default=30,
                        help='meters between collision vertices')
    parser.add_argument('--texture-zoom', type=int, default=16, help='zoom of the satellite image')
    parser.add_argument('--no-texture', dest='texture', action='store_false')
    parser.add_argument('--imagery-url', default=IMAGERY_URL, help='template with {z} {x} {y}')
    parser.add_argument('--cache-dir', type=Path, default=cache_home / 'muav_gcs_gz')
    parser.add_argument('--force', action='store_true', help='regenerate even if cached')
    args = parser.parse_args()
    if min(args.tile, args.spacing, args.collision_spacing) <= 0 or args.margin < 0:
        parser.error('distances must be positive')
    if args.tile % args.collision_spacing or args.collision_spacing % args.spacing:
        parser.error('--tile must be a multiple of --collision-spacing, and that of --spacing')
    return args


def main():
    args = parse_args()
    origin, entities = load_scene(args.scene)
    bounds = terrain_bounds(entities, args.margin, args.tile)
    west, south, east, north = bounds
    log(f'Terrain of {args.scene}: {(east - west) / 1000:.1f} x {(north - south) / 1000:.1f} km')
    triangles = 2 * (east - west) * (north - south) // args.spacing ** 2
    if triangles > MAX_TRIANGLES:
        raise ValueError(f'{triangles} triangles is too much, increase --spacing')

    # Height of each vertex over the flat plane of the world, which only touches the Earth at the
    # origin: the ground curves away below it (0.8 m at 3 km, 7.8 m at 10 km). Drones hold their GPS
    # altitude, which follows that curve, so on a flat ground they would get lower with distance.
    # The z exported by the GCS and the ocean model have the same curvature.
    x = np.arange(west, east + 1, args.spacing, dtype=float)
    y = np.arange(south, north + 1, args.spacing, dtype=float)
    grid_x, grid_y = np.meshgrid(x, y)
    lat, lon, plane_alt = enu_to_geodetic(grid_x, grid_y, 0.0, origin)
    dem =Mosaic(DEM_URL, DEM_ZOOM, lat, lon, args.cache_dir)
    dem.decode_terrarium()
    amsl = dem.sample(lat, lon)[..., 0]
    heights = amsl - plane_alt
    log(f'  elevation: {amsl.min():.1f} to {amsl.max():.1f} m over sea level')

    ground = interpolate_grid(heights, bounds, args.spacing, 0.0, 0.0)
    log(f'  ground at the origin: {origin[2] + ground:.1f} m (yaml: {origin[2]:.1f} m)')
    check_entities(entities, heights, bounds, args.spacing)
    sea = amsl < SEA_LEVEL_M
    heights = level_ground(entities, heights, amsl, sea, bounds, args)

    # Tiles (row, column) with something on them, generated even if they are all sea
    occupied = sorted({(math.floor((py - south) / args.tile), math.floor((px - west) / args.tile))
                       for _, (px, py, _) in entities.values()})
    key = json.dumps([FORMAT_VERSION, origin, bounds, args.tile, args.spacing,
                      args.collision_spacing, occupied,
                      sorted(xyz for kind, xyz in entities.values() if kind == 'object'),
                      [args.texture_zoom, args.imagery_url] if args.texture else None])
    name = 'terrain_' + hashlib.sha256(key.encode()).hexdigest()[:12]
    target = args.cache_dir / 'terrain' / name
    if target.exists() and not args.force:
        log('  model already generated')
    else:
        target.parent.mkdir(parents=True, exist_ok=True)
        # Build aside and rename, so an interrupted run never leaves half a model in the cache
        staging = Path(tempfile.mkdtemp(dir=target.parent, prefix='.tmp_'))
        try:
            write_model(staging, name, args, origin, bounds, heights, sea, occupied)
            staging.chmod(0o755)
            if target.exists():
                shutil.rmtree(target)
            staging.rename(target)
        finally:
            shutil.rmtree(staging, ignore_errors=True)
    print(target)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, yaml.YAMLError) as error:
        sys.exit(f'[ERROR] {error}')
