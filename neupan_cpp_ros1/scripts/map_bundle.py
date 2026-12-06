#!/usr/bin/env python3
"""Disk-backed 3D snapshots, atomic 2D/3D bundles and manual LIO alignment.

ROS independent. Coordinates in every exported file are the saved map frame.
"""
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import tempfile
import uuid

import numpy as np
import yaml

def yaw_rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def checked_rotation(value):
    r = np.asarray(value, dtype=float)
    if (r.shape != (3, 3) or not np.all(np.isfinite(r)) or
            not np.allclose(r.T@r, np.eye(3), atol=1e-5) or abs(np.linalg.det(r)-1.) > 1e-5):
        raise ValueError('Invalid rigid rotation')
    return r


def quaternion_from_matrix(matrix):
    r = checked_rotation(matrix)
    # Eigenvector form also handles rotations close to 180 degrees.
    k = np.array([[r[0, 0]-r[1, 1]-r[2, 2], r[1, 0]+r[0, 1], r[2, 0]+r[0, 2], r[2, 1]-r[1, 2]],
                  [r[1, 0]+r[0, 1], r[1, 1]-r[0, 0]-r[2, 2], r[2, 1]+r[1, 2], r[0, 2]-r[2, 0]],
                  [r[2, 0]+r[0, 2], r[2, 1]+r[1, 2], r[2, 2]-r[0, 0]-r[1, 1], r[1, 0]-r[0, 1]],
                  [r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1], r.trace()]])/3.
    _, vectors = np.linalg.eigh(k)
    q = vectors[:, -1]
    return q if q[3] >= 0. else -q


def manual_alignment(x, y, yaw, lio_rotation, lio_translation, metadata):
    """map_T_lio = requested_map_T_base * inverse(lio_T_base).

    Use the saved floor height/base offset and saved roll/pitch, rather than
    zeroing the 30-degree installed sensor tilt or copying an old LIO origin.
    """
    r = checked_rotation(lio_rotation)
    t = np.asarray(lio_translation, dtype=float)
    plane = np.asarray(metadata['ground_plane'], dtype=float)
    offset = float(metadata['base_ground_offset'])
    if (t.shape != (3,) or plane.shape != (3,) or
            not np.all(np.isfinite([x, y, yaw, offset, *t, *plane]))):
        raise ValueError('Invalid initial pose or saved floor')
    level = checked_rotation(metadata['base_level_rotation'])
    desired = yaw_rotation(yaw)@level
    base = np.array([x, y, plane[0]*x+plane[1]*y+plane[2]+offset])
    alignment = desired@r.T
    return alignment, base-alignment@t


class CloudSnapshot:
    """An immutable on-disk snapshot, streamed into the exported PCD."""
    def __init__(self, path, point_count):
        self.path, self.point_count = Path(path), point_count

    def iter_chunks(self, size=32768):
        with sqlite3.connect(str(self.path)) as connection:
            cursor = connection.execute('SELECT x,y,z FROM points')
            while True:
                rows = cursor.fetchmany(size)
                if not rows:
                    break
                yield np.asarray(rows, dtype='<f4')

    def close(self):
        self.path.unlink(missing_ok=True)


class VoxelCloud:
    """One real return per voxel, persisted on disk without a point-count cap."""
    def __init__(self, voxel_size=.04, cache_path=None):
        if not math.isfinite(voxel_size) or not .01 <= voxel_size <= .5:
            raise ValueError('pcd_voxel_size must be between 0.01 and 0.5 m')
        self.voxel_size = float(voxel_size)
        self.temporary = cache_path is None
        if cache_path is None:
            fd, cache_path = tempfile.mkstemp(prefix='neupan_cloud_', suffix='.sqlite')
            os.close(fd)
        self.path = Path(cache_path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.connection = sqlite3.connect(str(self.path), check_same_thread=False, timeout=30.)
        self.connection.execute('PRAGMA journal_mode=WAL')
        self.connection.execute('PRAGMA synchronous=NORMAL')
        self.connection.execute('PRAGMA cache_size=-16384')
        self.connection.execute('CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT)')
        old = self.connection.execute("SELECT value FROM metadata WHERE key='voxel_size'").fetchone()
        if old is not None and float(old[0]) != self.voxel_size:
            self.connection.close()
            raise ValueError('Voxel size differs from the existing disk cache')
        self.connection.execute('INSERT OR IGNORE INTO metadata VALUES (?,?)', ('voxel_size', str(self.voxel_size)))
        self.connection.execute('CREATE TABLE IF NOT EXISTS points '
            '(ix INTEGER,iy INTEGER,iz INTEGER,x REAL,y REAL,z REAL,PRIMARY KEY(ix,iy,iz)) WITHOUT ROWID')
        self.connection.commit()
        self.point_count = self.connection.execute('SELECT COUNT(*) FROM points').fetchone()[0]
        self.error = ''

    def add(self, points):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        p = p[np.all(np.isfinite(p), axis=1)]
        if not len(p):
            return
        voxels = np.floor(p/self.voxel_size).astype(np.int64)
        _, indices = np.unique(voxels, axis=0, return_index=True)
        rows = [(int(voxels[i, 0]), int(voxels[i, 1]), int(voxels[i, 2]),
                 float(p[i, 0]), float(p[i, 1]), float(p[i, 2])) for i in indices]
        before = self.connection.total_changes
        try:
            with self.connection:
                self.connection.executemany('INSERT OR IGNORE INTO points VALUES (?,?,?,?,?,?)', rows)
            self.point_count += self.connection.total_changes-before
        except sqlite3.Error as exc:
            # A real I/O failure is different from an artificial size limit.
            # Never call a snapshot complete after losing observations to disk errors.
            self.error = str(exc)
            raise

    def snapshot(self):
        if self.error:
            raise ValueError('3D disk cache error: '+self.error)
        path = self.path.with_name('.snapshot_'+uuid.uuid4().hex+'.sqlite')
        try:
            with sqlite3.connect(str(path)) as copy:
                self.connection.backup(copy)
            return CloudSnapshot(path, self.point_count)
        except Exception:
            path.unlink(missing_ok=True)
            raise

    def points(self):
        # Convenience for small tests. Production export streams the snapshot.
        return np.asarray(self.connection.execute('SELECT x,y,z FROM points').fetchall(), dtype='<f4').reshape(-1, 3)

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        if self.temporary:
            for suffix in ('', '-wal', '-shm'):
                Path(str(self.path)+suffix).unlink(missing_ok=True)


def _digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def _atomic(path, data):
    path = Path(path)
    tmp = path.with_name('.'+path.name+'.'+uuid.uuid4().hex+'.tmp')
    try:
        with tmp.open('xb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(tmp), str(path))
    finally:
        if tmp.exists():
            tmp.unlink()


def _atomic_pcd(path, count, chunks):
    tmp = path.with_name('.'+path.name+'.'+uuid.uuid4().hex+'.tmp')
    try:
        with tmp.open('xb') as stream:
            header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
                      'COUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n') % (count, count)
            stream.write(header.encode())
            written = 0
            for chunk in chunks:
                data = np.asarray(chunk, dtype='<f4').reshape(-1, 3)
                if not np.isfinite(data).all():
                    raise ValueError('Nonfinite 3D snapshot')
                stream.write(data.tobytes())
                written += len(data)
            if written != count:
                raise ValueError('3D snapshot point count changed during export')
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(tmp), str(path))
    finally:
        tmp.unlink(missing_ok=True)


def save_bundle(grid, resolution, origin, points, metadata, directory_2d, directory_3d,
                prefix='map'):
    grid = np.asarray(grid)
    origin = list(map(float, origin))
    if isinstance(points, CloudSnapshot):
        count, chunks = points.point_count, points.iter_chunks()
    else:
        p = np.asarray(points, dtype='<f4').reshape(-1, 3)
        if not np.isfinite(p).all():
            raise ValueError('Nonfinite 3D snapshot')
        count, chunks = len(p), (p[i:i+32768] for i in range(0, len(p), 32768))
    if (grid.ndim != 2 or not grid.size or grid.size > 4000000 or
            not np.isin(grid, [-1, 0, 100]).all() or len(origin) != 3 or
            not math.isfinite(resolution) or resolution <= 0. or
            not np.isfinite(origin).all() or count <= 0):
        raise ValueError('Cannot save an empty/invalid 2D or 3D map')
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', prefix):
        raise ValueError('Map prefix must use 1-64 letters, digits, underscores or hyphens')
    a, b = Path(directory_2d).expanduser().resolve(), Path(directory_3d).expanduser().resolve()
    a.mkdir(parents=True, exist_ok=True)
    b.mkdir(parents=True, exist_ok=True)
    name = prefix+'_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+uuid.uuid4().hex[:6]
    pgm, config, manifest, pcd = a/(name+'.pgm'), a/(name+'.yaml'), a/(name+'_session.json'), b/(name+'.pcd')
    created = []
    try:
        image = np.where(grid == 100, 0, np.where(grid == 0, 254, 205)).astype('uint8')[::-1]
        _atomic(pgm, ('P5\n%d %d\n255\n' % (grid.shape[1], grid.shape[0])).encode()+image.tobytes())
        created.append(pgm)
        _atomic_pcd(pcd, count, chunks)
        created.append(pcd)
        meta = dict(metadata, schema='neupan-map-bundle-v1', frame='map',
                    resolution=float(resolution), origin=origin,
                    width=int(grid.shape[1]), height=int(grid.shape[0]), point_count=count,
                    image=pgm.name, image_sha256=_digest(pgm),
                    cloud3d=os.path.relpath(str(pcd), str(a)), cloud3d_sha256=_digest(pcd),
                    note='Load both maps; manually initialize map->camera_init with /initialpose before navigation.')
        # Tests may use a namespaced map frame.
        meta['frame'] = metadata.get('frame', 'map')
        _atomic(manifest, (json.dumps(meta, indent=2, allow_nan=False)+'\n').encode())
        created.append(manifest)
        # YAML is the commit marker. A failed save never exposes a loadable half-bundle.
        document = dict(image=pgm.name, resolution=float(resolution), origin=origin,
                        negate=0, occupied_thresh=.65, free_thresh=.196, neupan_bundle=manifest.name)
        _atomic(config, yaml.safe_dump(document, sort_keys=False).encode())
        return config
    except Exception:
        for path in created:
            path.unlink(missing_ok=True)
        raise


def read_pgm(path):
    data = Path(path).read_bytes()
    pos = 0

    def token():
        nonlocal pos
        while pos < len(data):
            if data[pos] in b' \r\n\t':
                pos += 1
            elif data[pos] == ord('#'):
                while pos < len(data) and data[pos] != 10:
                    pos += 1
            else:
                break
        start = pos
        while pos < len(data) and data[pos] not in b' \r\n\t':
            pos += 1
        if start == pos:
            raise ValueError('Incomplete PGM header/data')
        return data[start:pos]

    magic, width, height, maximum = token(), int(token()), int(token()), int(token())
    if magic not in (b'P5', b'P2') or not 0 < width*height <= 4000000 or width <= 0 or height <= 0 or maximum != 255:
        raise ValueError('Unsupported PGM dimensions/format')
    if magic == b'P5':
        if pos >= len(data) or data[pos] not in b' \t\r\n':
            raise ValueError('PGM missing binary separator')
        pos += 2 if data[pos:pos+2] == b'\r\n' else 1
        if len(data)-pos != width*height:
            raise ValueError('PGM byte count mismatch')
        pixels = np.frombuffer(data, dtype=np.uint8, offset=pos).reshape(height, width)
    else:
        values = np.array([int(token()) for _ in range(width*height)])
        if ((values < 0) | (values > 255)).any():
            raise ValueError('Invalid PGM pixel')
        pixels = values.astype('uint8').reshape(height, width)
    return pixels[::-1].copy()


def read_pcd(path):
    with Path(path).open('rb') as stream:
        header = {}
        for _ in range(30):
            line = stream.readline(4096).decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *value = line.split()
            header[key] = value
            if key == 'DATA':
                break
        else:
            raise ValueError('Incomplete PCD header')
        count = int(header.get('POINTS', ['0'])[0])
        if (header.get('FIELDS') != ['x', 'y', 'z'] or header.get('SIZE') != ['4', '4', '4'] or
                header.get('TYPE') != ['F', 'F', 'F'] or header.get('COUNT') != ['1', '1', '1'] or
                header.get('DATA') != ['binary'] or count <= 0 or
                int(header.get('WIDTH', ['0'])[0])*int(header.get('HEIGHT', ['0'])[0]) != count):
            raise ValueError('Expected this exporter\'s binary XYZ PCD')
        offset = stream.tell()
    if Path(path).stat().st_size-offset != count*12:
        raise ValueError('PCD byte count mismatch')
    points = np.memmap(path, mode='r', dtype='<f4', offset=offset, shape=(count, 3))
    for start in range(0, count, 65536):
        if not np.isfinite(points[start:start+65536]).all():
            raise ValueError('Nonfinite PCD coordinates')
    return points


def load_bundle(path):
    path = Path(path).expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or not config.get('neupan_bundle'):
        raise ValueError('Missing paired 3D/session metadata; export both maps with this version\'s save_map service')
    manifest = path.parent/config['neupan_bundle']
    meta = json.loads(manifest.read_text())
    if meta.get('schema') != 'neupan-map-bundle-v1':
        raise ValueError('Unsupported saved map bundle')
    pgm, pcd = path.parent/config['image'], manifest.parent/meta['cloud3d']
    if _digest(pgm) != meta['image_sha256'] or _digest(pcd) != meta['cloud3d_sha256']:
        raise ValueError('Saved 2D/3D map checksum mismatch')
    pixels, points = read_pgm(pgm), read_pcd(pcd)
    probability = (255.-pixels)/255. if not config.get('negate', 0) else pixels/255.
    free, occupied = float(config['free_thresh']), float(config['occupied_thresh'])
    resolution, origin = float(config['resolution']), np.asarray(config['origin'], dtype=float)
    if (not 0 <= free < occupied <= 1 or not math.isfinite(resolution) or resolution <= 0 or
            origin.shape != (3,) or not np.isfinite(origin).all() or
            resolution != meta['resolution'] or not np.allclose(origin, meta['origin'], atol=1e-10) or
            pixels.shape != (meta['height'], meta['width']) or len(points) != meta['point_count']):
        raise ValueError('Map geometry/threshold metadata mismatch')
    grid = np.full(pixels.shape, -1, dtype=np.int8)
    grid[probability < free] = 0
    grid[probability > occupied] = 100
    # Validate the data used for 6-DoF LIO-origin alignment before publishing anything.
    manual_alignment(0., 0., 0., np.eye(3), np.zeros(3), meta)
    return dict(yaml=str(path), pgm=str(pgm), pcd=str(pcd), grid=grid, points=points,
                resolution=resolution, origin=origin, metadata=meta)
