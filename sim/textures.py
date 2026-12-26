"""Procedural textures (at most 1K, no downloads). cuVSLAM needs something to track on the walls."""

from pathlib import Path
import struct
import zlib

import numpy as np

SIZE = 1024
TILE_M = 2.0            # one texture covers 2 x 2 m


def write_png(path: Path, rgb: np.ndarray):
    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body))
    h, w = rgb.shape[:2]
    raw = np.concatenate([np.zeros((h, 1), np.uint8), rgb.reshape(h, -1)], 1).tobytes()
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def _octaves(rng, sizes, weights, shape=(SIZE, SIZE)):
    """Tileable value noise, 0..1."""
    total = np.zeros(shape)
    for n, weight in zip(sizes, weights):
        nx, ny = (n, n) if np.isscalar(n) else n
        grid = rng.random((ny, nx))
        y = np.arange(shape[0]) * ny / shape[0]
        x = np.arange(shape[1]) * nx / shape[1]
        yi, xi = y.astype(int), x.astype(int)
        fy, fx = (y - yi)[:, None], (x - xi)[None]
        a, b = grid[yi][:, xi], grid[yi][:, (xi + 1) % nx]
        c, d = grid[(yi + 1) % ny][:, xi], grid[(yi + 1) % ny][:, (xi + 1) % nx]
        total += weight * ((a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy)
    return total / sum(weights)


def make(kind: str, seed=1) -> np.ndarray:
    rng = np.random.default_rng(seed)
    if kind == 'noise':             # plaster with stains and pictures' worth of corners
        v = _octaves(rng, (8, 32, 128, 512), (3, 2, 2, 2))
        rgb = (120 + 130 * v)[..., None] * [1.0, 0.98, 0.93]
        for _ in range(60):
            x, y = rng.integers(0, SIZE - 90, 2)
            w, h = rng.integers(12, 90, 2)
            rgb[y:y + h, x:x + w] *= rng.uniform(0.35, 0.9, 3)
    elif kind == 'wood':            # planks of 12.5 cm along x
        v = _octaves(rng, ((8, 256), (16, 512), 128), (3, 2, 1))
        plank = np.repeat(rng.uniform(0.75, 1.1, 16), SIZE // 16)[:, None]
        rgb = ((90 + 90 * v) * plank)[..., None] * [1.0, 0.78, 0.55]
        rgb[::SIZE // 16] *= 0.4
    elif kind == 'carpet':
        rgb = (60 + 120 * _octaves(rng, (16, 256, 512), (1, 2, 3)))[..., None] * [0.75, 0.8, 1.0]
    else:
        raise ValueError(f'Unknown texture {kind!r}')
    return np.clip(rgb, 0, 255).astype(np.uint8)


def texture_file(kind: str, folder: Path) -> Path:
    path = folder / f'{kind}.png'
    if not path.exists():
        folder.mkdir(parents=True, exist_ok=True)
        write_png(path, make(kind))
    return path
