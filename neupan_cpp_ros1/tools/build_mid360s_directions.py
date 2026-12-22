#!/usr/bin/env python3
"""Compress a stationary angular recording into simulator rays. No room geometry.

Input npz: angles [N,2] int16 azimuth/elevation in radians * 8000 with
-32000 for missing returns, line [N] uint8. Line order is kept. Never
interpret an unobserved room surface as a permanent masked LiDAR sector.
"""
import argparse
from pathlib import Path
import numpy as np


def directions(raw):
    values = raw['angles'].astype(float) / 8000
    lines = raw['line']
    if not np.array_equal(lines, np.arange(len(values)) % 4):
        raise ValueError('expected interleaved channels 0..3')
    for line in range(4):
        p = values[line::4]
        valid = np.flatnonzero(p[:, 0] > -np.pi)
        if len(valid) < 2 or np.diff(valid).max() > 120:
            raise ValueError('angular gap too long to unwrap')
        # Up to 120 x 1.43 degrees of azimuth per gap, below half a turn.
        # Extrapolate the end points with the median angular rate.
        x = np.arange(len(p))
        a = np.unwrap(p[valid, 0])
        rate = np.median(np.diff(a)/np.diff(valid))
        p[:, 0] = np.interp(x, valid, a-rate*valid) + rate*x
        p[:, 1] = np.interp(x, valid, p[valid, 1])
    return values


def build(source, dest):
    with np.load(source, allow_pickle=False) as raw:
        values = directions(raw)
    # Delta-encode per channel at 0.0072 degree resolution.
    q = np.rint(values * 8000).astype(np.int32)
    delta = q[4:]-q[:-4]
    if np.abs(delta).max() > 32767:
        raise ValueError('unexpected angular discontinuity')
    np.savez_compressed(dest, first=q[:4], delta=delta.astype('<i2'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('dest', type=Path)
    args = parser.parse_args()
    build(args.source, args.dest)
