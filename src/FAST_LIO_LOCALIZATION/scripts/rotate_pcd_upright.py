#!/usr/bin/env python3
"""Rotate a binary PCD 180 degrees around X, preserving all point fields."""
import argparse
from pathlib import Path
import numpy as np


def rotate(source, destination):
    source, destination = Path(source), Path(destination)
    with source.open('rb') as stream:
        lines = []
        metadata = {}
        while True:
            raw = stream.readline()
            if not raw:
                raise ValueError('Missing DATA header')
            line = raw.decode('ascii').strip()
            lines.append(line)
            if line and not line.startswith('#'):
                key, *values = line.split()
                metadata[key] = values
                if key == 'DATA':
                    offset = stream.tell()
                    break
    if metadata['DATA'] != ['binary']:
        raise ValueError('Only uncompressed binary PCD supported; source is not changed')
    types = {'F': 'f', 'I': 'i', 'U': 'u'}
    fields = metadata['FIELDS']
    counts = metadata.get('COUNT', ['1'] * len(fields))
    desc = []
    for name, size, kind, count in zip(fields, metadata['SIZE'], metadata['TYPE'], counts):
        fmt = '<' + types[kind] + size
        desc.append((name, fmt) if int(count) == 1 else (name, fmt, (int(count),)))
    dtype = np.dtype(desc)
    n = int(metadata['POINTS'][0])
    if source.stat().st_size != offset + n * dtype.itemsize:
        raise ValueError('PCD payload size does not match header')
    for key in ('x', 'y', 'z'):
        if key not in fields or dtype[key].kind != 'f':
            raise ValueError('Expected floating point XYZ')
    for i, line in enumerate(lines):
        if line.startswith('VIEWPOINT '):
            tx, ty, tz, qw, qx, qy, qz = map(float, metadata['VIEWPOINT'])
            lines[i] = 'VIEWPOINT ' + ' '.join(map(str, [tx,-ty,-tz,-qx,qw,-qz,qy]))
    points = np.memmap(source, mode='r', offset=offset, dtype=dtype, shape=(n,))
    with destination.open('xb') as out:
        out.write(('\n'.join(lines)+'\n').encode('ascii'))
        for start in range(0, n, 500000):
            chunk = points[start:start+500000].copy()
            for key in ('y', 'z', 'normal_y', 'normal_z'):
                if key in fields:
                    chunk[key] *= -1
            out.write(chunk.tobytes())
    print(f'Rotated {n} points, all {len(fields)} fields preserved: {destination}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('destination')
    args = parser.parse_args()
    rotate(args.source, args.destination)
