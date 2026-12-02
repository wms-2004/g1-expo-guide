#!/usr/bin/env python3
"""Prepare the current Expo field route and a separate stationary voice fixture."""

import argparse
from pathlib import Path

import yaml


STATION_ORDER = ('S', 'A1', 'A2', 'B1', 'B2', 'C1', 'C2', 'D1', 'D2', 'E1', 'E2', 'F1', 'F2')


def read_field_mission(path):
    mission = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(mission, dict) or mission.get('frame_id') != 'map':
        raise ValueError('现场任务必须使用 map 坐标系。')
    waypoints = mission.get('waypoints')
    if not isinstance(waypoints, list) or not all(isinstance(row, dict) for row in waypoints):
        raise ValueError('现场任务缺少有效的 waypoints 列表。')
    names = [row.get('name') for row in waypoints]
    if any(not isinstance(name, str) or not name.strip() for name in names):
        raise ValueError('每个航点都需要站名。')
    if tuple(name.split()[0] for name in names) != STATION_ORDER:
        raise ValueError('现场站序应为 S、A1、A2 至 F1、F2。')
    for name, row in zip(names, waypoints):
        text = row.get('narration')
        if not isinstance(text, str) or not text.strip():
            raise ValueError(f'{name} 缺少文字讲稿。')
    waypoints[0]['narration'] = waypoints[0]['narration'].replace('大家好，我是 Eric。', '大家好，我是小天。', 1)
    return mission


def virtual_mission(field):
    return {'frame_id': 'map', 'waypoints': [
        dict(name=row['name'], narration=row['narration'],
             position=[round(2.05 + .65 * index, 2), 3.05, 0.0], orientation=None)
        for index, row in enumerate(field['waypoints'])
    ]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='main 的 waypoints-preview.yaml')
    parser.add_argument('field_output', type=Path, help='保留实测坐标的 Duplex 任务')
    parser.add_argument('virtual_output', type=Path, nargs='?', help='使用台架坐标的静止联调任务')
    args = parser.parse_args()
    paths = [path.resolve() for path in (args.source, args.field_output, args.virtual_output) if path is not None]
    if len(set(paths)) != len(paths):
        parser.error('源文件和两份输出必须使用不同路径。')
    try:
        field = read_field_mission(args.source)
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.error(str(error))
    args.field_output.write_text(yaml.safe_dump(field, allow_unicode=True, sort_keys=False), encoding='utf-8')
    if args.virtual_output is not None:
        args.virtual_output.write_text(yaml.safe_dump(virtual_mission(field), allow_unicode=True, sort_keys=False),
                                       encoding='utf-8')
    print(f'{len(STATION_ORDER)} 站，' + ' → '.join(STATION_ORDER))


if __name__ == '__main__':
    main()
