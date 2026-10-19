#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$workspace/localization_env.sh"
pcd="$workspace/src/FAST_LIO/PCD/scans_static.pcd"
map="$workspace/maps/scans_static_terrain3d.yaml"
if [ ! -s "$pcd" ]; then
  echo '没有新静态地图：请先完成建图，按 Ctrl+C 等待保存。' >&2
  exit 1
fi
/usr/bin/python3 -m fast_lio_localization.map_height --pcd "$pcd" \
  --config "$workspace/src/FAST_LIO_LOCALIZATION/config/map_height.yaml"
if /usr/bin/python3 - "$pcd" "$map" <<'PY'
import sys,os,yaml,json,hashlib
pcd,mapfile=sys.argv[1:]
try:
    cfg=yaml.safe_load(open(mapfile))
    assert os.path.getmtime(mapfile)>=os.path.getmtime(pcd)
    assert os.path.realpath(cfg['meta']['source_pcd'])==os.path.realpath(pcd)
    assert cfg['meta']['local_ground'].get('algorithm_version',0)>=4
    assert cfg['meta'].get('leveling_method')=='preserve_world_up'
    height=json.load(open(pcd+'.height_filter.json'))
    assert cfg['meta']['ceiling_filter']=={k:v for k,v in height.items() if k!='ground_models'}
    assert height['pcd_sha256']==hashlib.sha256(open(pcd,'rb').read()).hexdigest()
    assert os.path.isfile(os.path.join(os.path.dirname(mapfile),cfg['grid_file']))
except (OSError,KeyError,AssertionError,TypeError):
    sys.exit(1)
PY
then
  exit 0
fi
echo '从新 PCD 生成导航栅格……'
/usr/bin/python3 "$workspace/src/g1_nav3d/tools/build_map.py" "$pcd" \
  --preserve-world-up --out "$workspace/maps/scans_static_terrain3d" \
  --res 0.1 \
  --local-ground --ground-cell 0.9 --ground-min-points 8 --ground-max-edge 0.35 \
  --auto-ground-range --ground-max-gap 0.15 --floor-thickness 0.2 \
  --terrain-2d "$workspace/maps/scans_static_terrain2d"
