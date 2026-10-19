#!/usr/bin/env bash
# 用 rosbag 回放验证 g1_nav3d(现在没有 bag 也能先把脚本备好, 拿到 bag 直接跑)。
#
#   tools/replay_bag.sh --bag ~/bags/run1 --map ~/maps/xxx.yaml [--rate 1.0] [--no-rviz]
#
# 会做三件事:
#   1) 检查 bag 里有没有本包需要的输入(点云 / 定位 / TF), 缺哪个直接告诉你;
#   2) 用 use_sim_time:=true 起规划+跟踪+原有速度链(RViz 可选);
#   3) 回放 bag, 结束后把规划日志里的路径统计打出来。
#
# 需要的输入(和上机时一致):
#   /cloud_registered   动态障碍(可选, 没有就用 -p dynamic_obstacles:=false)
#   TF map->nav_base    定位结果(FAST-LIO + 双重 ICP 会给), 或用 /Odometry 转
set -uo pipefail

BAG=""; MAP=""; RATE="1.0"; RVIZ="true"; EXTRA=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --bag) BAG="$2"; shift 2;;
    --map) MAP="$2"; shift 2;;
    --rate) RATE="$2"; shift 2;;
    --no-rviz) RVIZ="false"; shift;;
    --planner-arg) EXTRA="$EXTRA -p $2"; shift 2;;
    *) echo "未知参数 $1"; exit 1;;
  esac
done
[[ -n "$BAG" && -n "$MAP" ]] || { echo "用法: $0 --bag <bag目录> --map <体素图.yaml> [--rate 1.0] [--no-rviz]"; exit 1; }
[[ -f "$MAP" ]] || { echo "地图不存在: $MAP"; exit 1; }

source /opt/ros/humble/setup.bash
source "$HOME/g1_nav_ws/install/setup.bash"

echo "== bag 信息 =="
ros2 bag info "$BAG" | sed -n '1,40p'
TOPICS=$(ros2 bag info "$BAG" | awk '/Topic information/,$0' | grep -oE '/[A-Za-z0-9_/]+' | sort -u)
HAS_CLOUD=$(grep -c '^/cloud_registered$' <<< "$TOPICS" || true)
HAS_TF=$(grep -cE '^/(tf|tf_static|Odometry)$' <<< "$TOPICS" || true)
echo "== 依赖检查 =="
[[ "$HAS_TF" -gt 0 ]] && echo "  [ok] 定位/TF 话题" || echo "  [缺] bag 里没有 /tf、/tf_static 或 /Odometry —— 规划器拿不到机器人位姿"
if [[ "$HAS_CLOUD" -gt 0 ]]; then echo "  [ok] /cloud_registered(动态障碍)";
else echo "  [提示] 没有 /cloud_registered, 已自动关掉动态障碍层"; EXTRA="$EXTRA -p dynamic_obstacles:=false"; fi

LOG=$(mktemp -d)/replay.log
echo "== 起导航栈(sim time)=="
ros2 launch g1_nav3d nav3d.launch.py map:="$MAP" rviz:="$RVIZ" use_sim_time:=true \
    > "$LOG" 2>&1 &
LAUNCH=$!
sleep 6

echo "== 回放 bag (rate=$RATE) =="
ros2 bag play "$BAG" --clock --rate "$RATE"
sleep 2
kill -INT $LAUNCH 2>/dev/null; sleep 2; kill -9 $LAUNCH 2>/dev/null

echo "== 规划统计(从日志里挑) =="
grep -E '路径|规划失败|载入 3D 体素图|机器人模型' "$LOG" | tail -20
echo "(完整日志: $LOG)"
