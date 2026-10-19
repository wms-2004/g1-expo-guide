# 上机前检查清单(一页纸)

> 适用: 宇树 G1 + 现有定位(FAST-LIO + 双重 ICP) + 本包 `g1_nav3d` 三维导航。
> 原则: **每一步都要看得见结果再进下一步**, 任何一步不对就停, 别硬上。

## 0. 出门前(实验室里)

- [ ] `cd ~/g1_nav_ws && colcon build --packages-select g1_nav3d` 通过
- [ ] 离线四连: `test_planner3d.py` / `test_scenes3d.py` / `test_layers3d.py` / `test_io3d.py` 全绿
- [ ] `pytest test/test_ros_pipeline.py` 2 passed(自己造假机器人跑通规划+任务链+禁行区)
- [ ] 地图已定版: `~/maps/map1_nav_obs3.yaml`(或你确认过的那份), 并记下它的
      `--floor-z`/`--flip-z`/`--floor-only-observed` 参数
- [ ] `tools/calibrate.py --verify` 通过(配置与判据自洽); 实机尺寸已按 `--show` 里的方法量过
- [ ] 电池 / 急停 / 遥控器 在身上, 场地清空, 至少一个人盯着急停

## 1. 定位先起来(本包不碰定位)

```bash
# 你原来的定位启动方式(FAST-LIO + 双重 ICP)
ros2 topic echo /Odometry --once          # 有位姿
ros2 topic echo /cloud_registered --once  # 有点云
ros2 run tf2_ros tf2_echo map nav_base    # TF 在
```

- [ ] `/Odometry`、`/cloud_registered` 都有数据, 频率正常
- [ ] **`map → nav_base` 的 z 与建图时的地面关系一致**: 人站原地, `tf2_echo` 看 z;
      这份图的地面在 z=0(找平后), 位姿 z 应该是"地面到基座"那一小段
      ⚠️ 如果 z 差了好几米, 先别继续 —— 地图和定位的 z 方向/地面定义不一致
- [ ] 推着机器人走两米, RViz 里的位姿跟着动、不跳

## 2. 速度链空跑(不出速度给电机)

```bash
ros2 launch g1_nav3d nav3d.launch.py map:=$HOME/maps/map1_nav_obs3.yaml \
    rviz:=true cmd_vel_topic:=/nav/cmd_vel_preview dynamic_obstacles:=true
```

- [ ] `ros2 lifecycle get /velocity_smoother` = **active**(不是 unconfigured)
- [ ] RViz 里能看到地图 + 机器人 + 目标点; `ros2 topic echo /nav3d/plan --once` 有路径
- [ ] `ros2 topic hz /nav/cmd_vel_raw` 约 20 Hz; `ros2 topic echo /nav/cmd_vel_smoothed`
      能看到平滑后的速度
- [ ] `velocity_gate` 没有报失效(它一失效就停车)
- [ ] 用 RViz 的 **2D Goal Pose** 在空地/走廊上点几下, 路径合理(不穿墙、不贴边)

## 3. 第一次给真速度(机器人吊起来或人扶着)

- [ ] 把 `cmd_vel_topic` 换回 `/cmd_vel`(真出口), **先只发一个 1~2 m 的短目标**
- [ ] 观察: 起步平缓、跟路径、不抖; 不对立刻急停
- [ ] 检查 `/nav/cmd_vel_raw` 与 `/cmd_vel` 的量级(本包上限 0.3 m/s / 0.6 rad/s)
- [ ] 台阶/坡道/门口: **先看路径**再从侧面跟着走, 确认它走的是中间不是边沿

## 4. 地图相关(每次换图都要做)

- [ ] 换图后第一件事: `tools/audit_clearance.py --map 新图 --start … --goal …`
      看"最小余量"是不是 > 0.15 m, 有没有窄点
- [ ] 2D 图 y 方向: 建图日志里应该有 `2D 图 y 方向自动判定: flip_y=…`
      (自己写的 pcd→pgm 脚本经常是"行 0 = 最小 y")
- [ ] 可走范围和实际扫过范围对不对得上(加了 `--floor-only-observed R` 的话看那张对比图)

## 5. 出问题先看这几条

| 现象 | 先查 |
|---|---|
| 不动 | `lifecycle get /velocity_smoother`、`/nav/cmd_vel_raw` 有没有、`velocity_gate` 有没有失效 |
| 规划失败 | RViz 里起终点是不是落在未知/障碍里; `ros2 topic echo /nav3d/plan` |
| 路径穿墙/贴边 | 地图建错了(方向/地面高度/2D 图 y 向); 重跑 `audit_clearance.py` |
| 走走停停 | `controller.stale_plan_timeout` 是不是 ≥ 2×`planner.replan_period` |
| RViz 一片空白 | 地图 marker 每 10 s 会重发一次, 等 10 s; 或看 Fixed Frame 是不是 `map` |

## 6. 记录(每次上机都留)

- [ ] 地图文件名 + 建图参数
- [ ] 起点/终点、路径长度、`/nav3d/plan` 的样子(RViz 截图)
- [ ] 实际轨迹(rviz 里 Plot 或录 bag)、异常时刻的时间戳
- [ ] 有 bag 就录下来: `ros2 bag record /cloud_registered /Odometry /tf /tf_static /nav3d/plan /nav/cmd_vel_raw`
