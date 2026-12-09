# 在这台 Mac 上运行 MuJoCo

本项目已经在 `.venv` 中安装 MuJoCo 3.17.0。MuJoCo 是 physics simulation engine；我们通过 Python package 调用它计算无人机运动。MPC 是项目里的控制程序，viewer 是打开 3D 窗口的显示程序。它们可以一起使用，也可以先后台计算、再打开回放。

## 打开已有实验

在桌面的 Terminal 中执行：

```sh
cd /Users/yyc/Documents/Berkeley/Fall_2026/me_c231a/final_project
.venv/bin/mjpython scripts/view_tracking_run.py \
  results/framing-20261208/team_route/framing_region_area--mujoco_rigid_body--perfect_lookahead.npz \
  --camera follow --speed 0.25
```

这会打开原生 MuJoCo 3D 窗口，以四分之一速度播放保存的 trajectory。该例使用 oracle 预测，只适合演示已有轨迹；它不是真实可用的未来信息。改成 `--camera drone` 可以看无人机相机视角；`--camera overview` 看整体场景；`--speed 1` 按记录的 simulation time 播放。

viewer 读取 `.npz` 中保存的位置和姿态，不重新求解 MPC。因此回放速度与 MPC 的实际计算速度不同。关闭窗口结束回放。

## 重新计算一个实验

同一个 Terminal、同一个项目目录下：

```sh
.venv/bin/python scripts/run_tracking_experiment.py \
  --config configs/framing_soft_outer.json \
  --scenario team_route --controller framing_region_area --mode current_state_cv \
  --output outputs/manual-mujoco-01
```

该命令后台运行 MPC 和 MuJoCo，保存数组、指标和图，不弹出窗口。完成后回放：

```sh
.venv/bin/mjpython scripts/view_tracking_run.py \
  outputs/manual-mujoco-01/framing_region_area--mujoco_rigid_body--current_state_cv.npz \
  --camera follow --speed 0.25
```

每次新实验换一个 output 名称，避免覆盖证据。若 solver 失败，runner 会保留已执行部分并以 exit code 2 结束；查看 `summary.json` 的 `completed` 和 `executed_steps`，不能把能播放的文件自动视为成功运行。

macOS 上这个 passive viewer 需要用 `mjpython` 启动；计算实验用普通 `.venv/bin/python` 即可。[MuJoCo 官方 Python/viewer 文档](https://mujoco.readthedocs.io/en/stable/python.html#passive-viewer) 说明了这一区别。用户已确认桌面 Terminal 可打开原生窗口；agent 命令环境的 CoreGraphics 连接限制不代表桌面 Terminal 也不能启动。
