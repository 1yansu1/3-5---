# MaixCAM2 视觉代码（智能搬运）

本目录是 `E:\MAIXCAM2代码` 里视觉程序的备份，和 STM32F407 代码放在同一个 git 仓库里做版本管理。

## 文件

| 文件 | 说明 |
|---|---|
| `2-1 Color_YOLO通信.py` | MaixCAM2 主程序：YOLO 物料识别、串口协议、物料框跟踪、三圆稳定 |
| `app.yaml` | MaixCAM2 应用配置（id / name / 启动脚本） |
| `.gitignore` | 忽略 `__pycache__` 和 `.pyc` |

## 模型文件

脚本里用的是设备上的绝对路径：

```
/root/yolo11/color_shuzi_YOLO_2/model_10384.mud
```

模型目录（约 5.9 MB）**没有放进 git**，PC 上的备份在：

```
E:\MAIXCAM2代码\color_shuzi_YOLO_2\
```

里面有 `model_10384.mud`、`model_10384_npu.axmodel`、`model_10384_vnpu.axmodel`。
如果以后要连模型一起做版本管理，再单独加（或考虑 Git LFS）。

## 和工作目录的关系

MaixCAM2 IDE 实际打开 / 上传的是 `E:\MAIXCAM2代码\` 下的文件。
修改视觉代码后，把最新文件同步到本目录再提交：

```bat
copy "E:\MAIXCAM2代码\2-1 Color_YOLO通信.py" "E:\STM32F407VET6\程序\3-5 调试\VISION\"
copy "E:\MAIXCAM2代码\app.yaml" "E:\STM32F407VET6\程序\3-5 调试\VISION\"
```

也可以反过来：改本目录的副本，再拷回 MaixCAM2 工程。但同一时间只保留一个“正在改”的版本，避免两边不一致。

## 协议速查（STM32 USART3 ↔ MaixCAM2 UART4）

| 方向 | 内容 |
|---|---|
| 摄像头 → STM32 | `x,y` 目标中心；`0,0` 没目标；`T<数字>` 切换确认；`Cx1,y1,x2,y2,x3,y3` 三个圆；`V...` 保留不用 |
| STM32 → 摄像头 | `SETxxx` 本批顺序；`ALL` 对位模式；`GO` 恢复顺序；`001_OK` / `002_OK` 切换下一目标；`RING` / `RING_OFF` 找圆开关；`D...` 对位调试行 |

## 视觉稳定性参数

脚本顶部：

- `TRACK_GATE_PX` / `TRACK_CONFIRM_FRAMES` / `TRACK_LOST_FRAMES` / `TRACK_SMOOTH_ALPHA` / `TRACK_RESET_PX`：物料框跟踪
- `RING_SWITCH_FRAMES` / `RING_SMOOTH_ALPHA` / `RING_GATE_PX` / `RING_HOLD_FRAMES`：三圆稳定

详细说明和调参建议见本次对话日志（桌面 `对话\对话上下文_2026-11-10.md`）。
