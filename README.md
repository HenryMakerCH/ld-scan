# ld-scan — LD19 360° ToF 雷达半球点云扫描系统

基于 LD19 / LD 兼容 dToF 雷达（47 B 帧，230400 8N1）+ ESP32-C3 Wi-Fi 桥 + TMC2209 步进云台
（+ AS5600 磁编码器做 yaw 反馈）的 ±90° 半球点云采集、后处理与重建工具链。

研究记录、实测数据与全部结论见 [`docs/RESEARCH.md`](docs/RESEARCH.md)（约 20 节，含失败的尝试）。

![point cloud](docs/images/cloud_voxel.png)
![poisson mesh](docs/images/mesh_poisson.png)

| 校直后 | 天花板残差图（真实条纹） |
|---|---|
| ![](docs/images/leveled.png) | ![](docs/images/residual_map.png) |

## 安装

```bash
python -m venv .venv            # 或 uv venv .venv
.venv/Scripts/pip install -r requirements.txt    # Linux/macOS: .venv/bin/pip
```

Python ≥ 3.10，依赖 numpy / scipy / open3d / scikit-image / trimesh / matplotlib / pyserial / websockets。

## 流水线

```
ESP32-C3 桥 (TCP 8889)
   │  47 B 雷达帧 + #ENC 文本行（无分隔符混合流）
   ▼
scan_low.py ──► scans/run_xxx/{raw.npz, progress.json, viz_stream.bin}
   │            （采集：多趟往返、粗/精转速、实时快照、结束停雷达）
   ▼
post_scan.py ──► 覆盖率 / 两趟一致性 / 裁 ±90° / 8 mm 体素 + 画廊
   ▼
refine.py ──► 点云 PLY（binned / raw / voxel）
   ├─ level_cloud.py ──► 校直（天花板调平 + 主墙对齐 X 轴）
   ├─ analyze_cloud.py / analyze_noise.py ──► 平面度与残差结构自检
   ├─ mesh_from_cloud.py / mesh_o3d.py ──► 网格（marching cubes / Poisson）
   └─ merge_multi.py ──► 多片跨位置合并（FPFH + RANSAC + ICP）
```

### 快速开始

```bash
# 扫描（默认：±91° 外扩两趟，粗扫 40 步/s + 精扫 10 步/s，约 3–4 分钟，结束后自动后处理）
python scan_low.py --out scans/run_demo

# 出点云（8 mm 体素）+ 多角度预览图
python refine.py scans/run_demo --mode voxel --voxel 8 --gallery scans/run_demo/shots

# Poisson 网格
python mesh_o3d.py scans/run_demo --voxel 5 --depth 9 --out-dir scans/run_demo

# 校直
python level_cloud.py scans/run_demo
```

## 目录

| 路径 | 说明 |
|---|---|
| `scan_low.py` | 底层采集（推荐）：直连 ESP32-C3 的 TCP 8889，连续扫场、多趟往返、多转速、实时快照、`raw.npz` 落盘 |
| `post_scan.py` | 任意 run 的质量报告（覆盖率、端部柱间差、两趟差）+ 裁 ±90° + 体素化 + 画廊 |
| `refine.py` | `raw.npz` → 点云：`--mode binned/raw/voxel`，多批合并，`--gallery` 出图 |
| `level_cloud.py` | 校直：天花板调平 + 主墙对齐 X 轴，输出 leveled PLY + 变换矩阵 |
| `analyze_cloud.py` | RANSAC 主平面 → 平面度 / 法向 / 中心 |
| `analyze_noise.py` | 平面残差结构分析（仰角 / 方位角 / 距离、周期性） |
| `mesh_from_cloud.py` | 体素占据栅格 + 高斯平滑 + marching cubes → ply/obj/stl |
| `mesh_o3d.py` | open3d 法向估计 + Poisson 重建 → 网格（更细更连贯） |
| `merge_multi.py` | 多片跨位置合并：FPFH + RANSAC 多 seed → ICP，`--add dir[=T.json][@trimYaw]` |
| `live_view.py` | 扫描实时预览（独立进程，读 `viz_stream.bin`） |
| `set_zero.py` | 交互式定义绝对 yaw 零点（写入 `enc_zero.json`） |
| `enc_calib.json`, `enc_zero.json` | 编码器 5° 校准表 / 零点 |
| `flash_c3.sh` | arduino-cli 编译 + esptool USB 烧录封装（Windows/MSYS，COM 口可传参） |
| `tools/` | 硬件调试小工具：`probe.py` `board_status.py` `rate_test.py` `serial_read.py` `enc_calib.py` `stepper_test.py` `stepper_cycle.py` `step_en.py` `rot90.py` `move_to_zero.py` `ply_colorize.py` `ply_to_json.py` |
| `legacy/` | 旧版网页上位机：`bridge.py` + `web/index.html` + `start.bat`（HTTP 8777 / WS 8778，逐站停站扫描） |
| `firmware/` | ESP32-C3 固件 `esp32c3_wifi_bridge3`，接线 / 编译 / 烧录 / OTA / 协议说明见 [`firmware/README.md`](firmware/README.md) |
| `docs/` | `RESEARCH.md` 研究记录；`STATUS.md` 开发工作笔记；`images/` 结果图 |

> `docs/` 的研究日志里会提到 `tmp_*.py` 这类一次性诊断脚本，它们是一次性实验用的，
> 已从工作区移除（仍有 git 历史可查）。当前保留的工具都在 `tools/` 下。

## 硬件要点

- 雷达 UART：ESP32-C3 GPIO20=RX ← 雷达 TX，GPIO21=TX → 雷达 RX，230400 8N1。
- 雷达上电不自转：需发 `54 A0 04 00 00 00 00 5E` 启动；`54 A1 …` 停止；`54 A2 04 <dps LE16> 00 00 <crc>` 设转速。
- 步进 TMC2209：STEP=GPIO0 / DIR=GPIO1 / EN=GPIO3（低有效），1/16 细分 → 3200 步/圈。
- 编码器 AS5600：SDA=GPIO4 / SCL=GPIO5 / DIR=GND（I²C 0x36），固件每 5 ms 上报绝对角 `#ENC`。
- Wi-Fi：ESP 以 STA 连 2.4G 路由器，静态 IP（默认 `192.168.1.101`），TCP server 8889。
  **固件里 `WIFI_SSID` / `WIFI_PASS` 是占位符**，烧录前改成你自己的；`BSSID` 可选。
- 该 ESP32-C3 SuperMini 的 Wi-Fi 发射功率在**连接阶段必须 `WIFI_POWER_8_5dBm`**（19.5 dBm 连不上），
  连上后固件切到 19.5 dBm。
- **MCU 选型**：ESP32-C3 能用但单核不推荐（阻塞一下全局停摆），双核 ESP32 / ESP32-S3 更合适，见 `docs/RESEARCH.md` §17。

## 关键结论（详见 docs/RESEARCH.md）

- 雷达 4320 pts/s（时间驱动）→ 转速越低仰角越密（420 rpm 0.58°/点；120 rpm 0.17°/点）。
- 连续扫场时「每个 0.25° 方位角柱的时长 ≥ 雷达 1 圈」是关键：`ω ≤ 0.25 / (60/rpm) °/s`（420 rpm → ≤1.75°/s ≈ 15 步/s）。
- 10 步/s × 2 趟：≈ 1.38 M 样本 → 0.25° 柱仰角覆盖 99.3%；真实数据 97%+（`post_scan.py` 会打印覆盖率）。
- yaw 用编码器绝对角（去量化 + 5° 校准表，残差 RMS 0.06°），编码器 I²C 无应答时自动退回样本序号线性映射。
- 时间 → yaw 映射无偏；天花板 ±20 mm 的仰角波纹是真实条纹图案，不是角度误差；conf 随距离下降，不能全局阈值。

## 已知限制

- 不同 run 的零位可能不同，多片合并前先用 `post_scan.py` 检查质量与 20 mm 体素交集。
- 跨位置配准只有重叠足够（> 30%）时才可靠；重叠少时（RESEARCH §22）会给出错误解，必须人工看叠加图。
- 编码器 AS5600 的 3V3 无防反接，接反会烧模块。

## License

MIT，见 [`LICENSE`](LICENSE)。
