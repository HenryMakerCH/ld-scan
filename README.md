# ld-scan — LD19 360° ToF 雷达球面点云扫描系统

基于 LD/STL 兼容 dToF 雷达（LD19 协议，230400 8N1，47 B 帧）+ ESP32-C3 SuperMini Wi-Fi 桥
+ TMC2209 步进云台（第二轴）的 ±90° 半球点云采集、后处理与重建工具链。

> 研究记录、实测数据与全部结论见 [`docs/RESEARCH.md`](docs/RESEARCH.md)。

![point cloud](docs/images/cloud_voxel.png)
![poisson mesh](docs/images/mesh_poisson.png)

| 校直后 | 天花板残差图（真实条纹） |
|---|---|
| ![](docs/images/leveled.png) | ![](docs/images/residual_map.png) |


## 目录

| 文件 | 作用 |
|---|---|
| `scan_low.py` | 底层采集（推荐）：直连 ESP Wi-Fi TCP 8889，连续扫场、多趟往返、多 rpm/速度轮换、实时快照、raw.npz 落盘、结束停雷达 |
| `refine.py` | raw.npz → 点云：`--mode binned / raw / voxel`，多批合并，`--gallery` 出图 |
| `analyze_cloud.py` | RANSAC 主平面 → 平面度 / 法向 / 中心，几何自检 |
| `analyze_noise.py` | 平面残差结构分析（仰角/方位角/距离、周期） |
| `level_cloud.py` | 校直：天花板调平 + 主墙对齐 X 轴，输出 leveled PLY + 变换矩阵 |
| `mesh_from_cloud.py` | 体素占据栅格 + 高斯平滑 + marching cubes → 网格（ply/obj/stl）+ 预览 |
| `mesh_o3d.py` | open3d 法向估计 + Poisson 曲面重建 → 网格（更细更连贯） |
| `merge_test.py` | 两个 run 合并可行性：20 mm 体素交集 + yaw 角度搜索 |
| `merge_reg.py` | 跨位置配准：FPFH + RANSAC + ICP → 合并点云 |
| `bridge.py` + `web/index.html` + `start.bat` | 旧版网页上位机（WS 8778 + HTTP 8777；逐站停站自动扫描） |
| `stepper_*.py`, `step_en.py`, `move_to_zero.py` | 步进调试小工具 |
| `ply_colorize.py`, `ply_to_json.py` | PLY 上色 / 转网页回放 JSON |
| `flash_c3.sh` | arduino-cli 编译 + esptool 烧录（ESP32-C3，COM8） |
| `firmware/` | ESP32-C3 固件（**当前使用 `esp32c3_wifi_bridge3`**：Wi-Fi 桥 + 非阻塞步进 + 速度字节 ×5 步/s） |
| `docs/` | `RESEARCH.md` 研究记录，及使用手册 / 故障排查 / 接入机器人 等笔记 |

## 快速开始

```bash
# 环境
uv venv .venv && uv pip install --python .venv/Scripts/python.exe -r requirements.txt

# 扫描（旗舰参数：10 步/s × 2 趟 ≈ 326 s，1.38M 样本，0.25°柱仰角覆盖 99.3%）
.venv/Scripts/python.exe scan_low.py --passes 2 --speed 10 --out scans/run_slow10_2p

# 出点云（体素 8 mm）+ 多角度图
.venv/Scripts/python.exe refine.py scans/run_slow10_2p --mode voxel --voxel 8 --gallery scans/run_slow10_2p/shots

# Poisson 网格
.venv/Scripts/python.exe mesh_o3d.py scans/run_slow10_2p --voxel 5 --depth 9 --out-dir scans/run_slow10_2p

# 校直
.venv/Scripts/python.exe level_cloud.py scans/run_slow10_2p
```

## 硬件要点

- 雷达 UART：ESP32-C3 GPIO20=RX ← 雷达 TX，GPIO21=TX → 雷达 RX，230400 8N1。
- 雷达上电不自转：需发 `54 A0 04 00 00 00 00 5E` 启动；`54 A1 …4A` 停止；`54 A2 04 <dps LE16> 00 00 <crc>` 设转速（度/秒）。
- 步进：STEP=GPIO0 / DIR=GPIO1 / EN=GPIO3（低有效），1/16 细分（MS1/MS2 接 3V3）→ 3200 步/圈。
- Wi-Fi：ESP 做 STA 连你的 2.4G 路由器，静态 IP（默认 `192.168.1.101`），TCP server 8889。
  **固件里 `WIFI_SSID` / `WIFI_PASS` 是占位符**，烧录前先改成你自己的 SSID / 密码；`BSSID` 可选（填路由器 2.4G 的 MAC 可加速连接）。
  **该 SuperMini 必须 `WiFi.setTxPower(WIFI_POWER_8_5dBm)`**（19.5 dBm 下发不出去）。
  ⚠ 协议是 LD19 兼容：`54 A0` 启动、`54 A1` 停止、`54 A2` 设转速（度/秒，LE16）。
- 步进控制帧 8 字节：`0xF0 <op> <int32 LE value> <speed字节> <crc8>`；
  op 0x10 相对 / 0x11 绝对 / 0x12 使能 / 0x13 设零 / 0x14 查询。
  固件 3 起 speed 字节 = 步/s ÷ 5（原 ÷25，最低 4 步/s）。
- **MCU 选型**：ESP32-C3 **能用但单核不推荐**——单核被阻塞一下（如阻塞式步进）就全局停摆、不转发雷达数据；余量也紧。双核 ESP32 / ESP32-S3 更合适（一核 UART 采集，一核 Wi-Fi/协议），详见 `docs/RESEARCH.md` §17。

## 关键结论（详见 docs/RESEARCH.md）

- 采样 4320 pts/s（时间驱动）→ 转速越低仰角越密（420 rpm 0.58°/点；120 rpm 0.17°/点）。
- 连续扫场时「每个 0.25° 方位角柱的时长 ≥ 雷达 1 圈」是关键：`ω ≤ 0.25 / (60/rpm) °/s`（420 rpm → ≤1.75°/s ≈ 15 步/s）。
  10 步/s ×2 趟：1.383M 样本 → 0.25°柱仰角覆盖 99.3%（中位 717/720）。
- 时间→yaw 映射无偏（正反趟同格中位差 1 mm；yaw 缩放最优 k=1.000）；roll 最优 180.0°。
- 残差 ±20 mm 的「仰角波纹」= 天花板真实条纹图案，不是角度误差。
- conf（intensity）随距离下降，不能全局阈值过滤；低 conf 更散（15.4 vs 9.7 mm）。
- 不同 run 的零位可能不同：合并前先做 20 mm 体素交集检查；`OP_ZERO` 前必须确认平台静止。
