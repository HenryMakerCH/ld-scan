# STATUS — 开发工作笔记（2026-12-23，历史记录）

> 这是开发过程中的工作笔记，保留原貌；文中提到的 `tmp_*.py` 一次性诊断脚本已从工作区移除，
> 当前可用工具见 `tools/` 与根目录 README。下文链接与路径有些是作者本机路径。

## 硬件 / 固件
- 雷达 LD19 兼容 47B 帧 (230400 8N1) + ESP32-C3 SuperMini Wi-Fi 桥 (静态 IP 192.168.1.101:8889, TX 功率锁 8.5 dBm) + TMC2209 步进云台 (1/16 细分 3200 步/圈, ST_ACC 1500)。
- 固件：`firmware/esp32c3_wifi_bridge3`（非阻塞 stepperTick；步进 speed 字节 = 步/s ÷ 5；**autoStart 默认 false**——上电不自动转雷达，收到 `54 A0` 才转）。烧录用含真实凭据的 scratch 临时副本（不入库，仓库内是占位符），`flash_c3.sh`。
- 雷达老毛病：发过 `54 A1`/多次复位后会卡在停止态，`54 A0` 唤不醒 → 拔 5V 两秒重上电。
- 步进 1600 步/s 来回不丢步（用户实测）→ 排除丢步/力矩问题。

## 主要工具（仓库 https://github.com/HenryMakerCH/ld-scan ，已脱敏）
`scan_low.py`（底层连续扫场，**新默认 = 外扩 ±91 + 2 趟 speed-list 10,20 ≈ 245 s**，扫完自动 postprocess；结束发 STOP 停雷达）
`post_scan.py`（任意 run：覆盖率/端部柱间差/两趟差 + 裁 ±90 + 8 mm 体素 + 画廊）
`tmp_reg_room.py`（天花板掀平+墙方位+k×90°+平移网格+ICP：FPFH 失败时的跨位置配准）
`merge_multi.py` 校验用 `tmp_merge_check.py`（各片天花板/主墙平面一致性 + 两两 NN）
`refine.py` `analyze_cloud.py` `analyze_noise.py` `level_cloud.py` `mesh_from_cloud.py` `mesh_o3d.py`
`merge_test.py` `merge_reg.py` `merge_multi.py`（多片合并：FPFH+RANSAC 多 seed→ICP，支持 `--add dir[=T.json][@trimYaw]`）`merge3.py` `rot90.py` `bridge.py`+`web/`（旧网页）、`firmware/`、`docs/RESEARCH.md`（§1–19）
`.venv` 由 junction 指向 `D:\hermes\ld-lidar\.venv`。诊断用 `tmp_*.py` 已提交。

## 数据
- `D:\hermes\ld-lidar\scans\run_slow10_2p`（老位置旗舰，1.38M 样本）
- `D:\hermes\ld-scan\scans\room_center`（位置A 中央，99.5% 覆盖，voxel 452,995）
- `room_center_2`（同位置B 重影废数据：pass2 178s，yaw 映射错）、`room_center_4`（位置B 好数据，voxel 418,441）
- `room_center_5`（更近位置，外扩 −100..+100 两趟，裁 ±90：覆盖 97.5%，两趟差中位 0.0 mm，voxel 348,764；端部 ±90 柱间差 1.0 mm 与内部一致）
- `scans\run_20261223_221018`（新策略首扫：±91 外扩、粗 40 + 精 10 步/s、208 s；覆盖 93.4%，voxel 375,683；有丢点弱列——见 RESEARCH §20.1）
- `scans\merge4_rs_rc1_rc5_20261223_221018`（四片合并 merged.ply 1,232,755 点；新片 FPFH 失败→用房间坐标系配准 `tmp_reg_room.py`，§21）
- `scans\run_20261224_121041`、`scans\run_20261224_121959`（复测两次；弱列原因已查清=TCP 卡顿把到达时间戳压扁，改序号→yaw 后全部消失，§20.2；8 mm 体素 341,010 / 326,228）
- `scans\merge_rs_rc_rc5`（三片合并：rs+rc1+rc5 → merged.ply 914,450 点；rc5→rs T 在 rc5_to_rs.json）

## 结论（详见 docs/RESEARCH.md）
- 慢扫 10 步/s×2 → 0.25°柱仰角覆盖 99.5%，两趟差 1 mm；天花板“波浪”=仰角采样环+两趟交织的摩尔纹（天花板平面残差 std 4.1 mm）。
- 跨位置配准：FPFH+RANSAC+ICP；`rc↔rs` 可行 (p50 12.9 mm, 68.7%<20mm)；`rc2↔rc4` 同位置 86%/10.3mm；位置B 与 位置A 重叠太少 (10–27%) 配不可靠。
- `rc4` 地面在 **x=0 有 ~9 mm 台阶**（x<0 残差 +2.24、x>0 −6.88；两趟一致），x=0 恰是 yaw=±90 接缝 + 仰角分支分界（地面点 x<0 全来自 elev<90，x>0 全来自 elev>90）→ 疑仰角映射两支不对称，**未解决，等磁编码器**（§18）。
  - `run_20261224_123014` 复核（§20.3）：地面台阶只剩 ~1.6 mm，但 ±90 接缝配对 |Δ|<20 mm 只 59%（同端相邻列 72%、rc5 77%）→ 接缝两侧确有重复面；磁编码器今天到货，到后先标定仰角两支再定案。
- conf(intensity) 随距离下降，不能全局阈值；低 conf 更散。
- rc2 重影原因：pass2 慢了 11%（178 s vs 160 s）+ 到达时间抖动 → yaw 线性映射失真。
- 三片跨位置合并（§19）：rc5→rs FPFH 三 seed 同解（yaw 81.6°、pitch −2.1°、roll −0.4°，平移 (−570,−1285,−48)）；以 rs∪rc1 为目标再 ICP 精修后天花板偏距差 41.5→17.9 mm、法向 1.01→0.82°，主墙偏距差 12→27 mm（两面不能同时对上）→ 残差 ~20 mm ≈ 天花板波纹量级，已达跨位置配准极限。

## 扫描策略（§20）
- 时间瓶颈 = LD19 点率 4.2k pts/s × 每列停留；步进/桥都不是瓶颈。
- 新默认：`python scan_low.py`（±91 → 裁 ±90；**现在是粗扫 40 步/s 41 s + 精扫 10 步/s 162 s ≈ 208 s**）。固件速度只能 5 步/s 整数倍。
- 实时预览已去掉，改为进度回传：stdout 每 1 s 一行 + `run/progress.json`（pass/role/yaw/pct/samples/eta/finished）。
- 首扫后看 `post_scan` 打印的覆盖率：应 ~97%；掉太多把 `--speed-list` 改成 `10,15`。

## 待办
1. ~~磁编码器到货后装绝对角闭环~~ 已装并上线（§20.4）：SDA=GPIO4/SCL=GPIO5/DIR=GND，固件每 5 ms 发 `#ENC`，`scan_low` yaw 改读绝对角 + 去量化；覆盖 94.1%（去量化 94.5%）。剩余：磁铁 ML=1（偏弱）、±0.76° S 形线性度要不要做 5° 校准表。
2. ~~`room_center_5` 的 ±90 端质量~~ 已查（无端部劣化）；~~三片合并~~ 已完成（§19）。剩余：rc5 是否有 rc4 那个 x=0 地面台阶未查。
3. autoStart=false 固件已烧：上电不转已验证；雷达卡停态需用户断电重启后再验 `54 A0` 启动。
4. VREF 无万用表未测（1600 步/s 不丢说明够用）。
5. 仓库里 tmp_*.py 诊断脚本较多，可择机清理。
6. 下次扫描按新默认（±91 + 10/20 步/s）跑，用 post_scan 的覆盖率核对 ~97% 预期。
