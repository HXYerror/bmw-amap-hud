# BMW iDrive 7 (`HU_MGU`) 高德 CarPlay 抬头显示增强 (`xu-amap-hud` v0.3.0) 技术说明

## 1. 架构概览与双包协同机制

宝马 iDrive 7 (`HU_MGU` Linux) 应用生态中，**后台特权服务**与**车机「应用 (Apps)」菜单应用**运行在隔离沙箱中，通过 `/dev/shm/xu-amap-hud/ctl.sock` 实时协同：

| 包名 | `mgu-store` 类型 | 运行身份与沙箱 | 职责 |
|---|---|---|---|
| `xu-amap-hud@0.3.0.tgz` | `kind: "tool"` (后台系统服务) | `systemd` `multi-user.target` 常驻守护进程 (`root` + `render` 组，`MemoryLimit=256M`) | 驻留内存，4fps 管道流抓取中控帧 (`<5ms`)、C++17 视觉识别 (`P50 = 0.41ms`)、融合车速判定 **测速摄像头 +5% 超速红光呼吸脉冲**、通过 `/dev/shm/cluster-render/render.sock` 投射 `800×480` HUD 画面（槽位 `0x323`），并执行 CPU/内存自动保护退出。 |
| `xu_amap_hud@0.3.0.tgz` | `kind: "app"` (iDrive 7 原生 RHMI 应用，`autostart`) | `oap` 沙箱用户 + SOME/IP 车速订阅 + RHMI 菜单 | 1) **后台随车自启**：订阅宝马原生总线 `de.bmw.infotainment.vehicle.Vehicle2.statusCarSpeed2` (`raw × 0.015625` km/h)，实时推送真实车速给 C++ 守护进程（巡航/导航全场景可用）；<br>2) **车机控制面板**：支持开关总功能、转向车道卡、红绿灯、限速提示、**摄像头超速红光闪烁**，并实时查看车速、识别状态与性能指标。 |

## 2. 测速摄像头超速红光闪烁策略 (`v0.3.0`)

- **触发范围**：**仅当前方激活测速/区间测速摄像头提示时**触发（普通静态道路限速牌不闪烁，零视觉打扰）。
- **双通道车速融合**：优先采用宝马原车 SOME/IP 实时车速 `statusCarSpeed2`；若 SOME/IP 尚未就绪，导航模式下自动无缝回退读取高德左上车速球（兼容白底蓝字、蓝底白字、红底白字三种球体样式）。
- **+5% 免罚缓冲与防抖回差**：触发阈值为 `车速 > floor(限速 × 1.05)`（例如限速 `50` 在 `≥53 km/h` 触发，限速 `80` 在 `≥85 km/h` 触发，限速 `100` 在 `≥106 km/h` 触发），回落 `1 km/h` 平滑解除，避免临界车速反复跳变。
- **HUD 双重同步红光样式**：在 `12.5 Hz` 平滑正弦呼吸波形驱动下，**HUD 可视窗顶沿醒目红光警示条 (`x:132..596, y:101`)** 与 **限速圆牌红色外发光脉冲/红底反白** 同步闪烁，绝不侵入底部原厂车速保留区 (`y >= 285`)。

## 3. 核心模块与文件职责

- `amap-hud/src/amap_vision.h` / `amap_vision.cpp`：零外部依赖 C++17 视觉检测器（场景门控、红绿灯、限速/区间测速相机、高德车速球兜底读取、多车道提取）。
- `amap-hud/src/hud_tracker.h` / `hud_tracker.cpp`：时序跟踪器（1Hz 倒计时插值、SOME/IP 与视觉车速融合、+5% 超速锁存与呼吸相位生成）。
- `amap-hud/src/hud_renderer.h` / `hud_renderer.cpp`：`800×480` RGBA8 矢量与 Alpha 合成器（含顶部红光警示条与限速圆牌脉冲光晕）。
- `amap-hud/src/cluster_render_ipc.h` / `cluster_render_ipc.cpp`：`cluster-render` 脏矩形增量传输客户端（`yield=1` 自动避让原厂弹窗）。
- `amap-hud/src/amap_hud_daemon.cpp`：Linux 守护进程主循环（超速期间自动升频 `12.5Hz` 渲染呼吸脉冲，非超速维持低频静默）。
- `store-packages/build_store_repo.py`：生成 `mgu-store` 离线仓库（`dist/mgu-repo/xu-amap-tools/`）。
