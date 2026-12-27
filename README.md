# BMW iDrive 7 (`HU_MGU`) CarPlay 高德导航 HUD 增强系统 (`bmw-amap-hud`)

零外部依赖、亚毫秒级（`P50 ≈ 0.43 ms`）的宝马 iDrive 7 (`HU_MGU`) 原厂前挡风玻璃抬头显示（HUD）增强套件。实时解析中控 `1920×720` CarPlay 高德地图画面，并与宝马原车 SOME/IP 底盘总线遥测数据融合，通过 `cluster-render`（槽位 `0x323`，`800×480` RGBA8，`yield=1` 自动避让原厂报警弹窗）投射至前挡风玻璃 HUD。

---

## 核心特性 (`v0.8.6` · 待实车测试)

1. **高德导航视觉增强（全屏 & CarPlay 分屏 · 全昼夜自适应）**
   - **全屏 / 分屏三阶段切块识别**：自动区分全屏高德与 CarPlay 分屏仪表盘（左图 + 右上转向卡 + 右下歌词区自动隔离），全昼夜提取转向引导卡、距离数字、多车道箭头栏（含夜间分屏浅灰底车道栏自适应对比度）、绿牌高速出口盾牌及 2D/3D 路口放大示意图。
   - **红绿灯倒计时与空间跟踪**：支持单/双相位红绿灯、箭头灯与圆饼灯、三位数长倒计时，自动过滤 `下轮 ↑153` 下一周期预告小字、高速绿底龙门架指路牌及侧路/远端路口干扰，并在 1Hz 跳秒间平滑跟踪。
   - **独立双轨测速与限速系统**：
     - **纵向连续区间测速胶囊**：独立识别车速球下方蓝底/红底 `区间车速 + 剩余里程` 胶囊，与单点电子眼并存显示，并在区间终点自动合并去重。
     - **单点测速 / 违章抓拍电子眼**：支持单圈限速、双圈复合胶囊（如 `(压线)(120)`、`(大灯)(100)`）及红底 `多人被拍` 警示；仅在超速且距离 **`< 400m`** 时触发顶部红光呼吸闪烁，远距离（`≥ 400m`）保持静态提示不打扰驾驶。
     - **高德车速球标红联动**：严格跟随高德车速球视觉变红状态，在车速上方渲染简洁红色警示横条。
   - **全车系多分辨率自适应**：中控抓帧自适应 `1920×720` / `1440×540` / `1280×480` / `2880×960` 及左/右舵 CarPlay Dock；HUD 画布自动解析 `cluster-render` 握手分辨率，兼容 `800×480`（G20/G22/G30/G05 标准 HUD）、`480×240`（F40/F44 小 HUD）与 `353×203`（ID8 HUD）。

2. **单引擎防黑屏 (`NO SIGNAL`) 架构与内置 Debug 异步截屏（日常切勿开启）**
   - **全局唯一抓帧源 + 倒车 360 影像零抢占**：彻底移除独立截屏第二插件，确保整车最多只有一个进程按需单帧调用 `winston-grabber`；每次抓帧结束后强制留足 Weston 合成器喘息间隔，挂入 `R` 挡 / 360 全景影像时立即停止抓帧让路。
   - **默认 100% 零磁盘 / 零 U 盘写入**：内置的「保存实车画面截图到 U 盘（1帧/秒）」与「诊断日志」开关**仅供问题排查（Debug）采集样本使用，默认关闭，日常行驶请勿开启**！日常保持关闭时，即使长插音乐 U 盘也是 100% 零写入，彻底杜绝 ExFAT 垃圾回收阻塞内核；仅在临时开启 Debug 截屏时复用内存帧并由后台线程无 `fsync` 异步落盘。

3. **原车 SOME/IP 动力遥测与车机原生控制面板**
   - 订阅宝马车机总线实时车速、档位（`D1..D8` / `S` / `M` / `P` / `R`）、发动机转速条、油门开合度与 AutoHold 指示、机油温度/水温及实时 G 值球。
   - 提供 iDrive 7 原生 RHMI 控制菜单（`xu_amap_hud`），支持在车机屏幕独立开关各 HUD 模块、调节 X/Y 偏移、超速氛围灯联动、**一键全链路自检复原与重启后台服务**（另附仅供排障使用的 Debug 异步截屏与日志开关，默认关闭）。
   - 支持在车机 `mgu-store`「设置 → 来源 → 添加来源」直接填入 `HXYerror/bmw-amap-hud` 在线安装与一键更新。

---

## 仓库目录结构

```text
.
├── amap-hud/
│   ├── Makefile                    # C++17 守护进程编译脚本
│   ├── src/                        # 核心视觉识别、时序跟踪、HUD 矢量合成与 IPC 源码
│   ├── bench/                      # 本地 800×480 HUD 浏览器实时回放与遥测模拟台
│   └── qa_blind/                   # 独立地面真值盲标与纯文本回归校验工具链
├── store-packages/
│   ├── build_store_repo.py         # 构建 mgu-store 安装包仓库 (dist/mgu-repo/xu-amap-tools)
│   ├── xu-amap-hud/                # 后台 systemd 视觉与 HUD 渲染守护进程包 (kind: tool)
│   └── xu_amap_hud/                # 车机原生 RHMI 控制面板与 SOME/IP 遥测桥接包 (kind: app)
├── tools/
│   └── capture/                    # ENET / 车载热点远程启停 1fps 内存安全截屏工具
├── docs/
│   ├── amap-hud-architecture.md    # 双包沙箱协同与 HUD 渲染架构说明
│   └── mgu-root-sop.md             # BMW iDrive 7 (HU_MGU) SSH 与编码备份恢复操作规程
└── copy_to_usb.sh                  # 一键同步 mgu-store 离线仓库至 U 盘脚本
```

---

## 构建与打包流程

### 1. 编译 C++17 守护进程 (`xu-amap-hud-daemon`)

针对宝马 `HU_MGU` Linux (`x86_64` GNU/Linux) 交叉编译或目标环境编译：

```bash
cd amap-hud
make CXX=x86_64-linux-gnu-g++ strip
```

### 2. 生成 `mgu-store` 安装仓库

```bash
python3 store-packages/build_store_repo.py
```

构建产物输出至 `store-packages/dist/mgu-repo/xu-amap-tools/`（包含 `catalog.json`、`xu-amap-hud@0.8.6.tgz`、`xu_amap_hud@0.8.6.tgz`、`xu_amap_hud.png`）。发布到 GitHub Release 后，车机 `mgu-store` 添加源 `HXYerror/bmw-amap-hud` 即可直接在线更新。

### 3. 同步至 U 盘与本地预览台

```bash
# 拷贝离线仓库到已挂载 U 盘
MGU_USB_MOUNT=/Volumes/<YOUR_USB> zsh ./copy_to_usb.sh

# 启动本地浏览器 HUD 交互预览台 (默认 http://127.0.0.1:8765)
python3 amap-hud/bench/serve_bench.py
```

---

## 隐私与安全说明

本仓库不包含任何实车车架号（VIN）、SSH 密钥、原车设码备份（`.ncd` / `FA.xml`）及实采行车轨迹截图。本地调试时请将车辆密钥存放于 `~/.ssh/mgu_id_rsa`（或通过环境变量 `MGU_SSH_KEY` 指定），相关敏感文件均已由 `.gitignore` 严格拦截。
