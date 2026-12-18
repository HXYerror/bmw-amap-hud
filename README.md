# BMW iDrive 7 (`HU_MGU`) CarPlay 高德导航 HUD 增强系统 (`bmw-amap-hud`)

零外部依赖、亚毫秒级（`P50 ≈ 0.43 ms`）的宝马 iDrive 7 (`HU_MGU`) 原厂前挡风玻璃抬头显示（HUD）增强套件。实时解析中控 `1920×720` CarPlay 高德地图画面，并与宝马原车 SOME/IP 底盘总线遥测数据融合，通过 `cluster-render`（槽位 `0x323`，`800×480` RGBA8，`yield=1` 自动避让原厂报警弹窗）投射至前挡风玻璃 HUD。

---

## 核心特性 (`v0.6.8`)

1. **高德导航视觉增强（日间 / 夜间自适应）**
   - **转向引导与多车道分片提取**：精准分离左上角转向引导卡、绿牌高速出口盾牌（如 `[出口 40B]`）、分叉灰辅路箭头、底部多车道箭头栏（自动剔除 `未划线` 虚线应急带干扰）以及 2D/3D 路口放大示意图。
   - **红绿灯倒计时与空间跟踪**：支持单/双相位红绿灯、箭头灯与圆饼灯、三位数长倒计时，自动过滤 `下轮 ↑153` 下一周期预告小字、高速绿底龙门架指路牌及侧路/远端路口干扰，并在 1Hz 跳秒间平滑跟踪。
   - **独立双轨测速与限速系统**：
     - **纵向连续区间测速胶囊**：独立识别车速球下方蓝底/红底 `区间车速 + 剩余里程` 胶囊，与单点电子眼并存显示，并在区间终点自动合并去重。
     - **单点测速 / 违章抓拍电子眼**：支持单圈限速、双圈复合胶囊（如 `(压线)(120)`、`(大灯)(100)`）及红底 `多人被拍` 警示；仅在超速且距离 **`< 400m`** 时触发顶部红光呼吸闪烁，远距离（`≥ 400m`）保持静态提示不打扰驾驶。
     - **高德车速球标红联动**：严格跟随高德固定车速球 `(904, 96)` 视觉变红状态，在车速上方渲染简洁红色警示横条。
   - **固定 UI 几何掩码防误报**：对 CarPlay 左侧系统栏、转向卡、左下角服务区/ETA 卡片、车速球、底部路名条及右侧光柱控制栏建立确定性几何屏蔽区，杜绝固定 UI 元素误检。

2. **原车 SOME/IP 动力遥测常驻融合**
   - 订阅宝马车机总线实时车速、档位（`D1..D8` / `S` / `M` / `P` / `R`）、发动机转速条、油门与刹车踏板开度柱状图、机油温度与冷却液水温。
   - 非高德界面或高德待机界面自动隐藏导航元素，仅保留清爽的原车动力遥测条；遇到原厂碰撞预警或系统弹窗时通过 `yield=1` 零延迟避让。

3. **车机原生「应用 (Apps)」控制面板与氛围灯联动**
   - 提供 iDrive 7 原生 RHMI 控制菜单（`xu_amap_hud`），支持在车机屏幕独立开关各 HUD 模块、调节 X/Y 偏移、开关超速车内氛围灯联动（断电自动恢复原车默认氛围色）。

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
│   ├── build_store_repo.py         # 构建 mgu-store 离线安装包仓库 (dist/mgu-repo/xu-amap-tools)
│   ├── test_store_capture.py       # 打包完整性与采集脚本自动化单元测试
│   ├── xu-amap-hud/                # 后台 systemd 视觉与 HUD 渲染守护进程包 (kind: tool)
│   ├── xu_amap_hud/                # 车机原生 RHMI 控制面板与 SOME/IP 遥测桥接包 (kind: app)
│   ├── xu-screen-capture/          # 可选 1fps U 盘实车截屏采集后台包 (kind: tool)
│   └── xu_screen_capture/          # 可选实车截屏车机开关面板包 (kind: app)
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

### 2. 生成 `mgu-store` 离线安装仓库并运行自检

```bash
python3 store-packages/build_store_repo.py
python3 store-packages/test_store_capture.py
```

构建产物输出至 `store-packages/dist/mgu-repo/xu-amap-tools/`（包含 `catalog.json`、`xu-amap-hud`、`xu_amap_hud`、`xu-screen-capture`、`xu_screen_capture`）。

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
