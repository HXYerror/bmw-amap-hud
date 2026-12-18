# 宝马 iDrive 7 (`HU_MGU`) 首次 Root SSH 与编码备份恢复规程

## 1. 适用范围与工具版本基线

- **目标主机**：BMW iDrive 7 (`HU_MGU`, Bootloader `BTLD_00003F36`, 软件基线 `030.xxx`)
- **设码与恢复工具**：`E-Sys 26.10.01 JDK17 x64` + `PSdZData Lite v4.63.11`（仅需 Lite，无需第三方付费 Launcher/BimmerUtility）
- **Root 解锁工具**：`cauliflowermossgrape/idrive7-8-ssh-root` **v1.4.0** (`MGU-SSH-windows.zip`)
- **连接介质**：OBD-II 转 RJ45 有线 **ENET 线**（禁止使用 Wi-Fi/蓝牙适配器刷写）

## 2. 核对后的关键防错点（上车必读）

1. **底盘 Target 代码必须按实车选，并非所有 ID7 都是 `S18A`**：
   - `S18A`：3系 (G20/G28)、4系 (G22/G26)、X5 (G05)、X6 (G06)、X7 (G07)、Z4 (G29)、8系 (G14/G15/G16)、M3/M4 (G80/G82)
   - `S15A`：5系 (G30/G38 LCI ID7)、6系 GT (G32 LCI)、7系 (G11/G12 LCI)、X3 (G01/G08 ID7)、X4 (G02)
   - `S15C`：iX3 (G08 BEV)
   - **判断金标准**：连上车打开 `E-Sys` 连接窗口后，看 `Target` 列表里哪个代号对应的本车模块正常，且**严禁选择末尾带 `_DIRECT` 的条目**。
2. **还原已备份 `.ncd` 的精确路径（避免与 `Code` 混淆）**：
   - `Code` 按钮 = 按原厂车架配置单（FA/VO）恢复出厂默认编码（100% 恢复原厂中文、音响、倒车影像，但会覆盖以前刷过的隐藏）。
   - `Code NCD`（旧版名 `Code FDL`）= 1:1 写回你在刷机前备份的 `.ncd` 文件（连以前刷过的隐藏一起原样恢复）。**注意**：直接右键 ECU 树上的 `CAFD` 选 `New -> FDL` 是置灰不可点的，正确步骤是先在 `Coding` 界面点 `Read Coding Data` 生成节点，展开文件夹右键选中子节点 `Edit NCD`（或在 `Editors & Viewers -> FDL-Editor` 打开备份的 `.ncd` 保存替换），再回到 `Coding` 选中该 FDL 子节点点 **`Code NCD`**。
3. **`MGU-SSH v1.4.0` 机型下拉框防呆核对**：
   - 即使右上角切换为 `简体中文`，中间橙色必选项 **`您的车型（刷写前必须选择）`** 下拉菜单里的英文原文固定为：
     **`ID7 — BDC2 / BDC3  (software 030.xxx)`**（选中后右侧指示灯由橙变绿）。
4. **罕见公钥拒绝兜底（`Fix refusing SSH key`）**：
   - 极少数 `030.016.002` 等固件在 `Flash + Enable` 后 22 端口开放但报 `Permission denied (publickey)`。此时才点中间黄色的 **`修复被拒绝的 SSH 密钥`（Fix refusing SSH key）**；只要日志已打印 `SSH OK as root: uid=0(root)`，切勿再点任何按钮。
5. **音响麦克风提示音/环绕声提醒**：
   - 配备哈曼卡顿/宝华韦健的车辆，恢复 `HU_MGU` 编码后绝大部分直接恢复正常；若诊断仍存留 `B7F500`（RAM 麦克风未校准），不影响开车和 SSH，后续可用 `mgu-store` 里的校准工具或 ISTA 消码。

## 3. 执行步骤清单与验收标准

| 阶段 | 核心动作 | 验收标准（Pass Gate） |
| :--- | :--- | :--- |
| **0. 桌面准备** | 装好 `E-Sys 26.10.01`，解压 `psdzdata` 至 `C:\Data\psdzdata`（确认含 `swe` 目录）；完整解压 `MGU-SSH`；检查 `ssh -V` | `C:\Data\psdzdata\mainseries` 存在，无双层嵌套 |
| **1. 车辆诊断电** | 关门、系主驾安全带、关空调大灯、断开手机 CarPlay；**不踩刹车连按 3 下启动键**；插 ENET 线等 40 秒 | 仪表提示“诊断模式已启用”；`ipconfig` 见 `169.254.x.x` |
| **2. E-Sys 备份** | 连不带 `_DIRECT` 的 `S18A`/`S15A` (`Connection via VIN`) → `Read (FA)` 存 `FA_backup.xml` → `Read (ECU)` → 展开 `HU_MGU [63]` 右键 `CAFD_00003E52...` 点 `Read Coding Data` → 备份 `C:\Data\CAF\*.ncd` → **断开并关闭 E-Sys** | 桌面同时保存有 `FA_backup.xml` 与非空的 `CAFD_00003E52_*.ncd` |
| **3. 刷入 SSH** | **管理员运行** `MGU-SSH.exe` → 切简体中文 → `读取 VIN` → 选 `ID7 — BDC2 / BDC3 (software 030.xxx)`（绿灯） → 勾选关闭调试模式、**不勾**独立密钥 → 点 **`刷写并启用`** | 日志出现 `SSH OK as root`、`DONE: SSH runs with debug mode OFF`、`[flash 已结束，退出码 0]`；拷走 `data\enrollments\<VIN>\` |
| **4. E-Sys 恢复** | 重开 E-Sys 连车 → `Load` 并右键 **`Activate FA`** `(active)` → `Read (ECU)` → 选中 **`HU_MGU [63]`** → 若为 `FFFFFFFF` 先点 **`Detect CAF for SWE`** 选最底部最新项点 OK → 仅选中 `HU_MGU [63]` 点 **`Code`**（或写回备份 `.ncd`） | `0 Errors`，车机重启后恢复简体中文、原厂菜单、倒车影像与音响 |
| **5. 交接回 Mac** | U 盘将 `<VIN>` 密钥目录与备份拷入 Mac `~/.ssh/bmw/`，`chmod 600 id_rsa` | Mac 插 ENET 或连车机热点可执行 `mgu-store` 安装 |
