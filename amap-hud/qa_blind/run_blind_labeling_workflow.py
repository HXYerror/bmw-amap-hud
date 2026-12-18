import json
import os
from pathlib import Path

QA_DIR = Path(__file__).resolve().parent
MANIFEST_PATH = os.environ.get("AMAP_MANIFEST_PATH", str(QA_DIR / "manifest.json"))
OUT_GT_PATH = os.environ.get("AMAP_GT_PATH", str(QA_DIR / "ground_truth.json"))

manifest = json.load(open(MANIFEST_PATH))
sheets = manifest["sheets"]

# Split 232 sheets into 16 parallel batches (~14-15 sheets per agent -> ~87 frames per agent, each read via 14 crisp 2x3 sheets!)
NUM_BATCHES = 16
batches = []
for b_idx in range(NUM_BATCHES):
    s_start = (b_idx * len(sheets)) // NUM_BATCHES
    s_end = ((b_idx + 1) * len(sheets)) // NUM_BATCHES
    sub_sheets = sheets[s_start:s_end]
    if sub_sheets:
        batches.append({
            "batch_id": f"B{b_idx+1:02d}_sheets_{sub_sheets[0]['sheet_idx']:03d}_{sub_sheets[-1]['sheet_idx']:03d}",
            "sheets": sub_sheets,
        })

SCHEMA = {
    "type": "object",
    "properties": {
        "batch_id": {"type": "string"},
        "items": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "session": {"type": "string"},
                    "idx": {"type": "integer"},
                    "mode": {
                        "type": "integer",
                        "description": "0=非高德(宝马菜单/CarPlay桌面/分屏首页/360环影/音乐); 1=高德待机/全览/路线预览('开始导航'/'继续导航'/搜索页); 2=高德巡航电子狗模式(无左上角路线转向黑卡,左上角有胶囊车速或巡航组件); 3=高德路线导航中(左上角有深色转向引导大卡片)"
                    },
                    "card_state": {
                        "type": "string",
                        "enum": ["none", "normal", "sliding", "junction"],
                        "description": "左上角导航卡状态: none(mode!=3), normal(完整静止的转向卡), sliding(卡片正在左右轮播切换动画、被截断或两张卡交替缝隙), junction(转向卡下方展开了绿色/路口放大实景图)"
                    },
                    "turn_dist_m": {
                        "type": "integer",
                        "description": "左上角转向卡显示的距离换算成米(如 325米->325, 38.5公里->38500, 1.5公里->1500; mode!=3 或 sliding看不清填 -1)"
                    },
                    "lanes": {
                        "type": "integer",
                        "description": "左上角转向卡正下方深色车道托盘里的【有效机动车道箭头】数量(注意: 右侧虚线框竖排文字『未划线』应急带不算箭头! 无车道托盘填 0)"
                    },
                    "speed_kmh": {
                        "type": "integer",
                        "description": "高德固定圆形车速球(导航态在卡片右侧 x~904)里显示的车速数字(无车速球填 -1)"
                    },
                    "ball_red": {
                        "type": "boolean",
                        "description": "高德固定圆形车速球本身底色/外圈是否已变成超速红色(深藏青/白色/蓝色/绿色均填 false，只有车速球真变红才填 true)"
                    },
                    "light": {
                        "type": "string",
                        "description": "沿本车绿色导航线正前方最近一个路口的【当前轮】红绿灯(严禁填胶囊下方小字『下轮 ↑153』的下一轮预告! 严禁把底部路名限速牌/高架绿指路牌/应急/多人被拍当红绿灯!): 无红绿灯填 'none'; 单灯格式 '<R|Y|G>-<Up|Left|Right|UTurn|Circle>:<秒数或-1>' 如 'G-Up:31', 'R-Left:111', 'G-Circle:6', 无读秒如 'G-Up:-1'; 同路口并排双灯用 '+' 连接(按从左到右) 如 'R-Left:15+G-Up:28'。若贴顶裁切看不清数字填 ':any' 如 'G-Left:any'。"
                    },
                    "cam_limit": {
                        "type": "integer",
                        "description": "画面地图上浮动电子眼/测速胶囊红圈里的限速数字(如 120, 80, 60; 注意: 1.底部路名栏左侧固定道路限速牌不算浮动电子眼! 2.『违停』『应急』『公交专用』非数字红圈填0! 3.高架绿牌/蓝牌旁静态路牌若无测速距离胶囊填0; 无电子眼填 0)"
                    },
                    "cam_dist_m": {
                        "type": "integer",
                        "description": "浮动电子眼胶囊上显示的米数(如 '385米'->385, '230米(压线)(80)'->230; 若是蓝色『区间测速』起点牌无米数填 -1; cam_limit=0 填 -1)"
                    },
                    "interval_on": {
                        "type": "boolean",
                        "description": "车速球正下方是否挂着纵向长条『区间车速 / 剩余公里(米)』胶囊(蓝底或红底)"
                    },
                    "interval_avg": {
                        "type": "integer",
                        "description": "纵向区间测速胶囊上半部分『区间车速』数字(如 116, 83; interval_on=false 填 -1)"
                    },
                    "interval_rem_m": {
                        "type": "integer",
                        "description": "纵向区间测速胶囊下半部分『剩余公里/剩余米』换算为米(如 15.4剩余公里->15400, 981剩余米->981; interval_on=false 填 -1)"
                    },
                    "road_limit": {
                        "type": "integer",
                        "description": "画面最底部中央道路名称条左侧红圈里的当前道路限速数字(如 [(120) 高速路段]->120, [(80) 快速路]->80; 若路名条无红圈如 [普通辅路] 填 0)"
                    },
                    "note": {
                        "type": "string",
                        "description": "15字以内极简视觉备注(如 '双层灯牌:上绿直31+下轮红153' 或 '高速区间蓝胶囊116/15.4km')"
                    }
                },
                "required": [
                    "session", "idx", "mode", "card_state", "turn_dist_m", "lanes",
                    "speed_kmh", "ball_red", "light", "cam_limit", "cam_dist_m",
                    "interval_on", "interval_avg", "interval_rem_m", "road_limit", "note"
                ]
            }
        }
    },
    "required": ["batch_id", "items"]
}

def build_prompt(b):
    total_f = sum(len(s["frames"]) for s in b["sheets"])
    lines = [
        f"你是独立的车载 HUD 视觉真值盲标专家，负责批次 `{b['batch_id']}`（共 {len(b['sheets'])} 张高清 2x3 拼图，合计 {total_f} 帧实车 CarPlay 画面）。",
        "",
        "【绝对铁律】：",
        "1. 严禁读取工作区里任何 `.json`、`.cpp`、`.h`、`.py`、`.html` 文件！你只能调用 `read_file` 查看下面列出的拼图 `.jpg`（如遇极小字看不清，可额外 `read_file` 查看该格对应的单张原图 `.jpg`）！",
        "2. 必须把本批次每一张 `sheet_XXX.jpg` 都用 `read_file` 打开肉眼逐格看清楚（每张拼图含 `[CELL 1]..[CELL 6]`，标题栏印有准确的 `session=... | idx=...`），一帧都不能漏！",
        "3. 关键标注口径（务必 100% 准确）：",
        "   - **双层红绿灯牌（极其重要！）**：高德有时在主绿灯气泡正下方附带一行小字 `下轮 ↑153` 或 `下轮 🔴120`，那是**下一轮红灯预告**，HUD **绝不显示下轮预告**！`light` 字段必须且只能填上方大圆灯的**当前轮状态**（例如上方绿直行 `31`、下方小字 `下轮 ↑153`，必须填 `G-Up:31`，并在 `note` 注明含下轮小字）！",
        "   - **多路口红绿灯**：若画面同时有近处路口胶囊灯和远处天际线小圆泡/偏离绿色导航线的支路灯，`light` 填本车沿绿色导航线**最近要过的那个路口**。",
        "   - **绝对不能算红绿灯的干扰物**：高速绿底指路牌、底部路名条 `[(120) 高速桥梁]`、红色 `多人被拍` / `(应急)125米` 横幅、封闭车道红叉 `❌`、车标旁红色 `北` 字，这些都不是红绿灯（若无真红绿灯必须填 `none`）！",
        "   - **车速球标红 `ball_red`**：只看 `(904, 96)` 圆形车速球本身是否变成红色底/红圈！深藏青黑底（哪怕车速 134、底部限速 120）只要球本身没变红，`ball_red` 必须填 `false`！",
        "   - **车道数 `lanes`**：只数左上角卡片下方车道栏里的箭头个数；最右侧虚线框里的竖排文字 `未划线` 不算车道箭头！",
        "   - **电子眼 `cam_limit` / `cam_dist_m` vs 纵向区间胶囊 `interval_*` vs 底部道路限速 `road_limit`**：三者分开填！底部路名旁红圈填 `road_limit`；车速球正下方蓝/红竖条 `区间车速 / 剩余公里` 填 `interval_*`；地图上带米数的白底/红底电子眼胶囊（含双圈如 `230米(压线)(80)`）填 `cam_limit=80, cam_dist_m=230`。",
        "",
        "本批次待逐张查看的拼图清单："
    ]
    for s in b["sheets"]:
        f_desc = ", ".join(f"CELL{f['cell']}=({f['session']} idx={f['idx']})" for f in s["frames"])
        lines.append(f"- `{s['sheet_path']}` -> {f_desc}")
    lines.append("\n全部看完核对无误后，调用 `finish` 返回完整 JSON。")
    return "\n".join(lines)

phase("Stage 1: 16路独立子Agent并行盲标 1,392 帧地面真值")
log(f"启动 {len(batches)} 个盲标子 Agent，逐张审阅 {len(sheets)} 张拼图...")

results = await parallel(
    batches,
    lambda b: agent(
        prompt=build_prompt(b),
        schema=SCHEMA,
        role=f"盲标员 {b['batch_id'][:3]}",
        type_name="research",
    )
)

phase("Stage 2: 汇总校验并持久化地面真值库 ground_truth.json")
all_items = {}
for b, res in zip(batches, results):
    for it in res["items"]:
        all_items[(it["session"], it["idx"])] = it

ordered = []
missing = []
for s in sheets:
    for f in s["frames"]:
        k = (f["session"], f["idx"])
        if k in all_items:
            rec = dict(all_items[k])
            rec["file"] = f["file"]
            rec["path"] = f["path"]
            ordered.append(rec)
        else:
            missing.append(k)

out_obj = {
    "total_expected": manifest["total_frames"],
    "total_labeled": len(ordered),
    "missing_count": len(missing),
    "items": ordered,
}
with open(OUT_GT_PATH, "w", encoding="utf-8") as fp:
    json.dump(out_obj, fp, ensure_ascii=False, indent=2)

log(f"已写入 {OUT_GT_PATH}: 共标注 {len(ordered)} / {manifest['total_frames']} 帧 (缺失 {len(missing)} 帧)")
print(f"GROUND_TRUTH_DONE labeled={len(ordered)} missing={len(missing)}")
