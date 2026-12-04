import { useEffect, useState } from "react";
import type { ActionResult, HwSide, OperatorSide, RecorderState, Snapshot, StationConfig } from "./types";
import { GEAR_LABEL, GRIP_LABEL, S, THERMAL_LABEL } from "./types";
import { Chart } from "./chart";
import {
  fmtNum, forceLevel, forceOver, fresh, limitLevel, limitPos, semanticDisplay, WINDOW_S, worst,
  type Level, type Sample,
} from "./model";

export type Act = (path: string, label: string, body?: unknown) => Promise<ActionResult> | void;
export type Busy = (path: string) => boolean;

const OP_LABEL: Record<OperatorSide, string> = { left: "操作者左手", right: "操作者右手" };
export const HW_LABEL: Record<HwSide, string> = { hw_left: "硬件左臂", hw_right: "硬件右臂" };
const AXES = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"];
const FORCE_NAMES = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
const COLORS = ["#4c8dff", "#2fbf8a", "#c792ea"];
const COLORS_R = ["#8fb8ff", "#86e3bf", "#e3c2f7"];
export const CAM_LABEL: Record<string, string> = { microscope: "显微", global: "全局", wrist_left: "左腕", wrist_right: "右腕" };
const lv = (l: Level) => ({ ok: "ok", warn: "warn", error: "err", none: "none" }[l]);

export function Dot({ level }: { level: Level }) {
  return <i className={`dot dot-${lv(level)}`} />;
}
export function Pill({ level, children, title }: { level: Level | "info"; children: React.ReactNode; title?: string }) {
  return <span className={`pill pill-${level === "info" ? "info" : lv(level)}`} title={title}>{children}</span>;
}

// ------------------------------------------------------------------ 手卡
export function HandCard({ side, station, snap, act, busy }: {
  side: OperatorSide; station: StationConfig; snap: Snapshot | null; act: Act; busy: Busy;
}) {
  const hw = station.operator_to_hw[side];
  const cfg = station.arms[hw];
  const idx = side === "left" ? 0 : 1;
  const arm = snap?.arms[hw], grip = snap?.grippers[hw], force = snap?.force?.[hw];
  const teleop = snap?.teleop && fresh(snap.teleop) ? snap.teleop : null;
  const xrHand = snap?.xr && fresh(snap.xr) ? (side === "left" ? snap.xr.left : snap.xr.right) : null;
  const armLive = fresh(arm) && arm!.online;
  const pos = armLive ? semanticDisplay(arm!.cmd_pos, cfg) : [null, null, null, null, null, null];
  const axLv = pos.map((v, i) => (cfg.enabled_axes[i] ? limitLevel(v, cfg, i) : "none"));

  // 跟随误差：平移三轴最大绝对值（µm）
  const lim = station.following_error_limit;
  const fe = armLive ? [0, 1, 2].map((i) => arm!.following_error?.[cfg.axis_map[i]] ?? null) : [];
  const feMax = fe.length && fe.every((v) => v !== null) ? Math.max(...fe.map((v) => Math.abs(v!))) : null;
  const feLimit = lim ? Math.min(...[0, 1, 2].map((i) => lim[cfg.axis_map[i]])) : null;
  const feLv: Level = feMax === null || feLimit === null ? "none" : feMax > feLimit ? "error" : feMax > feLimit / 2 ? "warn" : "ok";

  const armLv: Level = !arm || !fresh(arm) ? "none" : !arm.online || arm.fault_code ? "error" : arm.watchdog_holding ? "warn" : "ok";
  const armText = !arm ? "无数据" : !fresh(arm) ? "数据过期" : !arm.online ? "离线" : arm.fault_code ? `故障 0x${arm.fault_code.toString(16)}` : `在线 ${arm.loop_rate_hz.toFixed(0)} Hz`;

  const fv = fresh(force) ? force!.values : null;
  const fs = snap?.force_status?.[hw];
  const fsLive = !!fs && fs.age_s < 2;
  const [fsLv, fsText]: [Level, string] = !fsLive ? (fv ? ["ok", "模拟"] : ["none", "未接入"])
    : !fs!.connected ? ["error", fs!.error ? `断开 · ${fs!.error}` : "断流"]
    : fs!.sample_hz < 900 ? ["warn", `${fs!.sample_hz.toFixed(0)} Hz（标称 1000）`]
    : ["ok", `${fs!.sample_hz.toFixed(0)} Hz · CRC 错 ${fs!.crc_errors}`];
  const tarePath = `force/${hw}/tare`;
  const fLv = FORCE_NAMES.map((_, i) => forceLevel(fv?.[i], station.force_warn[i]));
  const fOver = forceOver(fv ?? undefined, station.force_warn);

  const gLive = fresh(grip) && grip!.online;
  const gLv: Level = !grip || !fresh(grip) ? "none" : !grip.online || grip.disable_latched || grip.error_code || grip.thermal_state === 2 ? "error"
    : !grip.initialized || !grip.enabled || grip.thermal_state === 1 ? "warn" : "ok";
  const gText = !grip ? "无数据" : !fresh(grip) ? "数据过期" : !grip.online ? "离线" : grip.disable_latched ? "断使能锁存"
    : !grip.initialized ? "未初始化" : !grip.enabled ? "未使能" : grip.error_code ? `错误 ${grip.error_code}`
    : teleop ? (teleop.gripper_synced[idx] ? `已接管 · ${GRIP_LABEL[grip.grip_state] ?? ""}` : "待对位") : GRIP_LABEL[grip.grip_state] ?? "就绪";
  const tempLv: Level = !gLive ? "none" : grip!.thermal_state === 2 ? "error" : grip!.thermal_state === 1 ? "warn" : "ok";

  const overall = fOver ? "error" : worst(armLv, gLv, ...axLv, feLv);
  const overallText = fOver ? "力超限" : overall === "error" ? "故障" : overall === "warn" ? "注意" : overall === "none" ? "无数据" : "正常";
  const gp = (n: string) => `gripper/${hw}/${n}`;
  const gbtn = (n: string, label: string, danger = false) => (
    <button className={`mini ${danger ? "mini-danger" : ""}`} disabled={!gLive || busy(gp(n))}
      onClick={() => act(gp(n), `${HW_LABEL[hw]} 夹爪${label}`)}>{label}</button>
  );

  return (
    <section className={`card hand ${fOver ? "card-alarm" : ""}`}>
      <header className="hand-h">
        <b>{OP_LABEL[side]}</b><span className="muted">→ {HW_LABEL[hw]}</span><span className="sp" />
        <Pill level={overall}><Dot level={overall} />{overallText}</Pill>
      </header>
      <div className="tags">
        <Pill level={teleop?.clutch_engaged[idx] ? "ok" : "none"}>{teleop?.clutch_engaged[idx] ? "离合接合" : "离合松开"}</Pill>
        <Pill level="info">{teleop ? GEAR_LABEL[teleop.gear] ?? "—" : "—"}</Pill>
        <Pill level="none">{teleop?.rotation_enabled[idx] ? "旋转开" : "旋转关"}</Pill>
        <Pill level={!xrHand ? "none" : xrHand.tracked ? "ok" : "warn"}>{!xrHand ? "PICO 无数据" : xrHand.tracked ? "PICO 跟踪" : "PICO 丢失跟踪"}</Pill>
      </div>
      {teleop && teleop.blocker[idx] && <div className="blocker" title={teleop.blocker[idx]}>{teleop.blocker[idx]}</div>}

      <div className="sec-h"><span>滑台 · 指令位置</span>
        <span className={`t-${lv(armLv)}`}><Dot level={armLv} /> {armText}{feMax !== null && <> · 跟随误差 <span className={`mono t-${lv(feLv)}`}>{fmtNum(feMax * 1000, 1)} µm</span></>}</span></div>
      <div className="axes6">
        {AXES.map((name, i) => (
          <div key={name} className={`ax ax-${lv(axLv[i])} ${cfg.enabled_axes[i] ? "" : "ax-off"}`}>
            <div className="ax-k"><span>{name} {i < 3 ? "µm" : "°"}</span><span>{axLv[i] === "warn" ? "近限位" : axLv[i] === "error" ? "超限位" : ""}</span></div>
            <div className="ax-v mono">{fmtNum(pos[i], i < 3 ? 1 : 2)}</div>
            <div className="ax-lim"><i style={{ left: `${limitPos(pos[i], cfg, i)}%` }} /></div>
          </div>
        ))}
      </div>

      <div className="sec-h"><span>六维力（橙线 = 报警阈值）
        <span className={`t-${lv(fsLv)}`} title={fs?.tare_message || ""}> · <Dot level={fsLv} /> {fsText}</span></span>
        <span className={`t-${lv(fOver ? "error" : fv ? "ok" : "none")}`}>
          {!fv ? "未接入" : fOver ? `${FORCE_NAMES.filter((_, i) => fLv[i] === "error").join(" ")} 超限` : "均在阈值内"}</span></div>
      <div className="forces">
        {FORCE_NAMES.map((n, i) => {
          const v = fv?.[i] ?? null, w = station.force_warn[i], full = w * 2;
          const frac = v === null ? 0 : Math.min(Math.abs(v) / full, 1) * 50;
          return (
            <div key={n} className={`fbar f-${lv(fLv[i])}`}>
              <span>{n}</span>
              <div className="fb"><span className="z" /><i style={{ left: `${v !== null && v < 0 ? 50 - frac : 50}%`, width: `${frac}%` }} />
                <em style={{ left: "75%" }} /><em style={{ left: "25%" }} /></div>
              <span className="mono fv">{v === null ? "—" : `${fmtNum(v, i < 3 ? 0 : 1)} ${i < 3 ? "mN" : "mN·m"}`}</span>
            </div>
          );
        })}
      </div>

      <div className="sec-h"><span>夹爪</span><span className={`t-${lv(gLv)}`}><Dot level={gLv} /> {gText}</span></div>
      <div className="grip">
        <div className="gb"><i style={{ width: `${gLive ? (grip!.opening_mm / station.gripper_max_mm) * 100 : 0}%` }} /></div>
        <span className="mono">{gLive ? `${grip!.opening_mm.toFixed(2)} mm` : "—"}</span>
      </div>
      <div className="kvl">
        <span>温度<b className={`mono t-${lv(tempLv)}`}>{gLive ? `${grip!.temperature_c} ℃` : "—"}</b>
          {gLive && grip!.thermal_state > 0 && <em className={`t-${lv(tempLv)}`}>{THERMAL_LABEL[grip!.thermal_state]}</em>}</span>
        <span>夹持力<b className="mono">{gLive ? `${grip!.force_percent}%` : "—"}</b></span>
        <span>电流<b className="mono">{gLive ? grip!.current_raw : "—"}</b></span>
        <span>通信<b className={`mono t-${lv(gLive ? (grip!.loop_rate_hz > 25 ? "ok" : "warn") : "none")}`}>{gLive ? `${grip!.loop_rate_hz.toFixed(0)} Hz` : "—"}</b></span>
      </div>
      <div className="hand-actions">
        {gbtn("initialize", "初始化")}{gbtn("enable", "使能")}{gbtn("disable", "断使能", true)}{gbtn("clear_error", "清错")}
        <span className="sp" />
        <button className="mini" disabled={!fsLive || !fs!.connected || fs!.tare_active || busy(tarePath)}
          title="六维力去皮：传感器须静止、不受力（约 0.5 s）"
          onClick={() => act(tarePath, `${HW_LABEL[hw]} 六维力去皮`)}>{busy(tarePath) ? "去皮中…" : "力去皮"}</button>
        <button className="mini" disabled={!armLive || busy(`arm/${hw}/stop`)} onClick={() => act(`arm/${hw}/stop`, `${HW_LABEL[hw]} 滑台停止`)}>滑台停止</button>
      </div>
    </section>
  );
}

// ------------------------------------------------------------------ 相机墙
/** 相机状态：未接入（灰）/ 断流（红）/ 帧率偏低（黄）/ 正常（绿）。 */
export function cameraLevel(station: StationConfig, snap: Snapshot | null, key: string): [Level, string] {
  const info = station.camera_info?.[key];
  if (!info?.connected) return ["none", "未接入"];
  const c = snap?.cameras?.[key];
  if (!c || c.age_s > 2) return ["error", "相机节点无状态"];
  if (!c.online) return ["error", c.error ? `断流 · ${c.error}` : "断流"];
  if (c.fps < 0.9 * c.fps_target) return ["warn", `${c.fps.toFixed(1)} fps（目标 ${c.fps_target}）`];
  return ["ok", `${c.width}×${c.height} · ${c.fps.toFixed(1)} fps`];
}

function CamImage({ name, width, on }: { name: string; width: number; on: boolean }) {
  const [gen, setGen] = useState(0);                 // 流断了（相机重连、网关重启）就换个 URL 重连
  useEffect(() => { if (on) setGen((g) => g + 1); }, [on]);
  if (!on) return null;
  return <img className="cam-img" src={`/api/camera/${name}/mjpeg?w=${width}&g=${gen}`} alt=""
    onError={() => window.setTimeout(() => setGen((g) => g + 1), 1500)} />;
}

export function CameraWall({ station, snap }: { station: StationConfig; snap: Snapshot | null }) {
  const [order, setOrder] = useState<string[]>(station.cameras);
  useEffect(() => setOrder(station.cameras), [station.cameras]);
  const [big, ...small] = order;
  const swap = (name: string) => setOrder([name, ...order.filter((n) => n !== name)]);
  const tile = (name: string, isBig: boolean) => {
    const [lv, text] = cameraLevel(station, snap, name);
    const on = lv === "ok" || lv === "warn";
    return (
      <div key={name} className={`cam ${isBig ? "cam-big" : ""}`} onClick={() => !isBig && swap(name)} title={isBig ? "" : "点击切换到大画面"}>
        {!on && <div className="cam-empty">{CAM_LABEL[name] ?? name} · {text}</div>}
        <CamImage name={name} width={isBig ? 1280 : 480} on={on} />
        <span className="cam-ov"><Dot level={lv} />{CAM_LABEL[name] ?? name}{on ? ` · ${text}` : ""}</span>
      </div>
    );
  };
  return (
    <div className="cams">
      {big && tile(big, true)}
      <div className="cams-small">{small.map((n) => tile(n, false))}</div>
    </div>
  );
}

// ------------------------------------------------------------------ 曲线
export function HandCharts({ side, station, hist }: { side: OperatorSide; station: StationConfig; hist: Sample[] }) {
  const hw = station.operator_to_hw[side];
  const t = hist.map((s) => s.t);
  const col = (k: number, f: (s: Sample) => (number | null)[] | undefined | null) => hist.map((s) => f(s)?.[k] ?? null);
  const warn = station.force_warn;
  const alarm = hist.map((s) => forceOver(s.force[hw] ?? undefined, warn));
  return (
    <section className="card charts">
      <header className="charts-h"><b>{OP_LABEL[side]} → {HW_LABEL[hw]}</b><span className="muted">最近 {WINDOW_S} s · 纵轴自动缩放</span></header>
      <div className="charts-grid">
        <Chart title="位姿" t={t} window={WINDOW_S} unitL="µm" unitR="°" dpL={1} dpR={2} series={[
          ...[0, 1, 2].map((k) => ({ name: AXES[k], color: COLORS[k], values: col(k, (s) => s.pose[hw]) })),
          ...[3, 4, 5].map((k) => ({ name: AXES[k], color: COLORS_R[k - 3], axis: "right" as const, values: col(k, (s) => s.pose[hw]) })),
        ]} />
        <Chart title="六维力" t={t} window={WINDOW_S} unitL="mN" unitR="mN·m" dpL={0} dpR={1} empty="六维力未接入"
          thrL={[Math.max(warn[0], warn[1]), warn[2]].filter((v, i, a) => a.indexOf(v) === i)} thrR={[warn[3]]} alarm={alarm} series={[
            ...[0, 1, 2].map((k) => ({ name: FORCE_NAMES[k], color: k === 2 ? "#ff7a86" : COLORS[k], values: col(k, (s) => s.force[hw]) })),
            ...[3, 4, 5].map((k) => ({ name: FORCE_NAMES[k], color: COLORS_R[k - 3], axis: "right" as const, values: col(k, (s) => s.force[hw]) })),
          ]} />
        <Chart title="夹爪开口" t={t} window={WINDOW_S} unitL="mm" dpL={1} series={[
          { name: "实测", color: "#4c8dff", values: hist.map((s) => s.grip[hw]?.[0] ?? null) },
          { name: "指令", color: "#9aa7b6", dashed: true, values: hist.map((s) => s.grip[hw]?.[1] ?? null) },
        ]} />
      </div>
    </section>
  );
}

// ------------------------------------------------------------------ 录制条
const REC = { IDLE: 0, RECORDING: 1, PENDING: 2, ERROR: 3 };

function DatasetEditor({ rec, act, busy, onClose }: { rec: RecorderState | null; act: Act; busy: Busy; onClose: () => void }) {
  const [name, setName] = useState(rec?.dataset || `micro_${new Date().toISOString().slice(0, 10).replace(/-/g, "")}`);
  const [task, setTask] = useState(rec?.task ?? "");
  const bad = !name.trim() || /[\\/]/.test(name) || name.trim().startsWith(".");
  const submit = async () => {
    const r = await act("recorder/dataset", rec?.dataset === name.trim() ? "更新任务" : "打开数据集", { name: name.trim(), task: task.trim() });
    if (r && r.success) onClose();
  };
  return (
    <div className="ds-edit">
      <label>数据集<input className="mono" value={name} onChange={(e) => setName(e.target.value)} placeholder="目录名，如 peg_insert_1204" /></label>
      <label className="grow">任务描述<input value={task} onChange={(e) => setTask(e.target.value)} placeholder="LeRobot task，如：左手夹取金腔插入套筒" /></label>
      <span className="muted small">{rec?.dataset_root || "~/micromani_datasets"}/{name.trim() || "…"}（已有则续写）</span>
      <button className="btn btn-primary" disabled={bad || busy("recorder/dataset")} onClick={submit}>
        {busy("recorder/dataset") ? "打开中…" : "确定"}</button>
      <button className="btn" onClick={onClose}>取消</button>
    </div>
  );
}

export function RecordBar({ snap, station, alarms, act, busy }: {
  snap: Snapshot | null; station: StationConfig; alarms: number; act: Act; busy: Busy;
}) {
  const st = snap?.safety && fresh(snap.safety) ? snap.safety.state : -1;
  const rec = snap?.recorder && snap.recorder.age_s < 2 ? snap.recorder : null;
  const rs = rec?.state ?? -1;
  const recording = rec ? rs === REC.RECORDING : st === S.RECORDING;
  const pending = rs === REC.PENDING;
  const [since, setSince] = useState<number | null>(null);
  const [now, setNow] = useState(Date.now());
  const [editing, setEditing] = useState(false);
  useEffect(() => { if (recording) setSince(Date.now()); else if (!pending) setSince(null); }, [recording, pending]);
  useEffect(() => { const h = window.setInterval(() => setNow(Date.now()), 100); return () => window.clearInterval(h); }, []);
  const el = rec && (recording || pending) ? rec.elapsed_s : since ? (now - since) / 1000 : 0;
  const mmss = `${String(Math.floor(el / 60)).padStart(2, "0")}:${(el % 60).toFixed(2).padStart(5, "0")}`;
  const ts = since ? new Date(since).toLocaleTimeString("zh-CN", { hour12: false }) + "." + String(since % 1000).padStart(3, "0") : "—";
  const active = recording || pending;
  const fpsCls = !rec || !recording ? "" : rec.measured_fps >= 29 ? "t-ok" : rec.measured_fps >= 27 ? "t-warn" : "t-err";

  const camBad = station.cameras.filter((k) => station.camera_info?.[k]?.connected && station.camera_info[k].record
    && cameraLevel(station, snap, k)[0] === "error");
  const available = station.recording_available && !!rec;
  const ready = available && rec!.writer_ready && rs === REC.IDLE;
  const why = !station.recording_available ? "录制节点未启动（需要 .venv-lerobot）" : !rec ? "录制节点无响应"
    : !rec.writer_ready ? "先设置数据集" : rs !== REC.IDLE ? "上一条片段尚未保存或丢弃"
    : camBad.length ? `相机无画面：${camBad.map((k) => CAM_LABEL[k] ?? k).join("、")}` : st !== S.TELEOP ? "先进入遥操作" : "";
  const label = recording ? "录制中" : pending ? "待保存" : rs === REC.ERROR ? "录制异常" : "未在录制";

  return (
    <footer className="recbar-wrap">
      {editing && <DatasetEditor rec={rec} act={act} busy={busy} onClose={() => setEditing(false)} />}
      <div className="recbar">
        <span className={`recdot ${recording ? "" : pending ? "pend" : "idle"}`} />
        <b>{label}</b>
        <button className="ds-chip" disabled={!available || active} onClick={() => setEditing((v) => !v)}
          title={active ? "录制中或有待处理片段，不能切换数据集" : "设置数据集与任务描述"}>
          <span className="muted">数据集</span>
          <b className="mono">{rec?.dataset || "未设置"}</b>
          {rec?.writer_ready && <span className="muted">· 已存 {rec.saved_episodes} 条</span>}
          {rec?.task && <span className="ds-task" title={rec.task}>· {rec.task}</span>}
          <span className="muted">✎</span>
        </button>
        <div className="rec-kv">
          <span>开始<b className="mono">{active ? ts : "—"}</b></span>
          <span>时长<b className="mono">{active ? mmss : "—"}</b></span>
          {rec && <span>帧数<b className="mono">{active ? rec.frames : "—"}</b></span>}
          {rec && <span>实测帧率<b className={`mono ${fpsCls}`}>{recording ? rec.measured_fps.toFixed(1) : "—"}</b></span>}
          {rec && <span>对齐异常<b className={`mono ${active ? (rec.alignment_exceptions ? "t-warn" : "t-ok") : ""}`}>{active ? rec.alignment_exceptions : "—"}</b></span>}
          <span>{active ? "本条力超限" : "累计力超限"}<b className={`mono ${alarms ? "t-err" : "t-ok"}`}>{alarms} 次{rec && active ? ` / ${rec.force_alarm_frames} 帧` : ""}</b></span>
          {rec && (rs === REC.ERROR || (!rec.writer_ready && rec.message)) && <span className={rs === REC.ERROR ? "t-err" : "muted"}>{rec.message}</span>}
          {!available && <span className="muted">{why}</span>}
        </div>
        {recording
          ? <button className="btn btn-danger" disabled={busy("safety/stop_recording")} onClick={() => act("safety/stop_recording", "停止录制")}>■ 停止</button>
          : pending
            ? <>
                <button className="btn btn-primary" disabled={busy("recorder/save") || busy("recorder/discard")}
                  onClick={() => act("recorder/save", "保存片段")}>{busy("recorder/save") ? "保存中…" : `✓ 保存（${rec!.frames} 帧）`}</button>
                <button className="btn" disabled={busy("recorder/save") || busy("recorder/discard")}
                  onClick={() => { if (window.confirm(`丢弃这条 ${rec!.frames} 帧的片段？`)) act("recorder/discard", "丢弃片段"); }}>✕ 丢弃</button>
              </>
            : <button className="btn btn-primary" disabled={!ready || camBad.length > 0 || st !== S.TELEOP || busy("safety/start_recording")} title={why}
                onClick={() => act("safety/start_recording", "开始录制")}>● 开始录制</button>}
      </div>
    </footer>
  );
}
