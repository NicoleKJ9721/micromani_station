import { Gauge, Hand, ListChecks, Microscope, Move3d, ThermometerSun } from "lucide-react";
import type {
  ArmConfig, ArmState, GripperState, HwSide, OperatorSide, StationConfig, StationEvent, TeleopState, XrController, XrState,
} from "./types";
import { GEAR_LABEL, GRIP_LABEL, THERMAL_LABEL } from "./types";
import { Badge, Bar, Button, Card, Dot, KV, fmt, isStale, type Tone } from "./ui";
import { ManualPanel } from "./manual";

export type Act = (path: string, label: string, body?: unknown) => unknown;
export type Busy = (path: string) => boolean;

const OP_LABEL: Record<OperatorSide, string> = { left: "操作者左手", right: "操作者右手" };
const HW_LABEL: Record<HwSide, string> = { hw_left: "硬件左臂", hw_right: "硬件右臂" };

// ------------------------------------------------------------------ 机械臂
function semantic(arr: (number | null)[] | undefined, cfg: ArmConfig, i: number): number | null {
  const v = arr?.[cfg.axis_map[i]];
  return v === null || v === undefined || !Number.isFinite(v) ? null : v * cfg.axis_sign[i];
}

export function ArmPanel({ hw, cfg, station, arm, act, busy }: {
  hw: HwSide; cfg: ArmConfig; station: StationConfig; arm: ArmState | null | undefined; act: Act; busy: Busy;
}) {
  const stale = isStale(arm);
  const status: [Tone, string] = !arm ? ["muted", "无数据"] : stale ? ["warn", "数据过期"]
    : !arm.online ? ["danger", "离线"] : arm.fault_code ? ["danger", `故障 0x${arm.fault_code.toString(16)}`]
    : arm.watchdog_holding ? ["warn", "断流保持"] : arm.group_running ? ["info", "运动中"] : ["ok", "在线"];
  const lim = station.following_error_limit;
  return (
    <Card
      title="滑台"
      icon={<Move3d size={16} />}
      extra={<>
        <Badge tone={status[0]}>{status[1]}</Badge>
        {arm && !stale && <span className="muted mono">{fmt(arm.loop_rate_hz, 0)} Hz</span>}
        <Button size="sm" variant="ghost" busy={busy(`arm/${hw}/stop`)} onClick={() => act(`arm/${hw}/stop`, `${HW_LABEL[hw]} 停止`)}
          title="减速停止当前运动（不锁存急停）">停止</Button>
      </>}
    >
      {arm?.fault_text && <div className="alert alert-danger">{arm.fault_text}</div>}
      <table className="axes">
        <thead>
          <tr><th>轴</th><th>指令</th><th>编码器</th><th>跟随误差</th><th className="w-bar">软限位</th></tr>
        </thead>
        <tbody>
          {station.axis_names.map((name, i) => {
            const enabled = cfg.enabled_axes[i];
            const cmd = semantic(arm?.cmd_pos, cfg, i);
            const enc = semantic(arm?.enc_pos, cfg, i);
            const p = cfg.axis_map[i];
            const err = arm?.following_error?.[p] ?? null;
            const errTone: Tone = err === null || !lim ? "muted"
              : Math.abs(err) > lim[p] ? "danger" : Math.abs(err) > lim[p] / 2 ? "warn" : "ok";
            const near = cmd !== null && (cmd - cfg.soft_min[i] < 0.05 * (cfg.soft_max[i] - cfg.soft_min[i])
              || cfg.soft_max[i] - cmd < 0.05 * (cfg.soft_max[i] - cfg.soft_min[i]));
            const d = station.axis_units[i] === "mm" ? 4 : 3;
            return (
              <tr key={name} className={enabled ? "" : "axis-off"}>
                <td>
                  <span className="axis-name">{name}</span>
                  <span className="muted unit">{station.axis_units[i]}</span>
                  {arm?.axis_running?.[p] && <Dot tone="info" />}
                </td>
                <td className="mono">{fmt(cmd, d)}</td>
                <td className="mono muted">{fmt(enc, d)}</td>
                <td className={`mono t-${errTone}`}>{fmt(err, d)}</td>
                <td className="w-bar">
                  <Bar value={cmd} min={cfg.soft_min[i]} max={cfg.soft_max[i]} center tone={near ? "warn" : "info"} />
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </Card>
  );
}

// ------------------------------------------------------------------ 夹爪
export function GripperPanel({ hw, g, maxMm, act, busy, synced }: {
  hw: HwSide; g: GripperState | null | undefined; maxMm: number; act: Act; busy: Busy; synced?: boolean;
}) {
  const stale = isStale(g);
  const status: [Tone, string] = !g ? ["muted", "无数据"] : stale ? ["warn", "数据过期"] : !g.online ? ["danger", "离线"]
    : g.disable_latched ? ["danger", "断使能锁存"] : !g.initialized ? ["warn", "未初始化"]
    : !g.enabled ? ["warn", "未使能"] : g.watchdog_holding ? ["info", "保持开口"] : ["ok", "就绪"];
  // watchdog_holding：遥操作只在扳机变化时下发夹爪指令（避免旧平台反复下发导致发热），驱动随即保持当前开口，属正常状态
  const thermal: Tone = !g ? "muted" : g.thermal_state === 2 ? "danger" : g.thermal_state === 1 ? "warn" : "ok";
  const path = (n: string) => `gripper/${hw}/${n}`;
  const btn = (n: string, label: string, variant: "default" | "danger" = "default") => (
    <Button size="sm" variant={variant} busy={busy(path(n))} disabled={!g?.online}
      onClick={() => act(path(n), `${HW_LABEL[hw]} 夹爪${label}`)}>{label}</Button>
  );
  return (
    <Card title="夹爪" icon={<Hand size={16} />} extra={<Badge tone={status[0]}>{status[1]}</Badge>}>
      <div className="grip-main">
        <div className="grip-open">
          <div className="big mono">{fmt(g?.opening_mm, 2)}<span className="unit">mm</span></div>
          <Bar value={g?.opening_mm ?? null} min={0} max={maxMm} tone="info" />
          <div className="muted small">开口 0 – {maxMm} mm · {g ? GRIP_LABEL[g.grip_state] ?? `状态 ${g.grip_state}` : "—"}
            {synced !== undefined && <> · 遥操作{synced ? "已接管" : "待对位"}</>}
          </div>
        </div>
        <div className="grip-side">
          <KV k={<><ThermometerSun size={13} /> 温度</>}>
            <span className={`mono t-${thermal}`}>{g ? `${g.temperature_c} ℃` : "—"}</span>
            {g && g.thermal_state > 0 && <Badge tone={thermal}>{THERMAL_LABEL[g.thermal_state]}</Badge>}
          </KV>
          <KV k="夹持力">{g ? `${g.force_percent}%` : "—"}</KV>
          <KV k="电流">{g ? <span className="mono">{g.current_raw}</span> : "—"}</KV>
        </div>
      </div>
      {(g?.error_code || g?.fault_text) ? (
        <div className="alert alert-warn">{[g.error_code ? `本体错误 ${g.error_code}：${g.error_text}` : "", g.fault_text].filter(Boolean).join("；")}</div>
      ) : null}
      <div className="btn-row">
        {btn("initialize", "初始化")}
        {btn("enable", "使能")}
        {btn("disable", "断使能", "danger")}
        {btn("clear_error", "清错")}
      </div>
    </Card>
  );
}

// ------------------------------------------------------------------ 每侧遥操作状态条
export function TeleopStrip({ t, idx }: { t: TeleopState | null; idx: 0 | 1 }) {
  const live = t && !isStale(t);
  return (
    <div className="strip">
      <span className="strip-k">遥操作</span>
      <Badge tone={live && t.clutch_engaged[idx] ? "ok" : "muted"}>离合{live && t.clutch_engaged[idx] ? "接合" : "松开"}</Badge>
      <Badge tone={live && t.rotation_enabled[idx] ? "info" : "muted"}>旋转{live && t.rotation_enabled[idx] ? "开" : "关"}</Badge>
      <span className="strip-msg" title={live ? t.blocker[idx] : ""}>{live ? t.blocker[idx] || "跟随中" : "未运行"}</span>
    </div>
  );
}

export function SideColumn({ side, station, arm, grip, teleop, armed, act, busy }: {
  side: OperatorSide; station: StationConfig; arm?: ArmState | null; grip?: GripperState | null;
  teleop: TeleopState | null; armed: boolean; act: Act; busy: Busy;
}) {
  const hw = station.operator_to_hw[side];
  const idx = side === "left" ? 0 : 1;
  return (
    <div className="side">
      <div className="side-head">
        <h2>{OP_LABEL[side]}</h2>
        <span className="muted">→ {HW_LABEL[hw]}</span>
      </div>
      <TeleopStrip t={teleop} idx={idx} />
      <ArmPanel hw={hw} cfg={station.arms[hw]} station={station} arm={arm} act={act} busy={busy} />
      <ManualPanel hw={hw} cfg={station.arms[hw]} station={station} arm={arm} armed={armed} act={act} busy={busy} />
      <GripperPanel hw={hw} g={grip} maxMm={station.gripper_max_mm} act={act} busy={busy}
        synced={teleop && !isStale(teleop) ? teleop.gripper_synced[idx] : undefined} />
    </div>
  );
}

// ------------------------------------------------------------------ PICO
function Hand1({ name, c }: { name: string; c: XrController | undefined }) {
  return (
    <div className="hand">
      <div className="hand-head">
        <strong>{name}</strong>
        <Badge tone={c?.tracked ? "ok" : "muted"}>{c?.tracked ? "跟踪中" : "未跟踪"}</Badge>
      </div>
      <KV k="扳机"><Bar value={c?.trigger ?? null} min={0} max={1} tone="info" /></KV>
      <KV k="握持"><Bar value={c?.grip ?? null} min={0} max={1} tone={c && c.grip >= 0.6 ? "ok" : "info"} /></KV>
      <div className="hand-btns">
        <Badge tone={c?.primary_button ? "info" : "muted"}>档位键</Badge>
        <Badge tone={c?.secondary_button ? "info" : "muted"}>旋转键</Badge>
      </div>
    </div>
  );
}

export function XrPanel({ xr, teleop }: { xr: XrState | null; teleop: TeleopState | null }) {
  const live = xr && !isStale(xr);
  const status: [Tone, string] = !xr ? ["muted", "未启动"] : !live ? ["danger", "断流"] : !xr.connected ? ["warn", "头显未连接"] : ["ok", "已连接"];
  const tl = teleop && !isStale(teleop) ? teleop : null;
  return (
    <Card title="PICO 4" icon={<Gauge size={16} />} extra={<>
      <Badge tone={status[0]}>{status[1]}</Badge>
      {live && xr.battery_percent >= 0 && <span className="muted">电量 {xr.battery_percent}%</span>}
    </>}>
      <div className="xr-top">
        <KV k="档位">{tl ? <Badge tone="info">{GEAR_LABEL[tl.gear] ?? tl.gear}</Badge> : "—"}</KV>
        <KV k="映射频率"><span className="mono">{tl ? `${fmt(tl.rate_hz, 0)} Hz` : "—"}</span></KV>
      </div>
      <div className="hands">
        <Hand1 name="左手" c={live ? xr.left : undefined} />
        <Hand1 name="右手" c={live ? xr.right : undefined} />
      </div>
    </Card>
  );
}

export function CameraPanel() {
  return (
    <Card title="显微画面" icon={<Microscope size={16} />} extra={<Badge tone="muted">未接入</Badge>}>
      <div className="cam-placeholder">相机节点（M2）接入后在这里显示降采样预览</div>
    </Card>
  );
}

// ------------------------------------------------------------------ 事件
export function EventLog({ events }: { events: StationEvent[] }) {
  const list = [...events].reverse();
  return (
    <Card title="事件" icon={<ListChecks size={16} />} className="events-card">
      {list.length === 0 && <div className="muted small">暂无事件</div>}
      <ul className="events">
        {list.map((e, i) => (
          <li key={`${e.t}-${i}`} className={`ev ev-${e.level}`}>
            <span className="mono muted">{new Date(e.t * 1000).toLocaleTimeString("zh-CN", { hour12: false })}</span>
            <span>{e.text}</span>
          </li>
        ))}
      </ul>
    </Card>
  );
}
