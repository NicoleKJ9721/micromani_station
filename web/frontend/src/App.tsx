import { useCallback, useEffect, useState } from "react";
import { AlertTriangle, Bot, Cpu, Database, LayoutDashboard, PlayCircle, Settings2, SlidersHorizontal } from "lucide-react";
import { SettingsPage } from "./settings";
import { fetchConfig, postAction, useSnapshot } from "./api";
import { forceOver, fresh, useForceAlarmCount, useHistory, worst, type Level } from "./model";
import { CAM_LABEL, CameraWall, cameraLevel, Dot, HandCard, HandCharts, HW_LABEL, RecordBar } from "./operate";
import { EventLog, SideColumn, XrPanel } from "./panels";
import { S, STATE_LABEL, type ActionResult, type HwSide, type Snapshot, type StationConfig } from "./types";
import { Button } from "./ui";

type Page = "operate" | "dataset" | "model" | "auto" | "devices" | "settings";
const NAV: { id: Page; label: string; icon: typeof Cpu }[] = [
  { id: "operate", label: "操作台", icon: LayoutDashboard },
  { id: "dataset", label: "数据集", icon: Database },
  { id: "model", label: "模型", icon: Bot },
  { id: "auto", label: "自动", icon: PlayCircle },
  { id: "devices", label: "设备", icon: Settings2 },
  { id: "settings", label: "设置", icon: SlidersHorizontal },
];
const STATE_LV: Record<number, Level | "rec"> = { 0: "none", 1: "ok", 2: "warn", 3: "ok", 4: "rec", 5: "error" };
interface Toast { id: number; ok: boolean; text: string }

// ------------------------------------------------------------------ 顶栏设备状态点
interface Chip { key: string; level: Level; text: string; page: Page }
function chips(snap: Snapshot | null, station: StationConfig, link: string): Chip[] {
  const hws = Object.keys(station.arms) as HwSide[];
  const out: Chip[] = [];
  const armBad = hws.filter((hw) => { const a = snap?.arms[hw]; return !fresh(a) || !a!.online || !!a!.fault_code; });
  out.push({ key: "arm", page: "devices", level: !snap ? "none" : armBad.length ? "error" : "ok",
    text: armBad.length ? `滑台 · ${armBad.map((h) => HW_LABEL[h]).join("、")}异常` : `滑台 ${hws.length}/${hws.length}` });
  const gl = hws.map((hw): [HwSide, Level, string] => {
    const g = snap?.grippers[hw];
    if (!fresh(g) || !g!.online) return [hw, "error", "离线"];
    if (g!.disable_latched) return [hw, "error", "断使能锁存"];
    if (g!.thermal_state === 2) return [hw, "error", `${g!.temperature_c} ℃ 过热保护`];
    if (g!.thermal_state === 1) return [hw, "warn", `${g!.temperature_c} ℃`];
    if (!g!.initialized) return [hw, "warn", "未初始化"];
    return [hw, "ok", ""];
  });
  const gw = gl.filter(([, l]) => l !== "ok");
  out.push({ key: "grip", page: "devices", level: !snap ? "none" : worst(...gl.map(([, l]) => l)),
    text: gw.length ? `夹爪 · ${gw.map(([hw, , t]) => `${HW_LABEL[hw].slice(2)} ${t}`).join("、")}` : `夹爪 ${hws.length}/${hws.length}` });
  const xr = snap?.xr;
  const xrLv: Level = !xr ? "none" : !fresh(xr) ? "error" : !xr.connected ? "warn" : xr.battery_percent >= 0 && xr.battery_percent < 20 ? "warn" : "ok";
  out.push({ key: "xr", page: "devices", level: xrLv,
    text: !xr ? "PICO 未启动" : !fresh(xr) ? "PICO 断流" : !xr.connected ? "PICO 未连接" : `PICO${xr.battery_percent >= 0 ? ` · 电量 ${xr.battery_percent}%` : ""}` });
  const camKeys = station.cameras.filter((k) => station.camera_info?.[k]?.connected);
  const cl = camKeys.map((k): [string, Level] => [k, cameraLevel(station, snap, k)[0]]);
  const cb = cl.filter(([, l]) => l !== "ok");
  out.push({ key: "cam", page: "devices", level: !camKeys.length ? "none" : worst(...cl.map(([, l]) => l)),
    text: !camKeys.length ? "相机 未接入" : cb.length ? `相机 · ${cb.map(([k]) => CAM_LABEL[k] ?? k).join("、")}异常`
      : `相机 ${camKeys.length}/${station.cameras.length}` });
  const fl = hws.map((hw) => fresh(snap?.force?.[hw]));
  const fst = hws.map((hw) => snap?.force_status?.[hw]).filter((f) => f && f.age_s < 2);
  const fBad = hws.filter((hw) => { const f = snap?.force_status?.[hw]; return f && f.age_s < 2 && !f.connected; });
  out.push({ key: "force", page: "devices",
    level: fBad.length ? "error" : fl.every((x) => !x) ? "none" : fl.every(Boolean) ? "ok" : "warn",
    text: fBad.length ? `六维力 · ${fBad.map((h) => HW_LABEL[h]).join("、")}断开`
      : fl.every((x) => !x) ? (fst.length ? "六维力 无数据" : "六维力 未接入") : `六维力 ${fl.filter(Boolean).length}/${hws.length}` });
  out.push({ key: "gw", page: "devices", level: link === "open" ? "ok" : "error", text: link === "open" ? "网关" : "网关断开" });
  return out;
}

export default function App() {
  const [station, setStation] = useState<StationConfig | null>(null);
  const [cfgErr, setCfgErr] = useState("");
  const [page, setPage] = useState<Page>(() => (location.hash.slice(1) as Page) || "operate");
  const { snap, link } = useSnapshot();
  const hist = useHistory(snap, station);
  const [pending, setPending] = useState<Set<string>>(new Set());
  const [toasts, setToasts] = useState<Toast[]>([]);

  useEffect(() => { location.hash = page; }, [page]);
  useEffect(() => {
    let stop = false;
    const load = () => fetchConfig().then(setStation).catch((e) => { setCfgErr(String(e)); if (!stop) window.setTimeout(load, 2000); });
    load();
    return () => { stop = true; };
  }, []);

  const act = useCallback(async (path: string, label: string, body?: unknown) => {
    setPending((p) => new Set(p).add(path));
    const r: ActionResult = await postAction(path, body);
    setPending((p) => { const n = new Set(p); n.delete(path); return n; });
    const id = Date.now() + Math.random();
    setToasts((t) => [...t.slice(-3), { id, ok: r.success, text: `${label}：${r.message || (r.success ? "完成" : "失败")}` }]);
    window.setTimeout(() => setToasts((t) => t.filter((x) => x.id !== id)), r.success ? 3500 : 8000);
    return r;
  }, []);
  const busy = useCallback((p: string) => pending.has(p), [pending]);
  const notify = useCallback((ok: boolean, text: string) => {
    const id = Date.now() + Math.random();
    setToasts((t) => [...t.slice(-3), { id, ok, text }]);
    window.setTimeout(() => setToasts((t) => t.filter((x) => x.id !== id)), ok ? 5000 : 9000);
  }, []);
  const reloadConfig = useCallback(() => { fetchConfig().then(setStation).catch(() => undefined); }, []);
  const estop = useCallback(() => act("safety/estop", "急停"), [act]);
  useEffect(() => {
    const h = (e: KeyboardEvent) => { if (e.key === "Escape") estop(); };
    window.addEventListener("keydown", h);
    return () => window.removeEventListener("keydown", h);
  }, [estop]);

  const safety = snap?.safety && fresh(snap.safety) ? snap.safety : null;
  const st = safety?.state ?? -1;
  const online = link === "open";
  const hws = station ? (Object.keys(station.arms) as HwSide[]) : [];
  const overSides = station ? hws.filter((hw) => fresh(snap?.force?.[hw]) && forceOver(snap!.force![hw]!.values, station.force_warn)) : [];
  const alarmCount = useForceAlarmCount(overSides.length > 0, st === S.RECORDING);

  const stateButtons = () => {
    const b = (name: string, label: string, primary = false, confirm?: string) => (
      <Button key={name} variant={primary ? "primary" : "default"} busy={busy(`safety/${name}`)}
        onClick={() => { if (!confirm || window.confirm(confirm)) act(`safety/${name}`, label); }}>{label}</Button>
    );
    switch (st) {
      case S.READY: return [b("arm", "使能", true)];
      case S.ARMED: return [b("start_teleop", "开始遥操作", true), b("disarm", "失能")];
      case S.TELEOP: return [b("stop_teleop", "停止遥操作")];
      case S.ESTOP_LATCHED: return [b("ack", "复位急停", true, "确认现场安全、故障已排除，复位急停？复位后回到就绪状态。")];
      default: return [];
    }
  };

  const forceChip = () => {
    if (!station || !overSides.length) return null;
    const parts = overSides.map((hw) => {
      const v = snap!.force![hw]!.values, side = station.operator_to_hw.left === hw ? "左手" : "右手";
      const i = v.map((x, k) => Math.abs(x) / station.force_warn[k]).reduce((m, x, k, a) => (x > a[m] ? k : m), 0);
      return `${side} ${["Fx", "Fy", "Fz", "Mx", "My", "Mz"][i]} ${v[i].toFixed(i < 3 ? 0 : 1)} ${i < 3 ? "mN" : "mN·m"}`;
    });
    return <span className="chip chip-alarm"><AlertTriangle size={13} />力超限 · {parts.join("；")}</span>;
  };

  return (
    <div className="shell">
      <nav className="nav">
        <div className="logo"><Cpu size={18} /></div>
        {NAV.map(({ id, label, icon: Icon }) => (
          <button key={id} className={`nav-i ${page === id ? "on" : ""}`} onClick={() => setPage(id)}><Icon size={18} /><span>{label}</span></button>
        ))}
      </nav>
      <div className="main">
        <header className="top">
          <span className="title">{NAV.find((n) => n.id === page)?.label}</span>
          <div className="chips">
            {station && chips(snap, station, link).map((c) => (
              <button key={c.key} className={`chip chip-${c.level}`} onClick={() => setPage(c.page)}><Dot level={c.level} />{c.text}</button>
            ))}
            {forceChip()}
          </div>
          <div className={`state state-${STATE_LV[st] ?? "none"}`}><small>安全状态</small>{safety ? STATE_LABEL[st] : snap ? "监督节点无数据" : "—"}</div>
          <div className="state-btns">{online && stateButtons()}</div>
          <button className="estop" onClick={estop} disabled={!online} title="急停（Esc）">■ 急停<kbd>Esc</kbd></button>
        </header>

        {safety && (safety.active_faults.length > 0 || st === S.ESTOP_LATCHED) && (
          <div className={`banner ${st === S.ESTOP_LATCHED ? "banner-err" : "banner-warn"}`}>
            <AlertTriangle size={16} />
            {st === S.ESTOP_LATCHED && <b>急停已锁存{safety.last_estop_source ? `（来源：${safety.last_estop_source}）` : ""}。</b>}
            {safety.active_faults.length > 0 && <span>当前故障：{safety.active_faults.join("；")}</span>}
          </div>
        )}
        {!station && <div className="banner banner-warn"><AlertTriangle size={16} />正在读取平台配置… {cfgErr}</div>}

        {station && page === "operate" && (
          <>
            <div className="row1">
              <HandCard side="left" station={station} snap={snap} act={act} busy={busy} />
              <CameraWall station={station} snap={snap} />
              <HandCard side="right" station={station} snap={snap} act={act} busy={busy} />
            </div>
            <div className="row2">
              <HandCharts side="left" station={station} hist={hist} />
              <HandCharts side="right" station={station} hist={hist} />
            </div>
            <RecordBar snap={snap} station={station} alarms={alarmCount} act={act} busy={busy} />
          </>
        )}
        {station && page === "devices" && (
          <div className="devices">
            {(["left", "right"] as const).map((side) => {
              const hw = station.operator_to_hw[side];
              return <SideColumn key={side} side={side} station={station} arm={snap?.arms[hw]} grip={snap?.grippers[hw]}
                teleop={snap?.teleop ?? null} armed={st === S.ARMED} act={act} busy={busy} />;
            })}
            <aside className="side">
              <div className="side-head"><h2>输入与事件</h2></div>
              <XrPanel xr={snap?.xr ?? null} teleop={snap?.teleop ?? null} />
              <EventLog events={snap?.events ?? []} />
            </aside>
          </div>
        )}
        {station && page === "settings" && <SettingsPage notify={notify} onChanged={reloadConfig} />}
        {station && (page === "dataset" || page === "model" || page === "auto") && (
          <div className="placeholder">
            <b>{NAV.find((n) => n.id === page)?.label}</b>
            <span>{page === "dataset" ? "数据集列表、回放与质检（B-32，录制链路 M4 完成后接入）"
              : page === "model" ? "模型与微调（沿用旧平台功能，后续接入）" : "自动执行（策略推理，后续接入）"}</span>
          </div>
        )}
      </div>
      <div className="toasts">{toasts.map((t) => <div key={t.id} className={`toast ${t.ok ? "toast-ok" : "toast-err"}`}>{t.text}</div>)}</div>
    </div>
  );
}
