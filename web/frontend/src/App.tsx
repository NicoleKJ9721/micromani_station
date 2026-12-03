import { useCallback, useEffect, useState } from "react";
import { AlertTriangle, CircleStop, Cpu, Wifi, WifiOff } from "lucide-react";
import { fetchConfig, postAction, useSnapshot } from "./api";
import { CameraPanel, EventLog, SideColumn, XrPanel } from "./panels";
import { S, STATE_LABEL, type ActionResult, type StationConfig } from "./types";
import { Badge, Button, isStale, type Tone } from "./ui";

const STATE_TONE: Record<number, Tone> = { 0: "muted", 1: "info", 2: "warn", 3: "ok", 4: "danger", 5: "danger" };

interface Toast { id: number; ok: boolean; text: string }

export default function App() {
  const [station, setStation] = useState<StationConfig | null>(null);
  const [cfgErr, setCfgErr] = useState("");
  const { snap, link } = useSnapshot();
  const [pending, setPending] = useState<Set<string>>(new Set());
  const [toasts, setToasts] = useState<Toast[]>([]);

  useEffect(() => {
    let stop = false;
    const load = () => fetchConfig().then(setStation).catch((e) => {
      setCfgErr(String(e));
      if (!stop) window.setTimeout(load, 2000);
    });
    load();
    return () => { stop = true; };
  }, []);

  const act = useCallback(async (path: string, label: string) => {
    setPending((p) => new Set(p).add(path));
    const r: ActionResult = await postAction(path);
    setPending((p) => { const n = new Set(p); n.delete(path); return n; });
    const id = Date.now() + Math.random();
    setToasts((t) => [...t.slice(-3), { id, ok: r.success, text: `${label}：${r.message || (r.success ? "完成" : "失败")}` }]);
    window.setTimeout(() => setToasts((t) => t.filter((x) => x.id !== id)), r.success ? 3500 : 8000);
  }, []);
  const busy = useCallback((p: string) => pending.has(p), [pending]);

  const estop = useCallback(() => act("safety/estop", "急停"), [act]);
  useEffect(() => {      // Esc = 急停（页面获得焦点时）
    const h = (e: KeyboardEvent) => { if (e.key === "Escape") estop(); };
    window.addEventListener("keydown", h);
    return () => window.removeEventListener("keydown", h);
  }, [estop]);

  const safety = snap?.safety && !isStale(snap.safety) ? snap.safety : null;
  const st = safety?.state ?? -1;
  const online = link === "open";

  const controls = () => {
    const b = (name: string, label: string, variant: "primary" | "default" = "default", opts: { disabled?: boolean; title?: string; confirm?: string } = {}) => (
      <Button key={name} variant={variant} busy={busy(`safety/${name}`)} disabled={opts.disabled} title={opts.title}
        onClick={() => { if (!opts.confirm || window.confirm(opts.confirm)) act(`safety/${name}`, label); }}>{label}</Button>
    );
    switch (st) {
      case S.READY: return [b("arm", "使能", "primary")];
      case S.ARMED: return [b("start_teleop", "开始遥操作", "primary"), b("disarm", "失能")];
      case S.TELEOP: return [
        b("start_recording", "开始录制", "primary", { disabled: !station?.recording_available, title: station?.recording_available ? "" : "录制节点（M4）尚未接入" }),
        b("stop_teleop", "停止遥操作"),
      ];
      case S.RECORDING: return [b("stop_recording", "停止录制", "primary")];
      case S.ESTOP_LATCHED: return [b("ack", "复位急停", "primary", { confirm: "确认现场安全、故障已排除，复位急停？复位后回到就绪状态。" })];
      default: return [];
    }
  };

  return (
    <div className="app">
      <header className="topbar">
        <div className="brand">
          <Cpu size={20} />
          <div>
            <div className="brand-name">双臂微操作平台</div>
            <div className="brand-sub">{station?.contract ?? "—"}</div>
          </div>
        </div>
        <div className="link">
          {online ? <Wifi size={15} /> : <WifiOff size={15} />}
          <span>{online ? "网关已连接" : link === "connecting" ? "连接中…" : "网关断开"}</span>
        </div>
        <div className={`state state-${STATE_TONE[st] ?? "muted"}`}>
          <span className="state-k">安全状态</span>
          <span className="state-v">{safety ? STATE_LABEL[st] ?? safety.state_name : snap ? "监督节点无数据" : "—"}</span>
        </div>
        <div className="controls">{online && controls()}</div>
        <button className="estop" onClick={estop} disabled={!online} title="急停（Esc）">
          <CircleStop size={22} />
          <span>急停</span>
          <kbd>Esc</kbd>
        </button>
      </header>

      {safety && (safety.active_faults.length > 0 || st === S.ESTOP_LATCHED) && (
        <div className={`banner ${st === S.ESTOP_LATCHED ? "banner-danger" : "banner-warn"}`}>
          <AlertTriangle size={18} />
          <div>
            {st === S.ESTOP_LATCHED && <strong>急停已锁存{safety.last_estop_source ? `（来源：${safety.last_estop_source}）` : ""}。</strong>}
            {safety.active_faults.length > 0 && <span> 当前故障：{safety.active_faults.join("；")}</span>}
          </div>
        </div>
      )}
      {!station && <div className="banner banner-warn"><AlertTriangle size={18} /> 正在读取平台配置… {cfgErr}</div>}

      {station && (
        <main className="grid">
          {(["left", "right"] as const).map((side) => {
            const hw = station.operator_to_hw[side];
            return (
              <SideColumn key={side} side={side} station={station} arm={snap?.arms[hw]} grip={snap?.grippers[hw]}
                teleop={snap?.teleop ?? null} act={act} busy={busy} />
            );
          })}
          <aside className="side">
            <div className="side-head"><h2>输入与记录</h2>{snap?.safety && <Badge tone="muted">{STATE_LABEL[snap.safety.state]}</Badge>}</div>
            <XrPanel xr={snap?.xr ?? null} teleop={snap?.teleop ?? null} />
            <CameraPanel />
            <EventLog events={snap?.events ?? []} />
          </aside>
        </main>
      )}

      <div className="toasts">
        {toasts.map((t) => <div key={t.id} className={`toast ${t.ok ? "toast-ok" : "toast-err"}`}>{t.text}</div>)}
      </div>
    </div>
  );
}
