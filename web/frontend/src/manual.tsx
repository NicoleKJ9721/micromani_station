import { useState } from "react";
import { Crosshair, FileSearch, Home, Minus, Navigation, Plus } from "lucide-react";
import { postAction } from "./api";
import type { ArmConfig, ArmState, HwSide, StationConfig } from "./types";
import { Badge, Button, Card, fmt, isStale } from "./ui";

type Act = (path: string, label: string, body?: unknown) => unknown;

/** 步长预设：直线轴 0.1 µm – 1 mm，旋转轴 0.001 – 10°；另可自定义（B-30）。 */
const STEPS = [
  { label: "0.1 µm", lin: 0.0001, rot: 0.001 },
  { label: "1 µm", lin: 0.001, rot: 0.01 },
  { label: "10 µm", lin: 0.01, rot: 0.1 },
  { label: "100 µm", lin: 0.1, rot: 1.0 },
  { label: "1 mm", lin: 1.0, rot: 10.0 },
];
const CUSTOM = STEPS.length;
const BIG_MOVE = { lin: 1.0, rot: 5.0 };          // 绝对定位超过此行程要二次确认（mm / °）
const num = (s: string) => { const v = Number(s); return s.trim() !== "" && Number.isFinite(v) ? v : null; };

const HW_LABEL: Record<HwSide, string> = { hw_left: "硬件左臂", hw_right: "硬件右臂" };
type Probe = { axes: Record<string, Record<string, number | string>>; inputs_raw: number | string };

function semantic(arr: (number | null)[] | undefined, cfg: ArmConfig, i: number): number | null {
  const v = arr?.[cfg.axis_map[i]];
  return v === null || v === undefined || !Number.isFinite(v) ? null : v * cfg.axis_sign[i];
}

/** 手动面板：只在“备战”（ARMED）时可用；点动越软限位由网关拒绝，驱动再按安全状态检查一次。 */
export function ManualPanel({ hw, cfg, station, arm, armed, act, busy }: {
  hw: HwSide; cfg: ArmConfig; station: StationConfig; arm: ArmState | null | undefined; armed: boolean;
  act: Act; busy: (p: string) => boolean;
}) {
  const [step, setStep] = useState(1);
  const [customLin, setCustomLin] = useState("5");       // µm
  const [customRot, setCustomRot] = useState("0.05");    // °
  const [speedLin, setSpeedLin] = useState("");          // mm/s，空 = 默认
  const [speedRot, setSpeedRot] = useState("");          // °/s
  const [goto, setGoto] = useState<string[]>(["", "", "", "", "", ""]);
  const [homeMask, setHomeMask] = useState(0);
  const [probe, setProbe] = useState<Probe | null>(null);
  const [probeMsg, setProbeMsg] = useState("");
  const [probing, setProbing] = useState(false);
  if (!station.manual) return null;
  const ok = armed && !!arm?.online && !isStale(arm);
  const why = !armed ? "先“使能”进入备战状态（遥操作 / 录制中不可手动）" : !ok ? "滑台离线或数据过期" : "";

  const isLin = (i: number) => station.axis_units[i] === "mm";
  const stepOf = (i: number): number | null => {
    if (step < CUSTOM) return isLin(i) ? STEPS[step].lin : STEPS[step].rot;
    const v = num(isLin(i) ? customLin : customRot);
    return v === null || v <= 0 ? null : isLin(i) ? v / 1000 : v;
  };
  const speedOf = (i: number): number => { const v = num(isLin(i) ? speedLin : speedRot); return v !== null && v > 0 ? v : 0; };
  const label = (i: number, v: number) => `${station.axis_names[i]} ${isLin(i) ? `${+(v * 1000).toPrecision(6)} µm` : `${+v.toPrecision(6)}°`}`;
  const jog = (i: number, dir: 1 | -1) => {
    const st = stepOf(i);
    if (st === null) return;
    act(`manual/${hw}/jog`, `${HW_LABEL[hw]} ${dir > 0 ? "+" : "−"}${label(i, st)}`, { axis: i, delta: dir * st, speed: speedOf(i) });
  };
  const moveTo = (i: number, cur: number | null) => {
    const t = num(goto[i]);
    if (t === null) return;
    const far = cur === null || Math.abs(t - cur) > (isLin(i) ? BIG_MOVE.lin : BIG_MOVE.rot);
    if (far && !window.confirm(`${HW_LABEL[hw]} ${station.axis_names[i]}：从 ${cur === null ? "未知位置" : fmt(cur, 4)} 移动到 ${t} ${station.axis_units[i]}，`
      + `行程较大，确认？\n（速度 ${speedOf(i) || station.manual!.default_speed[i]} ${station.axis_units[i]}/s，可随时按 Esc 急停）`)) return;
    act(`manual/${hw}/goto`, `${HW_LABEL[hw]} ${station.axis_names[i]} → ${t}`, { axis: i, target: t, speed: speedOf(i) });
  };
  const home = () => {
    const names = station.axis_names.filter((_, i) => homeMask & (1 << i)).join("、");
    if (!window.confirm(`${HW_LABEL[hw]}：对 ${names} 执行控制器回零（原点搜索）？\n\n真机首次回零前须确认原点 / 限位开关接线与极性，`
      + "回零过程中请看着设备，随时按 Esc 急停。")) return;
    act(`manual/${hw}/home`, `${HW_LABEL[hw]} 回零`, { axes: homeMask });
  };
  const readParams = async () => {
    setProbing(true);
    const r = await postAction(`arm/${hw}/probe`) as { success: boolean; message: string; data?: Probe | null };
    setProbing(false);
    setProbe(r.success && r.data ? r.data : null);
    setProbeMsg(r.success ? "" : r.message);
  };

  const params = probe ? Object.keys(Object.values(probe.axes)[0] ?? {}) : [];
  return (
    <Card title="手动" icon={<Crosshair size={16} />} extra={<>
      <Badge tone={ok ? "ok" : "muted"} title={why}>{ok ? "可点动" : "不可用"}</Badge>
    </>}>
      {!ok && <div className="muted manual-why">{why}</div>}
      <div className="manual-ctl">
        <span className="muted">步长</span>
        <div className="seg">
          {STEPS.map((s, k) => (
            <button key={s.label} className={k === step ? "on" : ""} onClick={() => setStep(k)}
              title={`直线 ${+(s.lin * 1000).toPrecision(6)} µm / 旋转 ${s.rot}°`}>{s.label}</button>
          ))}
          <button className={step === CUSTOM ? "on" : ""} onClick={() => setStep(CUSTOM)}>自定义</button>
        </div>
        {step === CUSTOM && <>
          <input className="num" value={customLin} onChange={(e) => setCustomLin(e.target.value)} title="直线轴步长（µm）" /><span className="muted">µm</span>
          <input className="num" value={customRot} onChange={(e) => setCustomRot(e.target.value)} title="旋转轴步长（°）" /><span className="muted">°</span>
        </>}
      </div>
      <div className="manual-ctl">
        <span className="muted">速度</span>
        <input className="num" value={speedLin} placeholder={String(station.manual.default_speed[0])}
          onChange={(e) => setSpeedLin(e.target.value)} title={`直线轴速度（mm/s），空 = 默认，上限 ${station.manual.max_speed[0]}`} /><span className="muted">mm/s</span>
        <input className="num" value={speedRot} placeholder={String(station.manual.default_speed[3])}
          onChange={(e) => setSpeedRot(e.target.value)} title={`旋转轴速度（°/s），空 = 默认，上限 ${station.manual.max_speed[3]}`} /><span className="muted">°/s</span>
        <span className="muted small">单步上限 {station.manual.max_step[0]} mm / {station.manual.max_step[3]}°</span>
      </div>
      <table className="axes manual">
        <tbody>
          {station.axis_names.map((name, i) => {
            const en = cfg.enabled_axes[i];
            const v = semantic(arm?.cmd_pos, cfg, i);
            const unit = station.axis_units[i];
            const st = stepOf(i);
            const p = `manual/${hw}/jog`;
            const tgt = num(goto[i]);
            const outside = tgt !== null && (tgt < cfg.soft_min[i] || tgt > cfg.soft_max[i]);
            return (
              <tr key={name} className={en ? "" : "axis-off"}>
                <td>
                  <label className="home-pick" title="勾选后用“回零所选轴”">
                    <input type="checkbox" disabled={!en} checked={!!(homeMask & (1 << i))}
                      onChange={(e) => setHomeMask((m) => (e.target.checked ? m | (1 << i) : m & ~(1 << i)))} />
                    <span className="axis-name">{name}</span>
                  </label>
                </td>
                <td className="mono">{fmt(v, unit === "mm" ? 4 : 3)} <span className="muted unit">{unit}</span></td>
                <td className="jog-btns">
                  <Button size="sm" disabled={!ok || !en || st === null || busy(p)} onClick={() => jog(i, -1)} title={st === null ? "步长无效" : `−${label(i, st)}`}><Minus size={13} /></Button>
                  <Button size="sm" disabled={!ok || !en || st === null || busy(p)} onClick={() => jog(i, 1)} title={st === null ? "步长无效" : `+${label(i, st)}`}><Plus size={13} /></Button>
                </td>
                <td className="goto">
                  <input className={`num ${outside ? "bad" : ""}`} value={goto[i]} disabled={!en} placeholder="目标"
                    title={`绝对目标（${unit}），软限位 [${cfg.soft_min[i]}, ${cfg.soft_max[i]}]`}
                    onChange={(e) => setGoto((g) => g.map((x, k) => (k === i ? e.target.value : x)))}
                    onKeyDown={(e) => { if (e.key === "Enter" && ok && en && tgt !== null && !outside) moveTo(i, v); }} />
                  <Button size="sm" variant="ghost" disabled={!ok || !en || tgt === null || outside || busy(`manual/${hw}/goto`)}
                    onClick={() => moveTo(i, v)} title={outside ? "超出软限位" : "移动到该绝对位置"}><Navigation size={13} /></Button>
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
      <div className="btn-row">
        <Button size="sm" disabled={!ok || !homeMask} busy={busy(`manual/${hw}/home`)} onClick={home}
          title="控制器回零（0xA1），速度取控制器 HOME_SPD 参数"><Home size={13} />回零所选轴</Button>
        <Button size="sm" variant="ghost" busy={probing} onClick={readParams}
          title="只读：全部轴参数与输入口（遥操作中不可用）"><FileSearch size={13} />读控制器参数</Button>
        {probe && <Button size="sm" variant="ghost" onClick={() => setProbe(null)}>收起</Button>}
      </div>
      {probeMsg && <div className="alert alert-danger">{probeMsg}</div>}
      {probe && (
        <div className="probe-wrap">
          <table className="axes probe">
            <thead><tr><th>参数</th>{Object.keys(probe.axes).map((a) => <th key={a}>{a}</th>)}</tr></thead>
            <tbody>
              {params.map((k) => (
                <tr key={k}>
                  <td className="mono">{k}</td>
                  {Object.values(probe.axes).map((row, j) => {
                    const v = row[k];
                    return <td key={j} className="mono">{typeof v === "number" ? (k === "SIGNAL_LEVEL" ? `0x${v.toString(16)}` : String(v)) : "—"}</td>;
                  })}
                </tr>
              ))}
            </tbody>
          </table>
          <div className="muted">输入口原始值：{typeof probe.inputs_raw === "number" ? `0x${probe.inputs_raw.toString(16)}` : probe.inputs_raw}
            （位序与有效电平待真机核实）</div>
        </div>
      )}
    </Card>
  );
}
