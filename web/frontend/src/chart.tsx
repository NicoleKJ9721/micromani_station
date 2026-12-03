// 轻量折线图：双纵轴、纵轴按窗口数据自动缩放、报警阈值线、超限时段标红。无第三方依赖。
export interface Series {
  name: string;
  color: string;
  dashed?: boolean;
  axis?: "left" | "right";
  values: (number | null)[];
}

interface Props {
  title: string;
  t: number[];                    // 时间戳（秒），与 values 等长
  window: number;                 // 横轴宽度（秒）
  series: Series[];
  unitL: string;
  unitR?: string;
  dpL?: number;
  dpR?: number;
  thrL?: number[];                // 左轴报警线（画 ±）
  thrR?: number[];
  alarm?: boolean[];              // 每个样本是否超限
  empty?: string;                 // 无数据时的提示
}

function nice(x: number): number {
  const e = Math.pow(10, Math.floor(Math.log10(x))), f = x / e;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 2.5 ? 2.5 : f <= 5 ? 5 : 10) * e;
}
function scale(vals: number[], extra: number[]): [number, number, number] {
  const all = [...vals, ...extra].filter(Number.isFinite);
  if (!all.length) return [0, 1, 0.25];
  let lo = Math.min(...all), hi = Math.max(...all);
  if (hi - lo < 1e-9) {
    const pad = Math.max(Math.abs(hi) * 0.01, 1e-3);
    lo -= pad; hi += pad;
  }
  const step = nice((hi - lo) / 4);
  return [Math.floor(lo / step) * step, Math.ceil(hi / step) * step, step];
}
/** 小数位数按刻度间距自动加深，避免刻度重复（如 10.1、10.1、10）。 */
const autoDp = (step: number, min: number) => Math.max(min, Math.min(6, -Math.floor(Math.log10(step) + 1e-9)));
const ticks = ([lo, hi, step]: [number, number, number]) => {
  const out: number[] = [];
  for (let v = lo; v <= hi + step / 2; v += step) out.push(v);
  return out;
};

const fmtTick = (v: number, dp: number) => {
  const s = v.toFixed(dp);
  return Number(s) === 0 ? "0" : s;
};

export function Chart({ title, t, window, series, unitL, unitR, dpL = 0, dpR = 2, thrL, thrR, alarm, empty }: Props) {
  const left = series.filter((s) => s.axis !== "right"), right = series.filter((s) => s.axis === "right");
  const hasData = series.some((s) => s.values.some((v) => v !== null && Number.isFinite(v)));
  const sl = scale(left.flatMap((s) => s.values.filter((v): v is number => v !== null)), (thrL ?? []).flatMap((v) => [v, -v]));
  const sr = scale(right.flatMap((s) => s.values.filter((v): v is number => v !== null)), (thrR ?? []).flatMap((v) => [v, -v]));
  const t1 = t.length ? t[t.length - 1] : 0, t0 = t1 - window;
  const x = (ti: number) => ((ti - t0) / window) * 100;
  const yl = (v: number) => 100 - ((v - sl[0]) / (sl[1] - sl[0])) * 100;
  const yr = (v: number) => 100 - ((v - sr[0]) / (sr[1] - sr[0])) * 100;

  const path = (vals: (number | null)[], y: (v: number) => number) => {
    let d = "", pen = false;
    vals.forEach((v, i) => {
      if (v === null || !Number.isFinite(v)) { pen = false; return; }
      d += `${pen ? "L" : "M"}${x(t[i]).toFixed(2)} ${y(v).toFixed(2)}`;
      pen = true;
    });
    return d;
  };
  // 超限时段
  const spans: [number, number][] = [];
  alarm?.forEach((a, i) => {
    if (!a) return;
    const last = spans[spans.length - 1];
    if (last && last[1] === i - 1) last[1] = i; else spans.push([i, i]);
  });
  const over = spans.length > 0;

  return (
    <div className={`plot ${over ? "plot-alarm" : ""}`}>
      <div className="plot-h">
        <b>{title}</b>
        <span className="legend">
          {left.map((s) => <span key={s.name} className={s.dashed ? "dash" : ""} style={{ color: s.color }}>{s.name}</span>)}
          {right.length > 0 && <i className="legend-sep" />}
          {right.map((s) => <span key={s.name} className="dash" style={{ color: s.color }}>{s.name}</span>)}
        </span>
      </div>
      <div className={`plot-area ${right.length ? "two" : ""}`}>
        <span className="unit l">{unitL}</span>
        {unitR && right.length > 0 && <span className="unit r">{unitR}</span>}
        <div className="plot-canvas">
          {!hasData ? <div className="plot-empty">{empty ?? "无数据"}</div> : (
            <>
              <svg viewBox="0 0 100 100" preserveAspectRatio="none">
                {ticks(sl).map((v) => <line key={v} x1="0" x2="100" y1={yl(v)} y2={yl(v)} className="grid" vectorEffect="non-scaling-stroke" />)}
                {spans.map(([a, b]) => <rect key={a} x={x(t[a]) - 0.3} width={Math.max(x(t[b]) - x(t[a]), 0.6) + 0.6} y="0" height="100" className="span-alarm" />)}
                {thrL?.flatMap((v) => [v, -v]).map((v, i) => <line key={`l${i}`} x1="0" x2="100" y1={yl(v)} y2={yl(v)} className="thr" vectorEffect="non-scaling-stroke" />)}
                {right.length > 0 && thrR?.flatMap((v) => [v, -v]).map((v, i) => <line key={`r${i}`} x1="0" x2="100" y1={yr(v)} y2={yr(v)} className="thr thr-r" vectorEffect="non-scaling-stroke" />)}
                {left.map((s) => <path key={s.name} d={path(s.values, yl)} stroke={s.color} className={`ln ${s.dashed ? "ln-dash" : ""}`} vectorEffect="non-scaling-stroke" />)}
                {right.map((s) => <path key={s.name} d={path(s.values, yr)} stroke={s.color} className="ln ln-dash ln-thin" vectorEffect="non-scaling-stroke" />)}
              </svg>
              {ticks(sl).map((v) => <span key={`tl${v}`} className="tick l" style={{ top: `${yl(v)}%` }}>{fmtTick(v, autoDp(sl[2], dpL))}</span>)}
              {right.length > 0 && ticks(sr).map((v) => <span key={`tr${v}`} className="tick r" style={{ top: `${yr(v)}%` }}>{fmtTick(v, autoDp(sr[2], dpR))}</span>)}
            </>
          )}
        </div>
      </div>
    </div>
  );
}
