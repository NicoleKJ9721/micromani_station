// 数值换算与“是否正常”判定。单位与旧平台界面一致：平移 µm（1 位）、旋转 °（2 位）、夹爪 mm、力 mN、力矩 mN·m。
import { useEffect, useRef, useState } from "react";
import type { ArmConfig, HwSide, Snapshot, StationConfig } from "./types";

export type Level = "ok" | "warn" | "error" | "none";
export const worst = (...ls: Level[]): Level =>
  ls.includes("error") ? "error" : ls.includes("warn") ? "warn" : ls.every((l) => l === "none") ? "none" : "ok";

export const STALE_S = 1.0;
export const fresh = (x: { age_s: number } | null | undefined): boolean => !!x && x.age_s <= STALE_S;

/** 物理轴序（mm、deg）→ 语义轴序（X Y Z Roll Pitch Yaw）显示单位（µm、°）。 */
export function semanticDisplay(phys: (number | null)[] | undefined, cfg: ArmConfig): (number | null)[] {
  return [0, 1, 2, 3, 4, 5].map((i) => {
    const v = phys?.[cfg.axis_map[i]];
    if (v === null || v === undefined || !Number.isFinite(v)) return null;
    const s = v * cfg.axis_sign[i];
    return i < 3 ? s * 1000 : s;
  });
}

/** 软限位：超出 → error，距边界不到 5% 行程 → warn。value 为显示单位。 */
export function limitLevel(value: number | null, cfg: ArmConfig, i: number): Level {
  if (value === null) return "none";
  const k = i < 3 ? 1000 : 1;
  const lo = cfg.soft_min[i] * k, hi = cfg.soft_max[i] * k, m = 0.05 * (hi - lo);
  if (value < lo || value > hi) return "error";
  return value - lo < m || hi - value < m ? "warn" : "ok";
}
export const limitPos = (value: number | null, cfg: ArmConfig, i: number): number => {
  if (value === null) return 50;
  const k = i < 3 ? 1000 : 1;
  return Math.min(100, Math.max(0, ((value - cfg.soft_min[i] * k) / ((cfg.soft_max[i] - cfg.soft_min[i]) * k)) * 100));
};

/** 力通道：≥ 阈值 → error（报警），≥ 80% → warn（同旧平台 forceChannelLevel 的报警档）。 */
export function forceLevel(v: number | null | undefined, warn: number): Level {
  if (v === null || v === undefined || !Number.isFinite(v)) return "none";
  const a = Math.abs(v);
  return a >= warn ? "error" : a >= 0.8 * warn ? "warn" : "ok";
}
export const forceOver = (values: number[] | undefined, warn: number[]): boolean =>
  !!values && values.some((v, i) => Math.abs(v) >= warn[i]);

// ------------------------------------------------------------------ 10 s 历史（曲线）
export interface Sample {
  t: number;
  pose: Partial<Record<HwSide, (number | null)[]>>;
  grip: Partial<Record<HwSide, [number | null, number | null]>>;
  force: Partial<Record<HwSide, number[] | null>>;
}
export const WINDOW_S = 10;

export function useHistory(snap: Snapshot | null, station: StationConfig | null): Sample[] {
  const buf = useRef<Sample[]>([]);
  const [, bump] = useState(0);
  useEffect(() => {
    if (!snap || !station) return;
    const s: Sample = { t: snap.t, pose: {}, grip: {}, force: {} };
    for (const hw of Object.keys(station.arms) as HwSide[]) {
      const arm = snap.arms[hw];
      s.pose[hw] = fresh(arm) ? semanticDisplay(arm!.cmd_pos, station.arms[hw]) : [null, null, null, null, null, null];
      const g = snap.grippers[hw], c = snap.grip_cmd?.[hw];
      s.grip[hw] = [fresh(g) && g!.initialized ? g!.opening_mm : null, c ? c.opening_mm : null];
      const f = snap.force?.[hw];
      s.force[hw] = fresh(f) ? f!.values : null;
    }
    const b = buf.current;
    if (b.length && s.t <= b[b.length - 1].t) return;
    b.push(s);
    while (b.length && b[0].t < s.t - WINDOW_S) b.shift();
    bump((x) => x + 1);
  }, [snap, station]);
  return buf.current;
}

/** 力超限次数：按“由正常变超限”的上升沿计数；reset 变化时清零（例如开始新的录制）。 */
export function useForceAlarmCount(over: boolean, reset: unknown): number {
  const [n, setN] = useState(0);
  const prev = useRef(false);
  useEffect(() => { setN(0); }, [reset]);
  useEffect(() => {
    if (over && !prev.current) setN((x) => x + 1);
    prev.current = over;
  }, [over]);
  return n;
}

export function fmtNum(v: number | null | undefined, dp: number): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return "—";
  const [int, frac] = Math.abs(v).toFixed(dp).split(".");
  const g = int.replace(/\B(?=(\d{3})+(?!\d))/g, " ");            // 千分位用空格，与设计稿一致
  return (v < 0 && Number(v.toFixed(dp)) !== 0 ? "-" : "") + g + (frac ? "." + frac : "");
}
