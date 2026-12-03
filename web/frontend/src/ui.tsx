import type { ReactNode } from "react";
import { Loader2 } from "lucide-react";

export type Tone = "ok" | "warn" | "danger" | "info" | "muted";

export function Badge({ tone, children, title }: { tone: Tone; children: ReactNode; title?: string }) {
  return (
    <span className={`badge badge-${tone}`} title={title}>
      {children}
    </span>
  );
}

export function Dot({ tone }: { tone: Tone }) {
  return <span className={`dot dot-${tone}`} />;
}

export function Card({ title, icon, extra, children, className }: {
  title: ReactNode; icon?: ReactNode; extra?: ReactNode; children: ReactNode; className?: string;
}) {
  return (
    <section className={`card ${className ?? ""}`}>
      <header className="card-head">
        <h3>
          {icon}
          {title}
        </h3>
        {extra && <div className="card-extra">{extra}</div>}
      </header>
      <div className="card-body">{children}</div>
    </section>
  );
}

export function Button({ children, onClick, disabled, busy, variant = "default", title, size }: {
  children: ReactNode; onClick?: () => void; disabled?: boolean; busy?: boolean;
  variant?: "default" | "primary" | "danger" | "ghost"; title?: string; size?: "sm";
}) {
  return (
    <button
      className={`btn btn-${variant} ${size === "sm" ? "btn-sm" : ""}`}
      onClick={onClick}
      disabled={disabled || busy}
      title={title}
    >
      {busy && <Loader2 size={14} className="spin" />}
      {children}
    </button>
  );
}

/** 水平条：value 在 [min, max] 内的位置；center=true 时从 0 向两侧填充（软限位条）。 */
export function Bar({ value, min, max, tone = "info", center }: {
  value: number | null; min: number; max: number; tone?: Tone; center?: boolean;
}) {
  if (value === null || !Number.isFinite(value) || max <= min) return <div className="bar" />;
  const clamp = (v: number) => Math.min(1, Math.max(0, v));
  const pos = clamp((value - min) / (max - min));
  if (!center) {
    return (
      <div className="bar">
        <div className={`bar-fill fill-${tone}`} style={{ width: `${pos * 100}%` }} />
      </div>
    );
  }
  const zero = clamp((0 - min) / (max - min));
  const left = Math.min(pos, zero), width = Math.abs(pos - zero);
  return (
    <div className="bar">
      <div className="bar-zero" style={{ left: `${zero * 100}%` }} />
      <div className={`bar-fill fill-${tone}`} style={{ left: `${left * 100}%`, width: `${Math.max(width * 100, 0.8)}%` }} />
    </div>
  );
}

export function KV({ k, children }: { k: ReactNode; children: ReactNode }) {
  return (
    <div className="kv">
      <span className="kv-k">{k}</span>
      <span className="kv-v">{children}</span>
    </div>
  );
}

export const fmt = (v: number | null | undefined, digits = 3) =>
  v === null || v === undefined || !Number.isFinite(v) ? "—" : v.toFixed(digits);

/** 数据新鲜度：超过 stale_s 视为过期。 */
export const isStale = (x: { age_s: number } | null | undefined, stale_s = 1.0) => !x || x.age_s > stale_s;
