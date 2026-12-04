import { useCallback, useEffect, useMemo, useState } from "react";
import { Camera, Download, RotateCcw, Save, Trash2, Upload } from "lucide-react";
import { Badge, Button, Card } from "./ui";

/** “硬件设置”页（B-31）：白名单参数在线修改，保存到 config/overrides.yaml；参数快照。 */

type Val = number | boolean | string | (number | boolean)[];
interface Item {
  key: string; group: string; label: string; kind: string; length: number; lo: number | null; hi: number | null;
  unit: string; labels: string[]; choices: string[]; live: boolean; restart: string[]; help: string;
  value: Val; base: Val; overridden: boolean;
}
interface Group { key: string; label: string; help: string }
interface Snap { name: string; mtime: number; keys: number }
interface SettingsData { groups: Group[]; items: Item[]; snapshots: Snap[]; overrides_file: string; overrides_enabled: boolean }
interface ApplyRes { success: boolean; message: string; results?: Record<string, { applied: string; message?: string }>; restart?: string[] }

type Draft = Record<string, string | boolean | (string | boolean)[]>;

const toDraft = (it: Item): string | boolean | (string | boolean)[] =>
  Array.isArray(it.value) ? it.value.map((v) => (typeof v === "boolean" ? v : String(v)))
    : typeof it.value === "boolean" ? it.value : String(it.value ?? "");

function parseOne(kind: string, v: string | boolean): number | boolean | string | null {
  if (typeof v === "boolean") return v;
  if (kind === "str" || kind === "choice") return v;
  if (v.trim() === "") return null;
  const n = Number(v);
  if (!Number.isFinite(n)) return null;
  return kind.startsWith("int") ? (Number.isInteger(n) ? n : null) : n;
}

function parseDraft(it: Item, d: Draft[string]): Val | null {
  if (Array.isArray(d)) {
    const out = d.map((x) => parseOne(it.kind, x));
    return out.some((x) => x === null) ? null : (out as (number | boolean)[]);
  }
  return parseOne(it.kind, d) as Val | null;
}

const same = (a: Val, b: Val | null): boolean => JSON.stringify(a) === JSON.stringify(b);

function outOfRange(it: Item, v: number | boolean | string | null): boolean {
  if (typeof v !== "number") return v === null;
  return (it.lo !== null && v < it.lo) || (it.hi !== null && v > it.hi);
}

async function api(method: string, path: string, body?: unknown): Promise<ApplyRes> {
  try {
    const r = await fetch(`/api/settings${path}`, {
      method, headers: body === undefined ? undefined : { "Content-Type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) return { success: false, message: typeof j.detail === "string" ? j.detail : `HTTP ${r.status}` };
    return j as ApplyRes;
  } catch (e) {
    return { success: false, message: `网关不可达：${(e as Error).message}` };
  }
}

const APPLIED: Record<string, [string, "ok" | "warn" | "info" | "danger"]> = {
  live: ["已生效", "ok"], restart: ["已保存，重启生效", "warn"], failed: ["已保存，在线生效失败", "danger"], saved: ["已保存", "info"],
};

export function SettingsPage({ notify, onChanged }: { notify: (ok: boolean, text: string) => void; onChanged: () => void }) {
  const [data, setData] = useState<SettingsData | null>(null);
  const [err, setErr] = useState("");
  const [draft, setDraft] = useState<Draft>({});
  const [busy, setBusy] = useState("");
  const [applied, setApplied] = useState<Record<string, { applied: string; message?: string }>>({});
  const [snapName, setSnapName] = useState("");
  const [group, setGroup] = useState("teleop");

  const load = useCallback(async () => {
    try {
      const r = await fetch("/api/settings");
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      const d = (await r.json()) as SettingsData;
      setData(d);
      setDraft(Object.fromEntries(d.items.map((it) => [it.key, toDraft(it)])));
      setErr("");
    } catch (e) {
      setErr(String(e));
    }
  }, []);
  useEffect(() => { void load(); }, [load]);

  const byGroup = useMemo(() => {
    const m: Record<string, Item[]> = {};
    for (const it of data?.items ?? []) (m[it.group] ??= []).push(it);
    return m;
  }, [data]);

  if (err) return <div className="placeholder"><b>硬件设置</b><span>读取失败：{err}</span></div>;
  if (!data) return <div className="placeholder"><span>读取中…</span></div>;

  const items = byGroup[group] ?? [];
  const parsed = (it: Item) => parseDraft(it, draft[it.key]);
  const dirty = items.filter((it) => !same(it.value, parsed(it)));
  const invalid = items.filter((it) => {
    const p = parsed(it);
    if (p === null) return true;
    if (Array.isArray(p)) return p.some((x) => outOfRange(it, x as number | boolean));
    return outOfRange(it, p as number | boolean | string);
  });

  const finish = async (res: ApplyRes) => {
    notify(res.success, res.message);
    if (res.results) setApplied((a) => ({ ...a, ...res.results }));
    await load();
    onChanged();
  };
  const save = async () => {
    setBusy("save");
    const changes = Object.fromEntries(dirty.map((it) => [it.key, parsed(it)]));
    await finish(await api("POST", "", { changes }));
    setBusy("");
  };
  const reset = async (keys: string[]) => {
    if (!keys.length) return;
    if (!window.confirm(`恢复 ${keys.length} 项为 sides.yaml 出厂值？`)) return;
    setBusy("reset");
    await finish(await api("POST", "/reset", { keys }));
    setBusy("");
  };
  const snapSave = async () => {
    setBusy("snap");
    const r = await api("POST", "/snapshots", { name: snapName.trim() });
    notify(r.success, r.message);
    if (r.success) setSnapName("");
    await load();
    setBusy("");
  };
  const snapLoad = async (name: string) => {
    if (!window.confirm(`加载快照“${name}”？当前参数会被替换（能在线生效的立即生效，其余重启后生效）。`)) return;
    setBusy(`load:${name}`);
    await finish(await api("POST", `/snapshots/${encodeURIComponent(name)}/load`));
    setBusy("");
  };
  const snapDel = async (name: string) => {
    if (!window.confirm(`删除快照“${name}”？`)) return;
    const r = await api("DELETE", `/snapshots/${encodeURIComponent(name)}`);
    notify(r.success, r.message);
    await load();
  };

  const g = data.groups.find((x) => x.key === group);
  const overriddenHere = items.filter((it) => it.overridden).map((it) => it.key);
  return (
    <div className="settings">
      <nav className="settings-nav">
        {data.groups.filter((x) => byGroup[x.key]?.length).map((x) => {
          const n = (byGroup[x.key] ?? []).filter((it) => it.overridden).length;
          return (
            <button key={x.key} className={`settings-tab ${x.key === group ? "on" : ""}`} onClick={() => setGroup(x.key)}>
              <span>{x.label}</span>{n > 0 && <Badge tone="info" title="与 sides.yaml 出厂值不同的项数">{n}</Badge>}
            </button>
          );
        })}
        <div className="settings-snaps">
          <div className="muted small">参数快照</div>
          <div className="snap-new">
            <input className="txt" value={snapName} placeholder="快照名" onChange={(e) => setSnapName(e.target.value)} />
            <Button size="sm" disabled={!snapName.trim()} busy={busy === "snap"} onClick={snapSave}
              title="把当前所有改动（overrides）存为快照"><Camera size={13} /></Button>
          </div>
          {data.snapshots.length === 0 && <div className="muted small">暂无快照</div>}
          {data.snapshots.map((s) => (
            <div key={s.name} className="snap-row" title={`${new Date(s.mtime * 1000).toLocaleString()} · ${s.keys} 项`}>
              <span className="snap-name">{s.name}</span>
              <Button size="sm" variant="ghost" busy={busy === `load:${s.name}`} onClick={() => snapLoad(s.name)} title="加载">
                <Upload size={13} /></Button>
              <Button size="sm" variant="ghost" onClick={() => snapDel(s.name)} title="删除"><Trash2 size={13} /></Button>
            </div>
          ))}
          <div className="muted small overrides-path" title={data.overrides_file}>
            <Download size={11} /> {data.overrides_enabled ? data.overrides_file.split("/").slice(-2).join("/") : "overrides 已禁用"}
          </div>
        </div>
      </nav>
      <Card title={g?.label ?? group} extra={<>
        {dirty.length > 0 && <Badge tone="warn">{dirty.length} 项未保存</Badge>}
        <Button size="sm" variant="ghost" disabled={!dirty.length}
          onClick={() => setDraft((d) => ({ ...d, ...Object.fromEntries(items.map((it) => [it.key, toDraft(it)])) }))}>放弃改动</Button>
        <Button size="sm" variant="ghost" disabled={!overriddenHere.length} busy={busy === "reset"} onClick={() => reset(overriddenHere)}
          title="本组全部恢复 sides.yaml 出厂值"><RotateCcw size={13} />恢复本组出厂</Button>
        <Button size="sm" variant="primary" disabled={!dirty.length || invalid.length > 0} busy={busy === "save"} onClick={save}
          title={invalid.length ? `有 ${invalid.length} 项不合法` : "保存并应用"}><Save size={13} />保存并应用</Button>
      </>}>
        {g?.help && <div className="muted settings-help">{g.help}</div>}
        <table className="settings-table">
          <tbody>
            {items.map((it) => (
              <Row key={it.key} it={it} d={draft[it.key]} applied={applied[it.key]}
                onChange={(v) => setDraft((dd) => ({ ...dd, [it.key]: v }))} onReset={() => reset([it.key])} />
            ))}
          </tbody>
        </table>
      </Card>
    </div>
  );
}

function Row({ it, d, applied, onChange, onReset }: {
  it: Item; d: Draft[string]; applied?: { applied: string; message?: string };
  onChange: (v: Draft[string]) => void; onReset: () => void;
}) {
  const p = parseDraft(it, d);
  const changed = !same(it.value, p);
  const range = it.lo !== null && it.hi !== null ? `[${it.lo}, ${it.hi}]` : "";
  const field = (v: string | boolean, i: number | null) => {
    const set = (x: string | boolean) => onChange(i === null ? x : (d as (string | boolean)[]).map((y, k) => (k === i ? x : y)));
    if (it.kind === "bool" || it.kind === "bools") {
      return <input type="checkbox" checked={Boolean(v)} onChange={(e) => set(e.target.checked)} />;
    }
    if (it.kind === "choice") {
      return <select className="txt" value={String(v)} onChange={(e) => set(e.target.value)}>
        {it.choices.map((c) => <option key={c} value={c}>{c}</option>)}</select>;
    }
    const one = parseOne(it.kind, v);
    const bad = it.kind === "str" ? String(v).trim() === "" : outOfRange(it, one as number | null);
    return <input className={`num ${it.kind === "str" ? "wide" : ""} ${bad ? "bad" : ""}`} value={String(v)}
      onChange={(e) => set(e.target.value)} title={range ? `范围 ${range} ${it.unit}` : undefined} />;
  };
  const a = applied ? APPLIED[applied.applied] : undefined;
  return (
    <tr className={changed ? "dirty" : ""}>
      <td className="set-label">
        <div>{it.label}{it.unit && <span className="muted unit"> {it.unit}</span>}</div>
        {it.help && <div className="muted small">{it.help}</div>}
      </td>
      <td className="set-value">
        {Array.isArray(d)
          ? <div className="vec">{d.map((v, i) => (
            <label key={i} className="vec-el"><span className="muted">{it.labels[i] ?? i}</span>{field(v, i)}</label>))}</div>
          : field(d, null)}
      </td>
      <td className="set-meta">
        {it.live ? <Badge tone="ok" title="保存后立即生效">在线</Badge>
          : <Badge tone="muted" title={`需重启：${it.restart.join("、")}`}>重启生效</Badge>}
        {it.overridden && <Badge tone="info" title={`出厂值：${JSON.stringify(it.base)}`}>已改</Badge>}
        {a && <Badge tone={a[1]} title={applied?.message}>{a[0]}</Badge>}
        {it.overridden && <Button size="sm" variant="ghost" onClick={onReset} title={`恢复出厂值 ${JSON.stringify(it.base)}`}>
          <RotateCcw size={12} /></Button>}
      </td>
    </tr>
  );
}
