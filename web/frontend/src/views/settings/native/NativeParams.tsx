/**
 * 参数在线修改（新平台 B-31 后端；B-35 五-E 第 3c 步接入旧界面）：sides.yaml 出厂值 + overrides.yaml 网页改动。
 * 一个通用卡片按“组”渲染（遥操作 / 安全 / 六维力 / 手动 / 运动与轴映射 / 滑台驱动 / 夹爪驱动 / 录制），
 * 放在对应的 Tab；能热更新的参数立即生效，其余保存后提示需重启的节点。另有参数快照卡片（保存 / 加载 / 删除）。
 */
import { useCallback, useEffect, useState } from 'react'
import { fetchNativeConfig, nativeBase, nativePost } from '../../../api/nativeWire'
import { UiButton, UiCard, UiInput, UiSpace, UiTag, UiText } from '../../../components/ui'
import { useTelemetryStore } from '../../../stores/telemetry'
import { useNativeAction } from './useNativeAction'

interface SettingItem {
  key: string; group: string; label: string; kind: string; length: number
  lo: number | null; hi: number | null; unit: string; labels: string[]; choices: string[]
  live: boolean; restart: string[]; help: string; value: unknown; base: unknown; overridden: boolean
}
interface SettingsDoc {
  groups: Array<{ key: string; label: string; help: string }>
  items: SettingItem[]
  snapshots: Array<{ name: string; mtime: number; keys: number }>
  overrides_file: string; overrides_enabled: boolean
}

// 同一页面上的多张参数卡片共用一次读取；保存后广播刷新。
let cache: Promise<SettingsDoc> | null = null
const listeners = new Set<() => void>()
function loadSettings(force = false): Promise<SettingsDoc> {
  if (!cache || force) {
    cache = fetch(`${nativeBase}/api/settings`).then(async (r) => {
      if (!r.ok) throw new Error(`HTTP ${r.status}`)
      const d = await r.json() as Partial<SettingsDoc>
      if (!Array.isArray(d.groups) || !Array.isArray(d.items)) throw new Error('参数格式不对')
      return { snapshots: [], overrides_file: '', overrides_enabled: true, ...d } as SettingsDoc
    })
    cache.catch(() => { cache = null })
  }
  return cache
}
function refreshSettings() {
  void loadSettings(true).then(() => listeners.forEach((fn) => fn()), () => listeners.forEach((fn) => fn()))
  // U-02：力警告阈值、跟随误差上限、手动限值等由 /api/config 下发给各页面，改完要同步刷新，不用 F5
  void fetchNativeConfig().then((cfg) => {
    // 形状不对（网关异常 / 版本不符）就保留旧配置，避免页面读到半个配置
    if (cfg && typeof cfg === 'object' && cfg.arms && cfg.operator_to_hw && Array.isArray(cfg.force_warn)) {
      useTelemetryStore.setState({ nativeConfig: cfg })
    }
  }, () => {})
}
function useSettings() {
  const [doc, setDoc] = useState<SettingsDoc | null>(null)
  const [error, setError] = useState('')
  const pull = useCallback(() => {
    loadSettings().then((d) => { setDoc(d); setError('') }, (e: Error) => setError(e.message))
  }, [])
  useEffect(() => {
    pull()
    listeners.add(pull)
    return () => { listeners.delete(pull) }
  }, [pull])
  return { doc, error }
}

const fmt = (v: unknown) => (Array.isArray(v) ? v.map((x) => String(x)).join(', ') : v === null || v === undefined ? '' : String(v))

/** 文本 → 参数值（向量用逗号分隔）；解析失败返回 undefined。 */
function parseSetting(item: SettingItem, text: string): unknown {
  const one = (t: string): unknown => {
    const s = t.trim()
    if (item.kind.startsWith('bool')) return s === 'true' || s === '1' || s === '是' ? true : s === 'false' || s === '0' || s === '否' ? false : undefined
    if (item.kind.startsWith('float') || item.kind.startsWith('int')) {
      const n = Number(s)
      if (s === '' || !Number.isFinite(n)) return undefined
      return item.kind.startsWith('int') ? Math.trunc(n) : n
    }
    return s
  }
  if (item.length > 0 || item.kind.endsWith('s')) {
    const parts = text.split(/[,，\s]+/).filter(Boolean).map(one)
    if (parts.some((p) => p === undefined) || (item.length > 0 && parts.length !== item.length)) return undefined
    return parts
  }
  return one(text)
}

export function NativeParamsCard({ group, title }: { group: string; title?: string }) {
  const { doc, error } = useSettings()
  const [edits, setEdits] = useState<Record<string, string>>({})
  const { busy, last, run } = useNativeAction()
  const meta = doc?.groups.find((g) => g.key === group)
  const items = (doc?.items ?? []).filter((it) => it.group === group)
  const pending = Object.entries(edits).filter(([k, v]) => items.some((it) => it.key === k) && v.trim() !== '')
  const parsed = pending.map(([k, v]) => [k, parseSetting(items.find((it) => it.key === k)!, v)] as const)
  const invalid = parsed.filter(([, v]) => v === undefined).map(([k]) => k)

  const save = () => run('save', `修改参数（${meta?.label ?? group}）`, async () => {
    const r = await nativePost('/api/settings', { changes: Object.fromEntries(parsed) })
    if (r.success) { setEdits({}); refreshSettings() }
    return r
  })
  const reset = (keys: string[]) => run('reset', `恢复出厂值（${meta?.label ?? group}）`, async () => {
    const r = await nativePost('/api/settings/reset', { keys })
    if (r.success) refreshSettings()
    return r
  })
  const overridden = items.filter((it) => it.overridden).map((it) => it.key)

  return (
    <UiCard title={title ?? `参数 · ${meta?.label ?? group}`} extra={overridden.length ? <UiTag tone="processing">已改 {overridden.length} 项</UiTag> : null}>
      <div className="native-manual">
        {meta?.help && <UiText secondary>{meta.help}</UiText>}
        {error && <UiText secondary>读取参数失败：{error}</UiText>}
        <table className="native-axis-table native-param-table">
          <thead><tr><th>参数</th><th>当前值</th><th>新值</th><th>单位</th><th>生效</th></tr></thead>
          <tbody>
            {items.map((it) => (
              <tr key={it.key} title={`${it.key}${it.help ? `\n${it.help}` : ''}${it.lo !== null || it.hi !== null ? `\n范围 ${it.lo ?? '−∞'} ~ ${it.hi ?? '∞'}` : ''}`}>
                <td>{it.label}{it.overridden && <small className="native-overridden">（出厂 {fmt(it.base)}）</small>}</td>
                <td><small>{it.labels.length ? it.labels.map((l, i) => `${l} ${fmt((it.value as unknown[] | null)?.[i])}`).join(' · ') : fmt(it.value)}</small></td>
                <td>
                  {it.kind === 'bool' || (it.kind === 'choice' && it.choices.length > 0) ? (
                    // U-05：开关 / 枚举用下拉选择，不再手填文本；空 = 不改
                    <select className="native-param-input wide" aria-label={it.label} value={edits[it.key] ?? ''}
                      onChange={(e) => setEdits({ ...edits, [it.key]: e.target.value })}>
                      <option value="">（不改）</option>
                      {(it.kind === 'bool' ? [['true', '是'], ['false', '否']] : it.choices.map((c) => [c, c])).map(([v, l]) => (
                        <option key={v} value={v}>{l}</option>
                      ))}
                    </select>
                  ) : (
                    <input className={`native-param-input wide ${invalid.includes(it.key) ? 'invalid' : ''}`} aria-label={it.label}
                      placeholder={fmt(it.value)}
                      value={edits[it.key] ?? ''} onChange={(e) => setEdits({ ...edits, [it.key]: e.target.value })} />
                  )}
                </td>
                <td><small>{it.unit}</small></td>
                <td><small>{it.live ? '立即' : it.restart.length ? `重启 ${it.restart.join('、')}` : '重启'}</small></td>
              </tr>
            ))}
          </tbody>
        </table>
        <UiSpace size={6} wrap>
          <UiButton variant="primary" disabled={pending.length === 0 || invalid.length > 0} loading={busy === 'save'} onClick={() => void save()}>
            {pending.length ? `保存 ${pending.length} 项` : '保存'}
          </UiButton>
          <UiButton disabled={pending.length === 0} onClick={() => setEdits({})}>放弃修改</UiButton>
          <UiButton disabled={overridden.length === 0} loading={busy === 'reset'} onClick={() => {
            const names = overridden.map((k) => items.find((it) => it.key === k)?.label ?? k).join('、')
            if (window.confirm(`把 ${overridden.length} 项恢复为出厂值？\n${names}`)) void reset(overridden)
          }}>本组恢复出厂值</UiButton>
          {invalid.length > 0 && <UiText secondary>格式不对：{invalid.map((k) => items.find((it) => it.key === k)?.label).join('、')}（向量用逗号分隔）</UiText>}
        </UiSpace>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}

export function NativeSnapshotsCard() {
  const { doc, error } = useSettings()
  const [name, setName] = useState('')
  const { busy, last, run } = useNativeAction()
  const act = (key: string, label: string, call: () => Promise<{ success: boolean; message: string }>) =>
    run(key, label, async () => { const r = await call(); refreshSettings(); return r })
  const remove = (n: string) => act(`del-${n}`, `删除参数快照 ${n}`, async () => {
    const r = await fetch(`${nativeBase}/api/settings/snapshots/${encodeURIComponent(n)}`, { method: 'DELETE' })
    const b = await r.json().catch(() => ({})) as { success?: boolean; message?: string }
    return { success: r.ok && b.success !== false, message: b.message ?? `HTTP ${r.status}` }
  })
  return (
    <UiCard title="参数快照" extra={doc ? <UiText secondary>{doc.overrides_file}</UiText> : null}>
      <div className="native-manual">
        {error && <UiText secondary>读取失败：{error}</UiText>}
        {doc && !doc.overrides_enabled && <UiText secondary>overrides 未启用：网页改动不会保存。</UiText>}
        <UiSpace size={6} wrap>
          <UiInput className="native-name-input" placeholder="快照名，如 插装任务-细调" value={name} onChange={(e) => setName(e.target.value)} />
          <UiButton disabled={!name.trim()} loading={busy === 'save'}
            onClick={() => void act('save', `保存参数快照 ${name.trim()}`, () => nativePost('/api/settings/snapshots', { name: name.trim() }))}>保存当前参数为快照</UiButton>
        </UiSpace>
        <table className="native-axis-table">
          <thead><tr><th>名称</th><th>参数数</th><th>保存时间</th><th>操作</th></tr></thead>
          <tbody>
            {(doc?.snapshots ?? []).map((s) => (
              <tr key={s.name}>
                <td>{s.name}</td><td>{s.keys}</td><td><small>{new Date(s.mtime * 1000).toLocaleString('zh-CN')}</small></td>
                <td>
                  <UiSpace size={4}>
                    <UiButton onClick={() => { if (window.confirm(`加载快照“${s.name}”？会覆盖当前参数。`)) void act(`load-${s.name}`, `加载参数快照 ${s.name}`, () => nativePost(`/api/settings/snapshots/${encodeURIComponent(s.name)}/load`)) }}>加载</UiButton>
                    <UiButton variant="text" onClick={() => { if (window.confirm(`删除快照“${s.name}”？`)) void remove(s.name) }}>删除</UiButton>
                  </UiSpace>
                </td>
              </tr>
            ))}
            {doc && doc.snapshots.length === 0 && <tr><td colSpan={4}><UiText secondary>还没有快照</UiText></td></tr>}
          </tbody>
        </table>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
