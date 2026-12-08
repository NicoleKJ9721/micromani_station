/**
 * 动作记忆与回放（新平台新增，B-31 后端；B-35 五-E 第 3 步接入旧界面）：记录网页下发成功的手动动作，
 * 按顺序回放（每步等到位再走下一步）。只在“已使能（ARMED）”回放；暂停 = 当前步做完后停住。
 */
import { useCallback, useEffect, useState } from 'react'
import { nativeBase } from '../../../api/nativeWire'
import { UiButton, UiCard, UiInput, UiSpace, UiTag, UiText } from '../../../components/ui'
import { useNativeAction } from './useNativeAction'

interface MemoryItem { id: number; name: string; created: number; steps: number; arms: string[] }
interface ReplayInfo { id: number; name: string; index: number; total: number; state: string; message: string }
interface MemoryList { memories: MemoryItem[]; recording: { name: string; steps: number } | null; replay: ReplayInfo | null }

const ARM_CN: Record<string, string> = { hw_left: '左臂', hw_right: '右臂' }

export function NativeMemoryCard() {
  const [data, setData] = useState<MemoryList | null>(null)
  const [error, setError] = useState('')
  const [name, setName] = useState('')
  const { busy, last, post, run } = useNativeAction()

  const refresh = useCallback(async () => {
    try {
      const r = await fetch(`${nativeBase}/api/memory`)
      if (!r.ok) { setError(`读取失败：HTTP ${r.status}`); return }
      setData(await r.json() as MemoryList)
      setError('')
    } catch (e) {
      setError(`网关不可达：${(e as Error).message}`)
    }
  }, [])
  useEffect(() => {
    const first = window.setTimeout(() => { void refresh() }, 0)
    const timer = window.setInterval(() => { void refresh() }, 1000)
    return () => { window.clearTimeout(first); window.clearInterval(timer) }
  }, [refresh])

  const act = async (key: string, label: string, path: string, body?: unknown) => {
    await post(key, label, path, body)
    void refresh()
  }
  const remove = async (m: MemoryItem) => {
    if (!window.confirm(`删除动作记忆“${m.name}”？`)) return
    await run(`del-${m.id}`, '删除动作记忆', async () => {
      const r = await fetch(`${nativeBase}/api/memory/${m.id}`, { method: 'DELETE' })
      const body = await r.json().catch(() => ({})) as { success?: boolean; message?: string }
      return { success: r.ok && body.success !== false, message: body.message ?? `HTTP ${r.status}` }
    })
    void refresh()
  }
  const rec = data?.recording
  const replay = data?.replay

  return (
    <UiCard title="动作记忆" extra={rec ? <UiTag tone="error">记录中 · {rec.steps} 步</UiTag> : replay && ['running', 'paused'].includes(replay.state)
      ? <UiTag tone="processing">回放 {replay.index + 1}/{replay.total}</UiTag> : null}>
      <div className="native-manual">
        {error && <UiText secondary>{error}</UiText>}
        {rec ? (
          <UiSpace size={6} wrap>
            <UiText>正在记录“{rec.name}”：在上面的手动控制里点动 / 定位 / 开合夹爪，成功的动作会记下来。</UiText>
            <UiButton variant="primary" loading={busy === 'stop-save'} onClick={() => act('stop-save', '结束并保存', '/api/memory/record/stop', { save: true })}>结束并保存</UiButton>
            <UiButton onClick={() => act('stop-drop', '放弃记录', '/api/memory/record/stop', { save: false })}>放弃</UiButton>
          </UiSpace>
        ) : (
          <UiSpace size={6} wrap>
            <UiInput className="native-name-input" placeholder="动作名称，如“对准插孔”" value={name} onChange={(e) => setName(e.target.value)} />
            <UiButton disabled={!name.trim()} loading={busy === 'start'} onClick={() => act('start', '开始记录动作', '/api/memory/record/start', { name: name.trim() })}>开始记录</UiButton>
          </UiSpace>
        )}
        {replay && (
          <UiText secondary>回放“{replay.name}”：{replay.state} · 第 {Math.min(replay.index + 1, replay.total)}/{replay.total} 步 {replay.message}</UiText>
        )}
        <table className="native-axis-table">
          <thead><tr><th>名称</th><th>步数</th><th>涉及</th><th>操作</th></tr></thead>
          <tbody>
            {(data?.memories ?? []).map((m) => {
              const mine = replay && replay.id === m.id && ['running', 'paused'].includes(replay.state)
              return (
                <tr key={m.id}>
                  <td>{m.name}</td>
                  <td>{m.steps}</td>
                  <td>{m.arms.map((a) => ARM_CN[a] ?? a).join('、')}</td>
                  <td>
                    <UiSpace size={4} wrap>
                      {!mine && <UiButton disabled={Boolean(rec) || Boolean(replay && ['running', 'paused'].includes(replay.state))}
                        onClick={() => act(`replay-${m.id}`, `回放“${m.name}”`, `/api/memory/${m.id}/replay`)}>回放</UiButton>}
                      {mine && replay?.state === 'running' && <UiButton onClick={() => act('pause', '暂停回放', `/api/memory/${m.id}/pause`)}>暂停</UiButton>}
                      {mine && replay?.state === 'paused' && <UiButton onClick={() => act('resume', '继续回放', `/api/memory/${m.id}/resume`)}>继续</UiButton>}
                      {mine && <UiButton danger onClick={() => act('rstop', '停止回放', `/api/memory/${m.id}/stop`)}>停止</UiButton>}
                      {!mine && <UiButton variant="text" onClick={() => remove(m)}>删除</UiButton>}
                    </UiSpace>
                  </td>
                </tr>
              )
            })}
            {data && data.memories.length === 0 && <tr><td colSpan={4}><UiText secondary>还没有动作记忆</UiText></td></tr>}
          </tbody>
        </table>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
