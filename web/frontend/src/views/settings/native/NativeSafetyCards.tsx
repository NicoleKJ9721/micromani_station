/**
 * 安全与力觉 Tab（新平台，B-35 五-E 第 3b 步）：safety_supervisor 状态与操作、两路 HKVL-36A、两只 PGEA 夹爪。
 * 阈值在 sides.yaml（safety_supervisor / 设置页参数）里改，这里只显示；去皮、复位、夹爪初始化等走原生接口。
 */
import { useState } from 'react'
import { fresh, nativeBase, safetyState, type HwSide } from '../../../api/nativeWire'
import { UiButton, UiCard, UiSelect, UiSpace, UiTag, UiText } from '../../../components/ui'
import { useTelemetryStore } from '../../../stores/telemetry'
import { acknowledgeControlSafetyBlockReason } from '../../../utils/controlSafety'
import { forceStatus, gripperStatus, safetyStatus } from '../../../nativeStatus'
import type { ConnectionState } from '../../../types'
import { useNativeAction } from './useNativeAction'

const HW_CN: Record<HwSide, string> = { hw_left: '硬件左臂', hw_right: '硬件右臂' }
const CH = ['Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz']
const tone = (s: ConnectionState): 'success' | 'error' | 'warning' | 'muted' => (s === 'ok' ? 'success' : s === 'error' ? 'error' : s === 'warn' ? 'warning' : 'muted')
type Rec = Record<string, unknown>
const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : null)

export function NativeSafetyCard() {
  const native = useTelemetryStore((state) => state.native)
  const cfg = useTelemetryStore((state) => state.nativeConfig)
  const s = safetyStatus(native)
  const state = native ? safetyState(native) : 0
  const { busy, last, post } = useNativeAction()
  // R-01：急停 / 复位确认走 store，与顶栏急停按钮共用门闩、超时与“请使用实体急停”告警。
  const triggerEmergencyStop = useTelemetryStore((st) => st.triggerEmergencyStop)
  const acknowledgeSafety = useTelemetryStore((st) => st.acknowledgeSafety)
  const ackBlocker = useTelemetryStore(acknowledgeControlSafetyBlockReason)
  const safetyCtl = useTelemetryStore((st) => st.controlSafety)
  const faults = native && fresh(native.safety) && Array.isArray(native.safety.active_faults) ? native.safety.active_faults as string[] : []
  const fw = cfg?.force_warn ?? []
  const fe = cfg?.following_error_limit
  return (
    <UiCard title="安全监督（safety_supervisor）" extra={<UiTag tone={tone(s.state)}>{s.value}</UiTag>}>
      <div className="native-manual">
        <UiText secondary>{s.detail}</UiText>
        {faults.length > 0 && <ul className="native-fault-list">{faults.map((f) => <li key={f}>{f}</li>)}</ul>}
        <UiSpace size={6} wrap>
          <UiButton danger loading={safetyCtl.emergencyPending} onClick={triggerEmergencyStop}>急停</UiButton>
          <UiButton disabled={!(state === 5 || safetyCtl.emergencyRequested) || ackBlocker !== null} loading={safetyCtl.acknowledging}
            title={ackBlocker ?? undefined} onClick={acknowledgeSafety}>复位确认</UiButton>
          <UiButton variant="primary" disabled={state !== 1} loading={busy === 'arm'} onClick={() => post('arm', '使能（两臂）', '/api/safety/arm')}>使能（两臂）</UiButton>
          <UiButton disabled={state !== 2} loading={busy === 'disarm'} onClick={() => post('disarm', '退出使能', '/api/safety/disarm')}>退出使能</UiButton>
        </UiSpace>
        <table className="native-axis-table">
          <tbody>
            <tr><td>力提醒阈值</td><td>{fw.length >= 6 ? `Fx/Fy/Fz ${fw.slice(0, 3).map((v) => (v / 1000).toFixed(2)).join(' / ')} N · Mx/My/Mz ${fw.slice(3).map((v) => (v / 1000).toFixed(3)).join(' / ')} N·m` : '—'}</td></tr>
            <tr><td>跟随误差限值</td><td>{fe ? `${fe.slice(0, 3).map((v) => (v * 1000).toFixed(0)).join(' / ')} µm · ${fe.slice(3).map((v) => v.toFixed(2)).join(' / ')}°` : '未设（编码器当量未标定）'}</td></tr>
            <tr><td>软限位</td><td>见“运动控制”Tab 手动控制表（按语义轴，越限的指令后端拒绝）</td></tr>
          </tbody>
        </table>
        <UiText secondary>阈值在 sides.yaml / 设置页参数中修改；急停锁存后须人工“复位确认”。</UiText>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}

interface ForceStats { n: number; rate_hz: number; span_s?: number; channels: Record<string, { mean: number; std: number; min: number; max: number; p2p: number }> }

export function NativeForceCard({ hw }: { hw: HwSide }) {
  const native = useTelemetryStore((state) => state.native)
  const cfg = useTelemetryStore((state) => state.nativeConfig)
  const st = forceStatus(native, cfg, hw)
  const f = native?.force?.[hw] as Rec | null | undefined
  const values = fresh(f) && Array.isArray(f.values) ? (f.values as unknown[]).map(num) : []
  const [seconds, setSeconds] = useState(5)
  const [stats, setStats] = useState<ForceStats | null>(null)
  const [statsError, setStatsError] = useState('')
  const { busy, last, post } = useNativeAction()
  const loadStats = async () => {
    try {
      const r = await fetch(`${nativeBase}/api/force/${hw}/stats?seconds=${seconds}`)
      if (!r.ok) { setStatsError(`HTTP ${r.status}`); return }
      setStats(await r.json() as ForceStats)
      setStatsError('')
    } catch (e) { setStatsError((e as Error).message) }
  }
  return (
    <UiCard title={`HKVL-36A · ${HW_CN[hw]}`} extra={<UiTag tone={tone(st.state)}>{st.value}</UiTag>}>
      <div className="native-manual">
        <UiText secondary>{st.detail || '—'}</UiText>
        <div className="native-force-grid">
          {CH.map((c, i) => (
            <div key={c}><small>{c}</small><b>{values[i] !== null && values[i] !== undefined ? (values[i]! / 1000).toFixed(i < 3 ? 3 : 4) : '—'}</b><small>{i < 3 ? 'N' : 'N·m'}</small></div>
          ))}
        </div>
        <UiSpace size={6} wrap>
          <UiButton loading={busy === 'tare'} onClick={() => post('tare', `${HW_CN[hw]} 力传感器去皮`, `/api/force/${hw}/tare`)}>去皮</UiButton>
          <UiSelect className="native-window-select" value={seconds} onChange={setSeconds} options={[2, 5, 10, 30].map((v) => ({ value: v, label: `最近 ${v} s` }))} />
          <UiButton onClick={() => void loadStats()}>统计</UiButton>
          <a className="ui-btn ui-btn-default" href={`${nativeBase}/api/force/${hw}/export.csv?seconds=30`} download>导出最近 30 s CSV</a>
        </UiSpace>
        {statsError && <UiText secondary>统计失败：{statsError}</UiText>}
        {stats && (
          <table className="native-axis-table">
            <thead><tr><th>通道</th><th>均值</th><th>标准差</th><th>峰峰值</th></tr></thead>
            <tbody>
              {CH.map((c) => {
                const ch = stats.channels[c]
                return <tr key={c}><td>{c}</td><td>{ch ? ch.mean.toFixed(4) : '—'}</td><td>{ch ? ch.std.toFixed(4) : '—'}</td><td>{ch ? ch.p2p.toFixed(4) : '—'}</td></tr>
              })}
              <tr><td colSpan={4}><small>{stats.n} 个样本 · {stats.rate_hz.toFixed(0)} Hz · 单位 N / N·m</small></td></tr>
            </tbody>
          </table>
        )}
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}

const GRIP_STATE = ['运动中', '到位', '夹住物体', '物体掉落']
const THERMAL = ['正常', '偏高（已降力）', '过热保护']

export function NativeGripperCard({ hw }: { hw: HwSide }) {
  const native = useTelemetryStore((state) => state.native)
  const cfg = useTelemetryStore((state) => state.nativeConfig)
  const g = native?.grippers?.[hw] as Rec | null | undefined
  const st = gripperStatus(native, hw)
  const port = cfg?.arms[hw]?.pgea_port
  const slave = cfg?.arms[hw]?.pgea_slave
  const { busy, last, post } = useNativeAction()
  const gs = num(g?.grip_state)
  const th = num(g?.thermal_state)
  return (
    <UiCard title={`PGEA-2-10 · ${HW_CN[hw]}`} extra={<UiTag tone={tone(st.state)}>{st.value}</UiTag>}>
      <div className="native-manual">
        <UiText secondary>{port ? `${port} · 站号 ${slave ?? '?'}` : ''} {st.detail}</UiText>
        <table className="native-axis-table">
          <tbody>
            <tr><td>初始化 / 使能</td><td>{g?.initialized ? '已初始化' : '未初始化'} · {g?.disable_latched ? '断使能（锁存）' : g?.enabled ? '已使能' : '未使能'}</td></tr>
            <tr><td>夹持状态</td><td>{gs !== null ? GRIP_STATE[gs] ?? '未知（未初始化）' : '—'}</td></tr>
            <tr><td>温度</td><td>{num(g?.temperature_c) !== null ? `${num(g?.temperature_c)!.toFixed(0)} ℃` : '—'} · {th !== null ? THERMAL[th] ?? th : '—'}</td></tr>
            <tr><td>错误</td><td>{String(g?.error_text || '无')}</td></tr>
          </tbody>
        </table>
        <UiSpace size={6} wrap>
          <UiButton loading={busy === 'init'} onClick={() => post('init', `${HW_CN[hw]} 夹爪初始化`, `/api/gripper/${hw}/initialize`)}>初始化</UiButton>
          <UiButton onClick={() => post('en', `${HW_CN[hw]} 夹爪使能`, `/api/gripper/${hw}/enable`)}>使能</UiButton>
          <UiButton onClick={() => post('dis', `${HW_CN[hw]} 夹爪断使能`, `/api/gripper/${hw}/disable`)}>断使能（锁存）</UiButton>
          <UiButton onClick={() => post('clr', `${HW_CN[hw]} 夹爪清错`, `/api/gripper/${hw}/clear_error`)}>清除错误</UiButton>
        </UiSpace>
        <UiText secondary>开合在“运动控制”Tab；断使能为锁存，锁存期间后端丢弃一切夹爪指令，需再点“使能”解除。</UiText>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
