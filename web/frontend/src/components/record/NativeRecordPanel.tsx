/**
 * 录制控制（新平台，B-35 五-E 第 4b 步）：替换旧平台的会话 / 复位倒计时 / 预检 / 质检弹窗流程。
 * 流程跟随 safety_supervisor：就绪 →（使能）→ 已使能 →（开始遥操作）→ 遥操作中 →（开始录制）→ 录制中 →（停止录制）→
 * 录制节点 PENDING →（保存 / 丢弃）→ 回到遥操作中，可接着录下一条。数据集由录制节点切换（不存在则新建）。
 * 主按钮带 data-record-action，录制页的键盘快捷键（空格 / → 推进、← 丢弃、Esc 结束遥操作）直接点它们。
 */
import { useEffect, useState } from 'react'
import { fresh, nativePost, safetyState } from '../../api/nativeWire'
import { SAFETY_CN } from '../../nativeStatus'
import { useTelemetryStore } from '../../stores/telemetry'
import { useNativeAction } from '../../views/settings/native/useNativeAction'
import { UiButton, UiCard, UiInput, UiSpace, UiTag, UiText } from '../ui'
import { acknowledgeControlSafetyBlockReason } from '../../utils/controlSafety'

type Rec = Record<string, unknown>
const REC_CN: Record<string, string> = { IDLE: '空闲', RECORDING: '录制中', PENDING: '待保存', ERROR: '错误' }
const TARGET_FPS = 30
const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : 0)

interface Step { key: string; label: string; path: string; tone?: 'primary' | 'danger' }

/** 当前状态下“推进”按钮做什么。 */
function nextStep(state: number, recState: string, writerReady: boolean): (Step & { disabled?: string }) | null {
  if (recState === 'PENDING') return { key: 'save', label: '保存本条', path: '/api/recorder/save', tone: 'primary' }
  switch (state) {
    case 1: return { key: 'arm', label: '使能（两臂）', path: '/api/safety/arm', tone: 'primary' }
    case 2: return { key: 'teleop', label: '开始遥操作', path: '/api/safety/start_teleop', tone: 'primary' }
    case 3: return { key: 'record', label: '开始录制', path: '/api/safety/start_recording', tone: 'primary',
      disabled: writerReady ? undefined : '先设定数据集（录制节点未打开数据集）' }
    case 4: return { key: 'stop', label: '停止录制', path: '/api/safety/stop_recording', tone: 'danger' }
    case 5: return { key: 'ack', label: '复位确认', path: '/api/safety/ack' }
    default: return null
  }
}

export default function NativeRecordPanel() {
  const native = useTelemetryStore((s) => s.native)
  const { busy, last, run, post } = useNativeAction()
  // R-01：急停 / 复位确认走 store（与顶栏共用门闩），不直接调接口
  const triggerEmergencyStop = useTelemetryStore((s) => s.triggerEmergencyStop)
  const acknowledgeSafety = useTelemetryStore((s) => s.acknowledgeSafety)
  const ackBlocker = useTelemetryStore(acknowledgeControlSafetyBlockReason)
  const ackBusy = useTelemetryStore((s) => s.controlSafety.acknowledging)
  const r = (fresh(native?.recorder) ? native!.recorder : null) as Rec | null
  const state = native ? safetyState(native) : 0
  const recState = String(r?.state_name ?? '')
  const writerReady = Boolean(r?.writer_ready)
  const [name, setName] = useState('')
  const [task, setTask] = useState('')
  const [touched, setTouched] = useState(false)
  const curName = String(r?.dataset ?? '')
  const curTask = String(r?.task ?? '')
  useEffect(() => {                                    // 未编辑时跟随录制节点当前的数据集 / 任务
    if (touched) return
    const t = window.setTimeout(() => { setName(curName); setTask(curTask) }, 0)
    return () => window.clearTimeout(t)
  }, [curName, curTask, touched])

  const step = nextStep(state, recState, writerReady)
  const frames = num(r?.frames)
  const elapsed = num(r?.elapsed_s)
  const fps = num(r?.measured_fps)
  const align = num(r?.alignment_exceptions)
  const alarm = num(r?.force_alarm_frames)
  const alignRatio = frames > 0 ? align / frames : 0
  const warn: string[] = []
  if (frames > 30 && fps > 0 && fps < TARGET_FPS * 0.9) warn.push(`实测帧率 ${fps.toFixed(1)} 低于 ${TARGET_FPS} 的 90%`)
  if (alignRatio > 0.2) warn.push(`对齐异常 ${(alignRatio * 100).toFixed(0)}%（> 20% 时数据集“清洗”会标为无效）`)
  if (alarm > 0) warn.push(`${alarm} 帧力超提醒阈值`)
  const canSwitch = recState !== 'RECORDING' && recState !== 'PENDING' && state !== 4
  const changed = name.trim() !== curName || task.trim() !== curTask

  const setDataset = () => run('dataset', `切换数据集 ${name.trim()}`, async () => {
    const res = await nativePost('/api/recorder/dataset', { name: name.trim(), task: task.trim() })
    if (res.success) setTouched(false)
    return res
  })

  return (
    <UiCard title="录制控制" extra={
      <UiSpace size={4}>
        <UiTag tone={state === 5 ? 'error' : state >= 3 ? 'processing' : 'muted'}>{SAFETY_CN[state] ?? '—'}</UiTag>
        <UiTag tone={recState === 'RECORDING' ? 'processing' : recState === 'PENDING' ? 'warning' : recState === 'ERROR' ? 'error' : 'muted'}>
          录制节点 {REC_CN[recState] ?? (r ? recState : '无数据')}
        </UiTag>
      </UiSpace>
    }>
      <div className="native-manual native-record">
        <div className="native-subsection">
          <strong>数据集</strong>
          <UiSpace size={6} wrap>
            <UiInput aria-label="数据集名" placeholder="数据集名（字母、数字、_ -）" value={name} style={{ width: 200 }} disabled={!canSwitch}
              onChange={(e) => { setTouched(true); setName(e.target.value) }} />
            <UiInput aria-label="任务描述" placeholder="任务描述（写入每条 episode 的 task）" value={task} style={{ width: 320 }} disabled={!canSwitch}
              onChange={(e) => { setTouched(true); setTask(e.target.value) }} />
            <UiButton disabled={!canSwitch || !name.trim() || !changed} loading={busy === 'dataset'} onClick={() => void setDataset()}>切换 / 新建数据集</UiButton>
          </UiSpace>
          <UiText secondary>
            {r ? `${writerReady ? '已打开' : '未打开'} ${curName || '（无）'} · 已存 ${num(r.saved_episodes)} 条 / ${num(r.total_frames)} 帧${r.dataset_root ? ` · ${String(r.dataset_root)}` : ''}` : '录制节点无数据'}
          </UiText>
        </div>

        <div className="native-record-flow" aria-label="录制流程">
          {['就绪', '已使能', '遥操作中', '录制中', '待保存'].map((label, i) => {
            const at = recState === 'PENDING' ? 4 : Math.min(Math.max(state - 1, 0), 3)
            return <span key={label} className={i === at ? 'active' : i < at ? 'done' : ''}>{label}</span>
          })}
        </div>

        <UiSpace size={6} wrap>
          {step && (
            <span title={step.disabled}>
              <UiButton variant={step.tone === 'primary' ? 'primary' : undefined} danger={step.tone === 'danger'} data-record-action="advance"
                disabled={Boolean(step.disabled) || (step.key === 'ack' && ackBlocker !== null)} title={step.key === 'ack' ? ackBlocker ?? undefined : undefined}
                loading={busy === step.key || (step.key === 'ack' && ackBusy)}
                onClick={() => (step.key === 'ack' ? acknowledgeSafety() : post(step.key, step.label, step.path))}>
                {step.label}
              </UiButton>
            </span>
          )}
          <UiButton data-record-action="discard" disabled={recState !== 'PENDING'} loading={busy === 'discard'}
            onClick={() => { if (window.confirm('丢弃刚录的这一条？')) post('discard', '丢弃本条', '/api/recorder/discard') }}>丢弃本条</UiButton>
          <UiButton data-record-action="finish" disabled={state !== 3 || recState === 'PENDING'} loading={busy === 'finish'}
            onClick={() => post('finish', '结束遥操作', '/api/safety/stop_teleop')}>结束遥操作</UiButton>
          <UiButton danger onClick={triggerEmergencyStop}>急停</UiButton>
        </UiSpace>
        {step?.disabled && <UiText secondary>{step.disabled}</UiText>}

        <div className="native-force-grid native-record-stats">
          <div><small>帧数</small><b>{recState === 'IDLE' ? '—' : frames}</b><small>当前条</small></div>
          <div><small>时长</small><b>{recState === 'IDLE' ? '—' : elapsed.toFixed(1)}</b><small>s</small></div>
          <div><small>实测帧率</small><b>{recState === 'IDLE' ? '—' : fps.toFixed(1)}</b><small>目标 {TARGET_FPS}</small></div>
          <div><small>对齐异常</small><b>{recState === 'IDLE' ? '—' : align}</b><small>{frames ? `${(alignRatio * 100).toFixed(1)}%` : ''}</small></div>
          <div><small>力超阈帧</small><b>{recState === 'IDLE' ? '—' : alarm}</b><small>帧</small></div>
        </div>
        {warn.length > 0 && <ul className="native-fault-list">{warn.map((w) => <li key={w}>{w}</li>)}</ul>}
        {r?.message ? <UiText secondary>录制节点：{String(r.message)}</UiText> : null}
        <UiText secondary>快捷键：空格 / → 推进（使能 → 遥操作 → 录制 → 停止 → 保存），← 丢弃，Esc 结束遥操作。档位、离合、旋转在 PICO 手柄上操作。</UiText>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
