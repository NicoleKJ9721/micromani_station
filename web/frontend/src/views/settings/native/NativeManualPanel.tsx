/**
 * 手动控制（新平台，B-35 五-E 第 3 步）：点动、绝对定位、回零、停止、工作原点、夹爪——全部调原生接口，
 * 门控（只在 ARMED、越软限位拒绝、急停锁存）在后端。位置显示语义轴：平移 µm、转角 °（与总览一致）。
 */
import { useEffect, useState } from 'react'
import { nativeBase, safetyState, type HwSide } from '../../../api/nativeWire'
import { UiButton, UiCard, UiNumber, UiSegmented, UiSelect, UiSpace, UiTag, UiText } from '../../../components/ui'
import { numberArrayEqual, useFrameField } from '../../../stores/frameSelectors'
import { useTelemetryStore } from '../../../stores/telemetry'
import { SAFETY_CN, gripperStatus } from '../../../nativeStatus'
import { useNativeAction } from './useNativeAction'

const AXES = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw']
const STEP_UM = [1, 5, 10, 50, 100, 500]
const STEP_DEG = [0.01, 0.05, 0.1, 0.5, 1, 5]
const SPEED = { fine: 0.25, medium: 1, coarse: 3 } as const
type SpeedMode = keyof typeof SPEED

/** R-05：超过该距离的绝对定位 / 回工作原点先弹确认（平移 1 mm，转角 5°）。 */
const LARGE_MOVE = [1000, 1000, 1000, 5, 5, 5]

const ui = (i: number, v: number) => (i < 3 ? `${v.toFixed(1)} µm` : `${v.toFixed(3)}°`)
const toNative = (i: number, v: number) => (i < 3 ? v / 1000 : v)        // 界面 µm → 原生 mm
const fromNative = (i: number, v: number) => (i < 3 ? v * 1000 : v)

interface OriginEntry { current: number[] | null; previous: number[] | null; t: number | null }

export function NativeManualPanel() {
  const native = useTelemetryStore((state) => state.native)
  const cfg = useTelemetryStore((state) => state.nativeConfig)
  const joints = useFrameField((frame) => frame.jointPositions, numberArrayEqual)
  const [operatorSide, setOperatorSide] = useState<'left' | 'right'>('left')
  const hw: HwSide = (cfg?.operator_to_hw?.[operatorSide] ?? (operatorSide === 'left' ? 'hw_right' : 'hw_left')) as HwSide
  const arm = cfg?.arms[hw]
  const offset = hw === 'hw_left' ? 0 : 6
  const [stepUm, setStepUm] = useState(10)
  const [stepDeg, setStepDeg] = useState(0.1)
  const [speedMode, setSpeedMode] = useState<SpeedMode>('medium')
  const [targets, setTargets] = useState<Record<number, number | null>>({})
  const [homeMask, setHomeMask] = useState(0)
  const [originScale, setOriginScale] = useState(0.5)
  const [origins, setOrigins] = useState<Record<string, OriginEntry>>({})
  const [gripTarget, setGripTarget] = useState<number | null>(5)
  const [gripForce, setGripForce] = useState<number | null>(20)
  const { busy, last, post } = useNativeAction()
  const state = native ? safetyState(native) : 0
  const armed = state === 2
  const grip = gripperStatus(native, hw)

  const refreshOrigins = async () => {
    try {
      const r = await fetch(`${nativeBase}/api/origin`)
      if (r.ok) setOrigins(await r.json() as Record<string, OriginEntry>)
    } catch { /* 网关不可达时保留上次 */ }
  }
  useEffect(() => {                                                  // 换侧后重读；放到下一拍，避免在 effect 里同步 setState
    const timer = window.setTimeout(() => { void refreshOrigins() }, 0)
    return () => window.clearTimeout(timer)
  }, [hw])

  const speedFor = (i: number) => {
    const m = cfg?.manual
    if (!m || speedMode === 'medium') return 0                       // 0 = 后端默认点动速度
    return Math.min(m.default_speed[i] * SPEED[speedMode], m.max_speed[i])
  }
  const jog = (i: number, dir: 1 | -1) => post(`jog-${i}`, `${AXES[i]} 点动`, `/api/manual/${hw}/jog`,
    { axis: i, delta: dir * toNative(i, i < 3 ? stepUm : stepDeg), speed: speedFor(i) })
  const limits = (i: number): [number, number] | null => (arm ? [fromNative(i, arm.soft_min[i]), fromNative(i, arm.soft_max[i])] : null)
  const outOfLimit = (i: number) => {
    const t = targets[i]
    const lim = limits(i)
    return t != null && (!Number.isFinite(t) || (lim !== null && (t < lim[0] || t > lim[1])))
  }
  // R-05：换侧时清空目标与回零勾选，避免把左臂的目标发到右臂
  const changeSide = (side: 'left' | 'right') => {
    setOperatorSide(side)
    setTargets({})
    setHomeMask(0)
  }
  const goto = (i: number) => {
    const t = targets[i]
    if (t === null || t === undefined || outOfLimit(i)) return
    const dist = Math.abs(t - (joints[offset + i] ?? 0))
    if (dist > LARGE_MOVE[i] && !window.confirm(`${AXES[i]} 将移动 ${ui(i, dist)}（超过 ${ui(i, LARGE_MOVE[i])}），确认执行？`)) return
    void post(`goto-${i}`, `${AXES[i]} 绝对定位`, `/api/manual/${hw}/goto`, { axis: i, target: toNative(i, t), speed: speedFor(i) })
  }
  const origin = origins[hw]

  return (
    <UiCard
      title="手动控制"
      extra={(
        <UiSpace size={6} wrap>
          <UiTag tone={state === 5 ? 'error' : armed ? 'success' : 'muted'}>{SAFETY_CN[state] ?? '未知'}</UiTag>
          {armed
            ? <UiButton loading={busy === 'disarm'} onClick={() => post('disarm', '退出使能', '/api/safety/disarm')}>退出使能</UiButton>
            : <UiButton variant="primary" disabled={state !== 1} loading={busy === 'arm'}
                onClick={() => post('arm', '使能（两臂）', '/api/safety/arm')}>使能（两臂）</UiButton>}
        </UiSpace>
      )}
    >
      <div className="native-manual">
        <UiSpace size={10} wrap>
          <UiSegmented value={operatorSide} onChange={changeSide}
            options={[{ label: '操作者左手', value: 'left' }, { label: '操作者右手', value: 'right' }]} />
          <UiText secondary>对应 {hw === 'hw_left' ? '硬件左臂' : '硬件右臂'} · MC600 {arm?.mc600_port ?? ''}</UiText>
          <UiSegmented value={speedMode} onChange={setSpeedMode}
            options={[{ label: '细', value: 'fine' }, { label: '中', value: 'medium' }, { label: '粗', value: 'coarse' }]} />
          <UiSelect className="manual-step-select" value={stepUm} onChange={setStepUm}
            options={STEP_UM.map((v) => ({ value: v, label: `平移 ${v} µm` }))} />
          <UiSelect className="manual-step-select" value={stepDeg} onChange={setStepDeg}
            options={STEP_DEG.map((v) => ({ value: v, label: `转角 ${v}°` }))} />
          <UiButton danger loading={busy === 'stop'} onClick={() => post('stop', '停止滑台', `/api/arm/${hw}/stop`)}>停止滑台</UiButton>
        </UiSpace>
        {!armed && <UiText secondary>点动 / 定位 / 回零 / 回原点只在“已使能”状态执行（后端门控）。</UiText>}

        <table className="native-axis-table">
          <thead>
            <tr><th>轴</th><th>当前</th><th>软限位</th><th>点动</th><th>绝对定位</th><th>回零</th></tr>
          </thead>
          <tbody>
            {AXES.map((name, i) => {
              const enabled = arm?.enabled_axes?.[i] !== false
              const lo = arm ? fromNative(i, arm.soft_min[i]) : null
              const hi = arm ? fromNative(i, arm.soft_max[i]) : null
              return (
                <tr key={name} className={enabled ? '' : 'native-axis-disabled'}>
                  <td><b>{name}</b></td>
                  <td>{ui(i, joints[offset + i] ?? 0)}</td>
                  <td><small>{lo !== null && hi !== null ? `${ui(i, lo)} ~ ${ui(i, hi)}` : '—'}</small></td>
                  <td>
                    <UiSpace size={4}>
                      <UiButton disabled={!enabled || !armed} loading={busy === `jog-${i}`} onClick={() => jog(i, -1)}>−</UiButton>
                      <UiButton disabled={!enabled || !armed} onClick={() => jog(i, 1)}>＋</UiButton>
                    </UiSpace>
                  </td>
                  <td>
                    <UiSpace size={4}>
                      <UiNumber className="manual-target-input" aria-label={`${name} 目标`} value={targets[i] ?? null} step={i < 3 ? 1 : 0.01}
                        invalid={outOfLimit(i)} title={outOfLimit(i) ? '超出软限位' : undefined}
                        onChange={(v) => setTargets({ ...targets, [i]: v })} />
                      <UiButton disabled={!enabled || !armed || targets[i] == null || outOfLimit(i)} loading={busy === `goto-${i}`} onClick={() => goto(i)}>定位</UiButton>
                    </UiSpace>
                  </td>
                  <td>
                    <input type="checkbox" aria-label={`${name} 回零`} disabled={!enabled}
                      checked={Boolean(homeMask & (1 << i))} onChange={(e) => setHomeMask(e.target.checked ? homeMask | (1 << i) : homeMask & ~(1 << i))} />
                  </td>
                </tr>
              )
            })}
          </tbody>
        </table>
        <UiSpace size={8} wrap>
          <UiButton disabled={!armed || homeMask === 0} loading={busy === 'home'}
            onClick={() => {
              const names = AXES.filter((_, i) => homeMask & (1 << i)).join('、')
              if (window.confirm(`${hw === 'hw_left' ? '硬件左臂' : '硬件右臂'} ${names} 机械回零？会找原点开关，可能走较长距离。`))
                void post('home', '机械回零', `/api/manual/${hw}/home`, { axes: homeMask })
            }}>
            选中轴机械回零
          </UiButton>
          <UiText secondary>机械回零会找原点开关，可能走较长距离；日常回位用下面的“回工作原点”。</UiText>
        </UiSpace>

        <div className="native-manual-bottom-grid">
          <div className="native-subsection">
            <UiText strong>工作原点</UiText>
            <UiText secondary>
              当前：{origin?.current ? origin.current.map((v, i) => ui(i, fromNative(i, v))).join(' · ') : '未记录'}
              {origin?.previous ? '（可恢复上一个）' : ''}
            </UiText>
            <UiSpace size={8} wrap>
              <UiButton loading={busy === 'o-record'} onClick={async () => { await post('o-record', '记录工作原点', `/api/origin/${hw}/record`); void refreshOrigins() }}>记录当前位置</UiButton>
              <UiSelect className="manual-speed-select" value={originScale} onChange={setOriginScale}
                options={[0.1, 0.25, 0.5, 1].map((v) => ({ value: v, label: `速度 ×${v}` }))} />
              <UiButton variant="primary" disabled={!armed || !origin?.current} loading={busy === 'o-goto'}
                onClick={() => {
                  const far = origin?.current?.some((v, i) => Math.abs(fromNative(i, v) - (joints[offset + i] ?? 0)) > LARGE_MOVE[i])
                  if (far && !window.confirm('当前位置离工作原点超过 1 mm / 5°，确认回工作原点？')) return
                  void post('o-goto', '回工作原点', `/api/origin/${hw}/goto`, { speed_scale: originScale })
                }}>回工作原点</UiButton>
              <UiButton disabled={!origin?.previous} onClick={async () => { await post('o-restore', '恢复上一个工作原点', `/api/origin/${hw}/restore`); void refreshOrigins() }}>恢复上一个</UiButton>
              <UiButton disabled={!origin?.current} onClick={async () => { await post('o-clear', '清除工作原点', `/api/origin/${hw}/clear`); void refreshOrigins() }}>清除</UiButton>
            </UiSpace>
          </div>

          <div className="native-subsection">
            <UiText strong>夹爪（PGEA-2-10）</UiText>
            <UiSpace size={8} wrap>
              <UiTag tone={grip.state === 'ok' ? 'success' : grip.state === 'error' ? 'error' : grip.state === 'warn' ? 'warning' : 'muted'}>{grip.value}</UiTag>
              <UiText secondary>{grip.detail}</UiText>
            </UiSpace>
            <UiSpace size={8} wrap>
              <UiText>目标开口</UiText>
              <UiNumber className="manual-grip-input" aria-label="目标开口 mm" value={gripTarget} min={0} max={10} step={0.1} onChange={setGripTarget} />
              <UiText>mm · 力</UiText>
              <UiNumber className="manual-grip-input" aria-label="夹持力 %" value={gripForce} min={20} max={100} step={5} onChange={setGripForce} />
              <UiText>%（20 %≈0.8 N，100 %≈2 N）</UiText>
              <UiButton variant="primary" disabled={gripTarget === null} loading={busy === 'g-move'}
                onClick={() => post('g-move', '夹爪开合', `/api/gripper/${hw}/move`, { opening_mm: gripTarget, force_pct: gripForce ?? 20, speed_pct: 50 })}>移动</UiButton>
              <UiButton onClick={() => post('g-open', '夹爪全开', `/api/gripper/${hw}/move`, { opening_mm: 10, force_pct: 20, speed_pct: 50 })}>全开</UiButton>
            </UiSpace>
            <UiSpace size={8} wrap>
              <UiButton loading={busy === 'g-init'} onClick={() => post('g-init', '夹爪初始化', `/api/gripper/${hw}/initialize`)}>初始化</UiButton>
              <UiButton onClick={() => post('g-enable', '夹爪使能', `/api/gripper/${hw}/enable`)}>使能</UiButton>
              <UiButton onClick={() => post('g-disable', '夹爪断使能', `/api/gripper/${hw}/disable`)}>断使能（锁存）</UiButton>
              <UiButton onClick={() => post('g-clear', '夹爪清错', `/api/gripper/${hw}/clear_error`)}>清除错误</UiButton>
            </UiSpace>
          </div>
        </div>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
