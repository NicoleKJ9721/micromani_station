/*
 * 阅读导航 01｜入口与界面
 * 职责：显示录制期间各轴位姿和双侧力的数值与比例条。
 * 轴位置与力觉的比例条仅用于监看。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import { memo, type CSSProperties } from 'react'
import { AxisGroupChart, ForceChart } from '../Charts'
import { useTelemetryStore } from '../../stores/telemetry'
import { numberArrayEqual, useFrameField } from '../../stores/frameSelectors'
import { forceChannels } from '../../data'
import { forceChannelLevel, forceFeedbackLive, forceSampleReady, isForceVoltage, nativeForceLimits } from '../../forceDisplay'
import type { HwSide, NativeConfig } from '../../api/nativeWire'
import { gripperStatus } from '../../nativeStatus'
import { armLabel, HW_COLUMNS, operatorForHw } from '../../operatorSides'
import type { TelemetrySample } from '../../types'
import { UiCard, UiTag } from '../ui'

const axes = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'] as const
/** 格式化对应数值用于界面展示。 */
function formatAxisValue(value: number, index: number) {
  const unit = index < 3 ? 'um' : 'deg'
  const display = index < 3 ? Math.round(value) : value.toFixed(1)
  return `${value >= 0 ? '+' : ''}${display} ${unit}`
}
/** U-03：该轴软限位（界面单位：平移 µm、转角 °）；没有原生配置时 null。 */
function axisRange(cfg: NativeConfig | null, hw: HwSide, index: number): [number, number] | null {
  const arm = cfg?.arms?.[hw]
  const lo = arm?.soft_min?.[index]
  const hi = arm?.soft_max?.[index]
  if (typeof lo !== 'number' || typeof hi !== 'number' || !(hi > lo)) return null
  return index < 3 ? [lo * 1000, hi * 1000] : [lo, hi]
}
/** 当前位置在软限位行程中的百分比（0 = 下限，100 = 上限）。 */
function axisRatio(value: number, range: [number, number] | null) {
  if (!range) return 0
  return Math.max(0, Math.min(100, (value - range[0]) / (range[1] - range[0]) * 100))
}
/** 距任一软限位不足行程 5% 视为贴近限位。 */
function nearLimit(value: number, range: [number, number] | null) {
  if (!range) return false
  const margin = (range[1] - range[0]) * 0.05
  return value <= range[0] + margin || value >= range[1] - margin
}
/** 位姿小图：X / Y 按软限位行程缩放到图框，Yaw 直接转角。 */
function poseStyle(values: number[], rx: [number, number] | null, ry: [number, number] | null) {
  const norm = (v: number, r: [number, number] | null) => (r ? (v - (r[0] + r[1]) / 2) / ((r[1] - r[0]) / 2) : 0)
  const x = Math.max(-42, Math.min(42, norm(values[0] ?? 0, rx) * 42))
  const y = Math.max(-32, Math.min(32, norm(values[1] ?? 0, ry) * 32))
  const yaw = Math.max(-70, Math.min(70, values[5] ?? 0))
  return {
    '--pose-x': `${x}px`,
    '--pose-y': `${-y}px`,
    '--pose-rotate': `${yaw}deg`,
  } as CSSProperties
}
/** 渲染当前界面单元，并连接所需数据。 */
const ArmMonitor = memo(function ArmMonitor({
  hw,
  positions,
  force,
  history,
}: {
  hw: HwSide
  positions: number[]
  force: number[]
  history: TelemetrySample[]
}) {
  const side = hw === 'hw_left' ? 'left' : 'right'
  const axisOffset = side === 'left' ? 0 : 6
  const nativeConfig = useTelemetryStore((state) => state.nativeConfig)
  const title = armLabel(nativeConfig, hw)
  const native = useTelemetryStore((state) => state.native)       // ≤10 Hz 提交（T-04）
  const grip = gripperStatus(native, hw)
  const tp = native?.teleop as { gripper_synced?: unknown[] } | undefined
  const syncedRaw = Array.isArray(tp?.gripper_synced) ? tp.gripper_synced[operatorForHw(nativeConfig, hw) === 'left' ? 0 : 1] : undefined
  // 对位状态只在遥操作 / 录制时有意义（其余时间都是“未对位”，显示出来是噪音）
  const teleopOn = [3, 4].includes(Number((native?.safety as { state?: unknown } | undefined)?.state))
  const synced = teleopOn && typeof syncedRaw === 'boolean' ? syncedRaw : null
  const safety = useTelemetryStore((state) => state.config.safety)
  const voltage = useTelemetryStore((state) => isForceVoltage(state.config.force, state.frame.forceStatus))
  const live = useTelemetryStore(forceFeedbackLive)
  const healthy = useTelemetryStore((state) => forceSampleReady(state.frame.forceStatus, side))
  const available = live && healthy
  const limits = forceChannels.map((_, index) => nativeForceLimits(nativeConfig, safety, index))
  const ranges = axes.map((_, index) => axisRange(nativeConfig, hw, index))
  const levels = force.map((value, index) => available && !voltage ? forceChannelLevel(value, limits[index]) : 'pending')
  const valueAt = (index: number) => positions[axisOffset + index] ?? 0
  const poseValues = [
    valueAt(0),
    valueAt(1),
    valueAt(2),
    valueAt(3),
    valueAt(4),
    valueAt(5),
  ]
  const atLimit = poseValues.some((v, i) => nearLimit(v, ranges[i]))
  const dangerTone = !live ? 'pending' : levels.includes('error') ? 'danger'
    : levels.includes('warn') || atLimit ? 'warn' : levels.includes('pending') ? 'pending' : 'ok'

  return (
    <section className={`record-arm-monitor record-arm-monitor-${dangerTone}`}>
      <div className="record-arm-monitor-head">
        <div>
          <b>{title}</b>
          <span>运动轨迹 / 力觉实时趋势</span>
        </div>
        <UiTag tone={grip.state === 'ok' ? 'muted' : grip.state === 'error' ? 'error' : 'warning'} title={grip.detail}>
          夹爪 {grip.value}{synced === null ? '' : synced ? ' · 已对位' : ' · 未对位'}
        </UiTag>
        <UiTag tone={dangerTone === 'danger' ? 'error' : dangerTone === 'warn' ? 'warning' : dangerTone === 'ok' ? 'success' : 'muted'}>
          {dangerTone === 'danger' ? '风险' : dangerTone === 'warn' ? '注意' : dangerTone === 'ok' ? '平稳' : '待确认'}
        </UiTag>
      </div>

      <div className="record-arm-monitor-body">
        <div className="record-arm-visual-stack">
          <div className="record-arm-pose">
            <div className="record-arm-pose-grid" />
            <div className="record-arm-pose-crosshair" />
            <div className="record-arm-pose-dot" style={poseStyle(poseValues, ranges[0], ranges[1])}>
              <span />
            </div>
            <div className="record-arm-pose-label">
              X/Y {formatAxisValue(valueAt(0), 0)} / {formatAxisValue(valueAt(1), 1)}
            </div>
          </div>

          <div className="record-axis-meter-list">
            {axes.map((axis, index) => {
              const value = valueAt(index)
              const range = ranges[index]
              return (
                <div className={`record-axis-meter${nearLimit(value, range) ? ' record-axis-meter-near' : ''}`} key={axis}
                  title={range ? `软限位 ${range[0]} ~ ${range[1]} ${index < 3 ? 'µm' : '°'}（条长 = 在行程中的位置）` : '未读到软限位'}>
                  <span>{axis}</span>
                  <div>
                    <i style={{ width: `${axisRatio(value, range)}%` }} />
                  </div>
                  <b>{formatAxisValue(value, index)}</b>
                </div>
              )
            })}
          </div>
        </div>

        <div className="record-arm-chart-stack">
          <div className="record-mini-chart">
            <AxisGroupChart history={history} side={side} group="translation" height="100%" />
          </div>
          <div className="record-mini-chart">
            <AxisGroupChart history={history} side={side} group="rotation" height="100%" />
          </div>
        </div>

        <div className="record-force-monitor">
          <div className="record-force-meter-grid">
            {forceChannels.map((label, index) => {
              const value = force[index]
              const unit = voltage ? 'V' : index < 3 ? 'N' : 'N·m'
              return (
                <div className={`record-force-meter record-force-meter-${levels[index]}`} key={label}>
                  <span>{label} · {unit}</span>
                  <b>{available ? `${value >= 0 ? '+' : ''}${value.toFixed(voltage || index >= 3 ? 3 : 2)}` : '—'}</b>
                  {levels[index] !== 'pending' && <div><i style={{ width: `${Math.min(100, Math.abs(value) / limits[index].stop * 100)}%` }} /></div>}
                </div>
              )
            })}
          </div>
          <div className="record-force-chart">
            <ForceChart history={history} side={side} height="100%" voltage={voltage} />
          </div>
        </div>
      </div>
    </section>
  )
})
/** 渲染当前界面单元，并连接所需数据。 */
export default function RecordTelemetryPanel() {
  const positions = useFrameField((frame) => frame.jointPositions, numberArrayEqual)
  const forceLeft = useFrameField((frame) => frame.forceLeft, numberArrayEqual)
  const forceRight = useFrameField((frame) => frame.forceRight, numberArrayEqual)
  const history = useTelemetryStore((state) => state.history)

  return (
    <UiCard title="运动与力觉监看" bodyStyle={{ padding: 8 }}>
      <div className="record-telemetry-grid">
        {HW_COLUMNS.map((hw) => (
          <ArmMonitor key={hw} hw={hw} positions={positions} force={hw === 'hw_left' ? forceLeft : forceRight} history={history} />
        ))}
      </div>
    </UiCard>
  )
}
