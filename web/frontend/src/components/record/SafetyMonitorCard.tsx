import { forceChannels } from '../../data'
import { isForceVoltage, forceFeedbackLive, forceSampleReady, nativeForceLimits } from '../../forceDisplay'
import { armLabel, HW_COLUMNS } from '../../operatorSides'
import { useTelemetryStore } from '../../stores/telemetry'
import { numberArrayEqual, useFrameField } from '../../stores/frameSelectors'
import { UiCard, UiTag } from '../ui'

/**
 * 锁存状态用遥测原值；每侧显示相对力警告阈值（nativeConfig.force_warn，可在线修改）的最高通道负载。
 * U-03：去掉旧平台的“遥测危险指数”——新平台没有这个量（只在锁存时置 1.1），恒显 0.000 会误导。
 */
export default function SafetyMonitorCard() {
  const live = useTelemetryStore(forceFeedbackLive)
  const status = useTelemetryStore((state) => state.frame.forceStatus)
  const requested = useTelemetryStore((state) => state.controlSafety.emergencyRequested)
  const voltage = useTelemetryStore((state) => isForceVoltage(state.config.force, state.frame.forceStatus))
  const safety = useTelemetryStore((state) => state.config.safety)
  const nativeConfig = useTelemetryStore((state) => state.nativeConfig)
  const forceLeft = useFrameField((frame) => frame.forceLeft, numberArrayEqual)
  const forceRight = useFrameField((frame) => frame.forceRight, numberArrayEqual)
  const latched = status?.safety?.latched
  const latchLabel = latched ? (live ? '安全锁存' : '上次反馈已锁存')
    : requested ? '已请求急停，等待锁存反馈' : live && latched === false ? '未锁存' : '锁存状态未知'

  return (
    <UiCard title="力觉安全监控" extra={<UiTag tone={latched ? 'error' : requested ? 'warning' : 'muted'}>{latchLabel}</UiTag>}>
      <div className="record-safety-values">
        {HW_COLUMNS.map((hw) => {
          const side = hw === 'hw_left' ? 'left' : 'right'
          const values = side === 'left' ? forceLeft : forceRight
          const ready = live && forceSampleReady(status, side) && !voltage
          // 负载 = |读数| / 告警阈值；取 6 个通道里最大的
          const loads = values.map((v, i) => Math.abs(v) / nativeForceLimits(nativeConfig, safety, i).stop)
          const top = loads.reduce((best, v, i) => (Number.isFinite(v) && v > loads[best] ? i : best), 0)
          const pct = Math.round((loads[top] ?? 0) * 100)
          const level = pct >= 100 ? 'error' : pct >= 80 ? 'warn' : 'ok'
          return (
            <span key={hw} className={ready ? `record-safety-load record-safety-load-${level}` : 'record-safety-load'}>
              <small>{armLabel(nativeConfig, hw)}</small>
              <b>
                {ready
                  ? `最高负载 ${pct}%（${forceChannels[top]}）· Fz ${(values[2] * 1000).toFixed(0)} mN`
                  : voltage ? '未标定（电压）' : '不可用'}
              </b>
            </span>
          )
        })}
      </div>
    </UiCard>
  )
}
