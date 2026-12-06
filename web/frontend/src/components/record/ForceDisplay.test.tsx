import { act, cleanup, render, screen } from '@testing-library/react'
import { afterEach, beforeEach, expect, it } from 'vitest'
import { useTelemetryStore } from '../../stores/telemetry'
import type { TelemetrySample } from '../../types'
import RecordTelemetryPanel from './RecordTelemetryPanel'
import SafetyMonitorCard from './SafetyMonitorCard'

const initial = useTelemetryStore.getState()
const sides = { left: { healthy: true }, right: { healthy: true } }

function sample(fx: number, voltage = false): TelemetrySample {
  return { time: 1, joints: Array(12).fill(0), forceLeft: [fx, 0, 0, 0, 0, 0], forceRight: [0, 0, 0, 0, 0, 0],
    danger: 0, queueLeft: 0, queueRight: 0, forceVoltage: voltage }
}

beforeEach(() => {
  useTelemetryStore.setState({
    telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
    frame: { ...initial.frame, wsOk: true, halOk: true, forceLeft: [1, 0, 5, 0.005, 0, 0], dangerIndex: 0.167,
      forceStatus: { source: 'hkvl_serial', sides, safety: { latched: false } } },
  })
})

afterEach(() => { cleanup(); useTelemetryStore.setState(initial, true) })

it('显示分通道单位，5 N 仅在达到配置阈值时着色，锁存采用遥测反馈', () => {
  const { container } = render(<><RecordTelemetryPanel /><SafetyMonitorCard /></>)
  const arm = container.querySelector('.record-arm-monitor')!
  expect(arm.querySelectorAll('.record-force-meter')[2]).toHaveTextContent('Fz · N+5.00')
  expect(arm.querySelectorAll('.record-force-meter')[2]).toHaveClass('record-force-meter-warn')
  expect(arm.querySelectorAll('.record-force-meter')[3]).toHaveTextContent('Mx · N·m+0.005')
  // U-03：不再显示旧平台的“遥测危险指数”，改为各臂相对告警阈值的最高通道负载
  expect(container.querySelector('.record-safety-values')).not.toHaveTextContent('危险指数')
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('硬件左臂 · 操作者右手最高负载')
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('Fz 5000 mN')
  expect(screen.getByText('未锁存')).toBeInTheDocument()
  act(() => useTelemetryStore.setState((state) => ({ frame: { ...state.frame,
    forceStatus: { ...state.frame.forceStatus, sides: { ...sides, left: { healthy: false } } } } })))
  expect(arm.querySelector('.record-force-meter b')).toHaveTextContent('—')
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('硬件左臂 · 操作者右手不可用')
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('Fz 0 mN')
})

it('采样单位优先于设置，切换单位和恢复连接后仅绘制连续有效样本', () => {
  useTelemetryStore.setState((state) => ({
    config: { ...state.config, force: { ...state.config.force, source: 'nidaq', calibrationEnabled: true } },
    frame: { ...state.frame, forceStatus: { source: 'nidaq', sampleVoltage: true, sides, safety: { latched: false } } },
    history: [sample(9), sample(1, true), { ...sample(2, true), forceHealthy: { left: false, right: true } }, sample(3, true)],
  }))
  const { container } = render(<><RecordTelemetryPanel /><SafetyMonitorCard /></>)
  const chart = container.querySelector('.record-force-chart [data-fx]')!
  expect(chart).toHaveAttribute('data-fx', '[3]')
  expect(container.querySelector('.record-force-meter')).toHaveTextContent('Fx · V+1.000')
  expect(container.querySelector('.record-force-meter-warn')).toBeNull()
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('未标定（电压）')
  act(() => useTelemetryStore.setState((state) => ({ history: [...state.history, sample(0.002)],
    frame: { ...state.frame, forceStatus: { ...state.frame.forceStatus, sampleVoltage: false } } })))
  expect(chart).toHaveAttribute('data-fx', '[2]')
  expect(container.querySelector('.record-force-meter')).toHaveTextContent('Fx · N+1.00')
})

it('U-02/U-03：力阈值读原生配置（可在线改）；轴位置条按软限位；贴限位标黄；夹爪开口与对位', () => {
  const arm = { axis_map: [0, 1, 2, 3, 4, 5], axis_sign: [1, 1, 1, 1, 1, 1], soft_min: [-5, -5, -5, -7.5, -7.5, -7.5],
    soft_max: [5, 5, 5, 7.5, 7.5, 7.5], has_gripper: true, enabled_axes: [true, true, true, true, true, true] }
  useTelemetryStore.setState((state) => ({
    nativeConfig: { operator_to_hw: { left: 'hw_right', right: 'hw_left' }, arms: { hw_left: arm, hw_right: arm },
      force_warn: [2000, 2000, 10000, 20, 20, 20] } as never,
    native: { grippers: { hw_left: { online: true, age_s: 0.01, initialized: true, enabled: true, opening_mm: 1.5, temperature_c: 41 } },
      teleop: { gripper_synced: [false, true] }, safety: { state: 3, age_s: 0.01 } } as never,
    frame: { ...state.frame, forceLeft: [1.7, 0, 5, 0, 0, 0], jointPositions: [4900, 0, 0, 0, 0, 0, ...Array(6).fill(0)] },
  }))
  const { container } = render(<><RecordTelemetryPanel /><SafetyMonitorCard /></>)
  const left = container.querySelectorAll('.record-arm-monitor')[0]
  expect(left).toHaveTextContent('硬件左臂 · 操作者右手')
  const meters = left.querySelectorAll('.record-force-meter')
  expect(meters[0]).toHaveClass('record-force-meter-warn')          // 1.7 N ≥ 2 N × 80%
  expect(meters[2]).toHaveClass('record-force-meter-ok')            // 5 N < 10 N × 80%（静态默认值下会是注意）
  const x = left.querySelectorAll('.record-axis-meter')[0]
  expect(x).toHaveClass('record-axis-meter-near')                   // 4.9 mm 贴近 5 mm 软限位
  expect((x.querySelector('i') as HTMLElement).style.width).toBe('99%')
  expect(left.querySelectorAll('.record-axis-meter')[1]).not.toHaveClass('record-axis-meter-near')
  expect(left).toHaveTextContent('夹爪 1.5mm · 41℃ · 已对位')       // 硬件左臂 = 操作者右手 = teleop 第 2 个
  expect(container.querySelector('.record-safety-values')).toHaveTextContent('最高负载 85%（Fx）')
  act(() => useTelemetryStore.setState((state) => ({ native: { ...state.native!, safety: { state: 2, age_s: 0.01 } } as never })))
  expect(left).toHaveTextContent('夹爪 1.5mm · 41℃')
  expect(left).not.toHaveTextContent('对位')                        // 不在遥操作：不显示对位状态
})
