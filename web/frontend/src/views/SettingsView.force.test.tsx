/** B-35 五-E 第 3b 步：安全与力觉 Tab 换成新平台卡片（safety_supervisor、HKVL-36A、PGEA）。 */
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import type { NativeConfig } from '../api/nativeWire'
import { SettingsView } from './SettingsView'

const arm = { axis_map: [0, 1, 2, 3, 4, 5], axis_sign: [1, 1, 1, 1, 1, 1], enabled_axes: Array(6).fill(true),
  soft_min: Array(6).fill(-5), soft_max: Array(6).fill(5), has_gripper: true }
const nativeConfig: NativeConfig = {
  contract: 't', operator_to_hw: { left: 'hw_right', right: 'hw_left' }, axis_names: [], axis_units: [],
  arms: { hw_left: { ...arm, hkvl_port: '/dev/hkvl_left', pgea_port: '/dev/pgea_left', pgea_slave: 1 },
    hw_right: { ...arm, hkvl_port: '/dev/hkvl_right', pgea_port: '/dev/pgea_right', pgea_slave: 2 } },
  gripper_max_mm: 10, following_error_limit: [0.1, 0.1, 0.1, 1, 1, 1], force_warn: [2000, 2000, 3000, 20, 20, 20],
  cameras: [], camera_info: {}, recording_available: true, manual: null,
}
let posts: string[]

beforeEach(() => {
  posts = []
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    if ((init?.method ?? 'GET') !== 'GET') posts.push(url.pathname)
    const body = url.pathname.endsWith('/stats')
      ? { n: 500, rate_hz: 100, channels: { Fx: { mean: 0.0123, std: 0.001, min: 0, max: 0.02, p2p: 0.02 } } }
      : { success: true, message: 'ok' }
    return new Response(JSON.stringify(body), { status: 200 })
  }))
  const base = useTelemetryStore.getState().frame
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig), nativeConfig,
    // R-01：复位确认走 store，与顶栏一致要求新鲜遥测（帧锁存 + live 链路）
    frame: { ...base, halOk: true, wsOk: true, forceStatus: { ...base.forceStatus!, safety: { latched: true, reason: 'force', canAcknowledge: true } } },
    telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
    controlLease: { required: false, status: 'active', sessionId: null, expiresAt: null, reason: '' },
    native: {
      safety: { state: 5, active_faults: ['hw_left Fz 超限'], last_estop_source: 'force', age_s: 0.01 },
      force: { hw_left: { values: [1500, -200, 3000, 10, 0, -5], age_s: 0.01 } },
      force_status: { hw_left: { port: '/dev/hkvl_left', connected: true, sample_hz: 998, tared: true, error: '', age_s: 0.01 } },
      grippers: { hw_right: { online: true, initialized: true, enabled: false, disable_latched: true, opening_mm: 4, temperature_c: 72,
        thermal_state: 1, grip_state: 2, error_text: '', force_percent: 20, age_s: 0.01 } },
    },
  })
})

afterEach(() => {
  cleanup()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

async function renderForce() {
  render(<MemoryRouter initialEntries={['/settings#safety']}><SettingsView /></MemoryRouter>)
  await screen.findByText('安全监督（safety_supervisor）')
}

describe('安全与力觉 Tab（新平台）', () => {
  it('急停锁存时显示来源与告警，只能复位确认；阈值按 N / µm 显示', async () => {
    await renderForce()
    const card = within(screen.getByText('安全监督（safety_supervisor）').closest('section')!)
    expect(card.getByText('急停锁存')).toBeInTheDocument()
    expect(card.getByText('hw_left Fz 超限')).toBeInTheDocument()
    expect(card.getByText(/急停来源：force/)).toBeInTheDocument()
    expect(card.getByRole('button', { name: '使能（两臂）' })).toBeDisabled()
    expect(card.getByText(/Fx\/Fy\/Fz 2\.00 \/ 2\.00 \/ 3\.00 N/)).toBeInTheDocument()
    expect(card.getByText(/100 \/ 100 \/ 100 µm/)).toBeInTheDocument()
    // R-01：急停 / 复位确认走 store 动作（与顶栏共用门闩），不直接 POST
    const acknowledgeSafety = vi.fn()
    const triggerEmergencyStop = vi.fn()
    act(() => { useTelemetryStore.setState({ acknowledgeSafety, triggerEmergencyStop }) })
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '复位确认' })) })
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '急停' })) })
    expect(acknowledgeSafety).toHaveBeenCalledTimes(1)
    expect(triggerEmergencyStop).toHaveBeenCalledTimes(1)
    expect(posts).toEqual([])
  })

  it('HKVL 实时值 mN→N、去皮与统计', async () => {
    await renderForce()
    const card = within(screen.getByText('HKVL-36A · 硬件左臂').closest('section')!)
    expect(card.getByText('1.500')).toBeInTheDocument()
    expect(card.getByText('-0.0050')).toBeInTheDocument()
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '去皮' })) })
    expect(posts.at(-1)).toBe('/api/force/hw_left/tare')
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '统计' })) })
    expect(card.getByText('0.0123')).toBeInTheDocument()
    expect(card.getByRole('link', { name: '导出最近 30 s CSV' })).toHaveAttribute('href', expect.stringContaining('/api/force/hw_left/export.csv'))
    const right = within(screen.getByText('HKVL-36A · 硬件右臂').closest('section')!)
    expect(right.getByText('hkvl 驱动未运行')).toBeInTheDocument()
  })

  it('PGEA 显示断使能锁存、夹住物体、温度偏高；按钮走原生接口', async () => {
    await renderForce()
    const card = within(screen.getByText('PGEA-2-10 · 硬件右臂').closest('section')!)
    expect(card.getByText(/断使能（锁存）/, { selector: 'td' })).toBeInTheDocument()
    expect(card.getByText('夹住物体')).toBeInTheDocument()
    expect(card.getByText(/72 ℃ · 偏高（已降力）/)).toBeInTheDocument()
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '使能' })) })
    expect(posts.at(-1)).toBe('/api/gripper/hw_right/enable')
  })
})
