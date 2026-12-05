/** B-35 五-E 第 3d 步：遥操作 Tab 换成 PICO 4 + teleop_mapper 状态，映射 / 夹爪参数走在线参数卡。 */
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import type { NativeConfig, NativeSnapshot } from '../api/nativeWire'
import { SettingsView } from './SettingsView'

const nativeConfig = { operator_to_hw: { left: 'hw_right', right: 'hw_left' }, arms: {} } as unknown as NativeConfig
let posts: string[]

function setSnap(state: number, extra: Partial<NativeSnapshot> = {}) {
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig), nativeConfig,
    native: {
      safety: { state, age_s: 0.01 },
      xr: { connected: true, battery_percent: 76, age_s: 0.01,
        left: { tracked: true, trigger: 0.25, grip: 0.9 }, right: { tracked: false, trigger: 0, grip: 0 } },
      teleop: { gear: 2, rate_hz: 50, clutch_engaged: [true, false], rotation_enabled: [false, false],
        gripper_synced: [true, false], blocker: ['', '手柄丢失跟踪'], age_s: 0.01 },
      ...extra,
    },
  })
}

beforeEach(() => {
  posts = []
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    if ((init?.method ?? 'GET') !== 'GET') posts.push(url.pathname)
    return new Response(JSON.stringify({ success: true, message: 'ok' }), { status: 200 })
  }))
  setSnap(2)
})

afterEach(() => {
  cleanup()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

describe('遥操作 Tab（新平台）', () => {
  it('按操作者手显示控制的硬件臂、跟踪、离合与不跟随原因；不再有 Omega.7 / EPG006 卡', async () => {
    render(<MemoryRouter initialEntries={['/settings#teleop-pico']}><SettingsView /></MemoryRouter>)
    const card = within((await screen.findByText('PICO 4 遥操作', { selector: '.ui-card *' })).closest('.ui-card') as HTMLElement)
    expect(card.getByText('已连接 · 电量 76%')).toBeInTheDocument()
    expect(card.getByText(/档位 精 · 映射 50 Hz/)).toBeInTheDocument()
    const left = within(card.getByText('左手').closest('tr') as HTMLElement)
    expect(left.getByText('硬件右臂')).toBeInTheDocument()
    expect(left.getByText('捏住')).toBeInTheDocument()
    expect(left.getByText('正在跟随')).toBeInTheDocument()
    expect(left.getByText('90% / 25%')).toBeInTheDocument()
    const right = within(card.getByText('右手').closest('tr') as HTMLElement)
    expect(right.getByText('丢失')).toBeInTheDocument()
    expect(right.getByText('手柄丢失跟踪')).toBeInTheDocument()
    expect(screen.queryByText(/Omega/)).toBeNull()
    expect(screen.queryByText(/EPG006/)).toBeNull()
  })

  it('已使能时可开始遥操作，遥操作中只能停止', async () => {
    render(<MemoryRouter initialEntries={['/settings#teleop-pico']}><SettingsView /></MemoryRouter>)
    fireEvent.click(await screen.findByRole('button', { name: '开始遥操作' }))
    expect(screen.getByRole('button', { name: '停止遥操作' })).toBeDisabled()
    await waitFor(() => expect(posts).toEqual(['/api/safety/start_teleop']))
    setSnap(3)
    expect(await screen.findByRole('button', { name: '开始遥操作' })).toBeDisabled()
    fireEvent.click(screen.getByRole('button', { name: '停止遥操作' }))
    await waitFor(() => expect(posts).toEqual(['/api/safety/start_teleop', '/api/safety/stop_teleop']))
  })

  it('PICO 未连接、映射无数据时显示占位，未使能时提示先使能', async () => {
    setSnap(1, { xr: undefined, teleop: undefined })
    render(<MemoryRouter initialEntries={['/settings#teleop-pico']}><SettingsView /></MemoryRouter>)
    expect(await screen.findByText('未连接')).toBeInTheDocument()
    expect(screen.getByText(/先在“安全与力觉”Tab 使能两臂/)).toBeInTheDocument()
    expect(screen.getAllByText('无数据')).toHaveLength(2)
    expect(screen.getByRole('button', { name: '开始遥操作' })).toBeDisabled()
  })
})
