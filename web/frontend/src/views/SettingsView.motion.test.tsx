/**
 * B-35 五-E 第 3 步：运动 Tab 改为新平台卡片（手动控制 / 动作记忆 / MC600 参数），全部调原生接口。
 * 门控在后端；前端只在非“已使能”时禁用运动按钮，并把单位换成原生的 mm / °。
 */
import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import type { NativeConfig } from '../api/nativeWire'
import { SettingsView } from './SettingsView'

const nativeConfig: NativeConfig = {
  contract: 'test', operator_to_hw: { left: 'hw_right', right: 'hw_left' },
  axis_names: ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'], axis_units: ['mm', 'mm', 'mm', 'deg', 'deg', 'deg'],
  arms: {
    hw_left: { axis_map: [0, 1, 2, 3, 4, 5], axis_sign: [1, 1, 1, 1, 1, 1], enabled_axes: [true, true, true, true, true, false],
      soft_min: [-5, -5, -5, -10, -10, -10], soft_max: [5, 5, 5, 10, 10, 10], has_gripper: true, mc600_port: '/dev/mc600_left' },
    hw_right: { axis_map: [0, 1, 2, 3, 4, 5], axis_sign: [1, 1, 1, 1, 1, 1], enabled_axes: [true, true, true, true, true, true],
      soft_min: [-5, -5, -5, -10, -10, -10], soft_max: [5, 5, 5, 10, 10, 10], has_gripper: true, mc600_port: '/dev/mc600_right' },
  },
  gripper_max_mm: 10, following_error_limit: [0.1, 0.1, 0.1, 1, 1, 1], force_warn: [2000, 2000, 3000, 20, 20, 20],
  cameras: [], camera_info: {}, recording_available: true,
  manual: { max_step: [1, 1, 1, 5, 5, 5], default_speed: [0.5, 0.5, 0.5, 2, 2, 1], max_speed: [5, 5, 5, 10, 10, 5] },
}

let posts: Array<{ path: string; body: unknown; method: string }>
let responses: Record<string, unknown>

function snapshot(state: number) {
  return { safety: { state, active_faults: [], last_estop_source: '', age_s: 0.01 } }
}

beforeEach(() => {
  posts = []
  responses = {}
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    const method = init?.method ?? 'GET'
    if (method !== 'GET') posts.push({ path: url.pathname, method, body: init?.body ? JSON.parse(String(init.body)) : undefined })
    const body = responses[`${method} ${url.pathname}`]
      ?? (url.pathname === '/api/origin' ? { hw_left: { current: null, previous: null, t: null }, hw_right: { current: [0.001, 0, 0, 0, 0, 0], previous: null, t: 1 } }
        : url.pathname === '/api/memory' ? { memories: [{ id: 3, name: '对准插孔', created: 1, steps: 4, arms: ['hw_left'] }], recording: null, replay: null }
          : { success: true, message: 'ok' })
    return new Response(JSON.stringify(body), { status: 200, headers: { 'Content-Type': 'application/json' } })
  }))
  useTelemetryStore.setState({ config: structuredClone(defaultConfig), nativeConfig, native: snapshot(2) })
  vi.spyOn(window, 'confirm').mockReturnValue(true)
})

afterEach(() => {
  cleanup()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

async function renderMotion() {
  render(<MemoryRouter initialEntries={['/settings#manual']}><SettingsView /></MemoryRouter>)
  const manual = await screen.findByText('手动控制', { selector: 'strong' })
  return within(manual.closest('section')!)
}

describe('运动 Tab（新平台）', () => {
  it('点动按操作者侧找到硬件臂，平移 µm 换成 mm 发给原生接口', async () => {
    const manual = await renderMotion()
    expect(manual.getByText(/对应 硬件右臂/)).toBeInTheDocument()          // 操作者左手 = 硬件右臂
    const zRow = manual.getByText('Z', { selector: 'b' }).closest('tr')!
    await act(async () => { fireEvent.click(within(zRow).getByRole('button', { name: '＋' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/manual/hw_right/jog', method: 'POST', body: { axis: 2, delta: 0.01, speed: 0 } })
    fireEvent.click(manual.getByRole('radio', { name: '操作者右手' }))
    fireEvent.click(manual.getByRole('radio', { name: '细' }))
    const rollRow = manual.getByText('Roll', { selector: 'b' }).closest('tr')!
    await act(async () => { fireEvent.click(within(rollRow).getByRole('button', { name: '−' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/manual/hw_left/jog', method: 'POST', body: { axis: 3, delta: -0.1, speed: 0.5 } })
  })

  it('未使能时运动按钮禁用；可一键使能（两臂）', async () => {
    useTelemetryStore.setState({ native: snapshot(1) })
    const manual = await renderMotion()
    const xRow = manual.getByText('X', { selector: 'b' }).closest('tr')!
    expect(within(xRow).getByRole('button', { name: '＋' })).toBeDisabled()
    await act(async () => { fireEvent.click(screen.getByRole('button', { name: '使能（两臂）' })) })
    expect(posts.at(-1)?.path).toBe('/api/safety/arm')
  })

  it('未启用的轴不可点动；绝对定位与回零按语义轴发送', async () => {
    const manual = await renderMotion()
    fireEvent.click(manual.getByRole('radio', { name: '操作者右手' }))             // 硬件左臂：Yaw 未启用
    const yawRow = manual.getByText('Yaw', { selector: 'b' }).closest('tr')!
    expect(within(yawRow).getByRole('button', { name: '＋' })).toBeDisabled()
    const yRow = manual.getByText('Y', { selector: 'b' }).closest('tr')!
    fireEvent.change(within(yRow).getByLabelText('Y 目标'), { target: { value: '250' } })
    fireEvent.blur(within(yRow).getByLabelText('Y 目标'))
    await act(async () => { fireEvent.click(within(yRow).getByRole('button', { name: '定位' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/manual/hw_left/goto', method: 'POST', body: { axis: 1, target: 0.25, speed: 0 } })
    fireEvent.click(manual.getByLabelText('X 回零'))
    fireEvent.click(manual.getByLabelText('Pitch 回零'))
    await act(async () => { fireEvent.click(manual.getByRole('button', { name: '选中轴机械回零' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/manual/hw_left/home', method: 'POST', body: { axes: 0b10001 } })
  })

  it('R-05：越软限位的目标标红禁用；大距离定位 / 机械回零先确认；换侧清空目标与回零勾选', async () => {
    const confirm = vi.mocked(window.confirm)
    const manual = await renderMotion()
    const xRow = () => manual.getByText('X', { selector: 'b' }).closest('tr')!
    fireEvent.change(within(xRow()).getByLabelText('X 目标'), { target: { value: '6000' } })     // 6 mm > 软限位 5 mm
    expect(within(xRow()).getByLabelText('X 目标')).toHaveAttribute('aria-invalid', 'true')
    expect(within(xRow()).getByRole('button', { name: '定位' })).toBeDisabled()
    fireEvent.change(within(xRow()).getByLabelText('X 目标'), { target: { value: '2000' } })     // 2 mm：合法但超过 1 mm
    confirm.mockReturnValueOnce(false)
    await act(async () => { fireEvent.click(within(xRow()).getByRole('button', { name: '定位' })) })
    expect(confirm).toHaveBeenCalledTimes(1)
    expect(posts.filter((p) => p.path.endsWith('/goto'))).toEqual([])
    fireEvent.change(within(xRow()).getByLabelText('X 目标'), { target: { value: '500' } })      // 0.5 mm：不需确认
    await act(async () => { fireEvent.click(within(xRow()).getByRole('button', { name: '定位' })) })
    expect(confirm).toHaveBeenCalledTimes(1)
    expect(posts.at(-1)).toEqual({ path: '/api/manual/hw_right/goto', method: 'POST', body: { axis: 0, target: 0.5, speed: 0 } })
    fireEvent.click(manual.getByLabelText('X 回零'))
    confirm.mockReturnValueOnce(false)
    await act(async () => { fireEvent.click(manual.getByRole('button', { name: '选中轴机械回零' })) })
    expect(posts.some((p) => p.path.endsWith('/home'))).toBe(false)
    fireEvent.click(manual.getByRole('radio', { name: '操作者右手' }))
    expect(within(xRow()).getByLabelText('X 目标')).toHaveValue(null)
    expect(manual.getByLabelText('X 回零')).not.toBeChecked()
    expect(manual.getByRole('button', { name: '选中轴机械回零' })).toBeDisabled()
  })

  it('工作原点显示语义位置（µm），回原点带速度倍率；后端拒绝时显示原因', async () => {
    const manual = await renderMotion()
    await waitFor(() => expect(manual.getByText(/当前：1\.0 µm/)).toBeInTheDocument())
    responses['POST /api/origin/hw_right/goto'] = { success: false, message: '只在“已上电（ARMED）”状态回原点' }
    await act(async () => { fireEvent.click(manual.getByRole('button', { name: '回工作原点' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/origin/hw_right/goto', method: 'POST', body: { speed_scale: 0.5 } })
    expect(manual.getByRole('status')).toHaveTextContent('✗ 只在“已上电（ARMED）”状态回原点')
  })

  it('夹爪移动带力百分比；动作记忆可回放', async () => {
    const manual = await renderMotion()
    await act(async () => { fireEvent.click(manual.getByRole('button', { name: '移动' })) })
    expect(posts.at(-1)).toEqual({ path: '/api/gripper/hw_right/move', method: 'POST', body: { opening_mm: 5, force_pct: 20, speed_pct: 50 } })
    const memoryCard = within((await screen.findByText('对准插孔')).closest('section')!)
    await act(async () => { fireEvent.click(memoryCard.getByRole('button', { name: '回放' })) })
    expect(posts.at(-1)?.path).toBe('/api/memory/3/replay')
  })

  it('MC600 参数：读取后只把改过的常用参数按物理轴写入', async () => {
    responses['POST /api/arm/hw_left/probe'] = { success: true, message: '已读取', data: { axes: {
      X: { HIGH_SPD: 5, ACC: 50, PULSE_EQUIV: 0.0005 }, Y: { HIGH_SPD: 5, ACC: 50, PULSE_EQUIV: 0.0005 } } } }
    render(<MemoryRouter initialEntries={['/settings#manual']}><SettingsView /></MemoryRouter>)
    const card = within((await screen.findByText('MC600 · 硬件左臂')).closest('section')!)
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '读取参数' })) })
    fireEvent.change(card.getByLabelText('Y ACC'), { target: { value: '80' } })
    expect(card.queryByLabelText('X PULSE_EQUIV')).toBeNull()                    // 专家参数只读
    await act(async () => { fireEvent.click(card.getByRole('button', { name: /写入 1 项/ })) })
    expect(posts.find((p) => p.path === '/api/arm/hw_left/params')?.body).toEqual({ writes: [{ axis: 1, param: 'ACC', value: 80 }], save_rom: false })
  })

  it('R-10：MC600 无效输入提示并禁止写入；写 ROM 先确认', async () => {
    responses['POST /api/arm/hw_left/probe'] = { success: true, message: '已读取', data: { axes: { X: { HIGH_SPD: 5, ACC: 50 } } } }
    render(<MemoryRouter initialEntries={['/settings#manual']}><SettingsView /></MemoryRouter>)
    const card = within((await screen.findByText('MC600 · 硬件左臂')).closest('section')!)
    await act(async () => { fireEvent.click(card.getByRole('button', { name: '读取参数' })) })
    fireEvent.change(card.getByLabelText('X ACC'), { target: { value: '0' } })
    expect(card.getByRole('alert')).toHaveTextContent('X 加速度：必须大于 0')
    expect(card.getByRole('button', { name: /写入 1 项/ })).toBeDisabled()
    fireEvent.change(card.getByLabelText('X ACC'), { target: { value: 'abc' } })
    expect(card.getByRole('alert')).toHaveTextContent('不是有效数字')
    fireEvent.change(card.getByLabelText('X ACC'), { target: { value: '60' } })
    fireEvent.click(card.getByRole('checkbox'))
    vi.mocked(window.confirm).mockReturnValueOnce(false)
    await act(async () => { fireEvent.click(card.getByRole('button', { name: /写入 1 项/ })) })
    expect(window.confirm).toHaveBeenCalled()
    expect(posts.some((p) => p.path === '/api/arm/hw_left/params')).toBe(false)
  })
})

describe('mock 遥测', () => {
  it('停止 mock 遥测立即撤销连接可信状态', async () => {
    vi.useFakeTimers()
    useTelemetryStore.getState().startMock()
    await vi.advanceTimersByTimeAsync(34)
    expect(useTelemetryStore.getState().telemetryLink.state).toBe('live')
    useTelemetryStore.getState().stopMock()
    expect(useTelemetryStore.getState().telemetryLink.state).toBe('offline')
    expect(useTelemetryStore.getState().frame.wsOk).toBe(false)
    vi.useRealTimers()
  })
})
