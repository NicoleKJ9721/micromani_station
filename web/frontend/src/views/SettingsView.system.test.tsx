/** B-35 五-E 第 3c 步：系统 Tab（ROS 2 节点、参数快照、录制参数）与各 Tab 的在线参数卡片。 */
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import { SettingsView } from './SettingsView'

const settingsDoc = {
  groups: [{ key: 'recording', label: '录制', help: '改完需重启录制节点。' }, { key: 'safety', label: '安全', help: '' }],
  items: [
    { key: 'recording.fps', group: 'recording', label: '录制帧率', kind: 'int', length: 0, lo: 1, hi: 60, unit: 'Hz', labels: [], choices: [],
      live: false, restart: ['recorder'], help: '', value: 30, base: 30, overridden: false },
    { key: 'nodes.recorder.video_codec', group: 'recording', label: '视频编码', kind: 'choice', length: 0, lo: null, hi: null, unit: '',
      labels: [], choices: ['h264', 'h264_nvenc'], live: false, restart: ['recorder'], help: '', value: 'h264', base: 'h264', overridden: false },
    { key: 'nodes.recorder.record_force', group: 'recording', label: '录制六维力', kind: 'bool', length: 0, lo: null, hi: null, unit: '',
      labels: [], choices: [], live: false, restart: ['recorder'], help: '', value: true, base: true, overridden: false },
    { key: 'nodes.safety_supervisor.following_error_limit', group: 'safety', label: '跟随误差限值', kind: 'floats', length: 3, lo: 0, hi: 5,
      unit: 'mm', labels: ['X', 'Y', 'Z'], choices: [], live: true, restart: [], help: '', value: [0.1, 0.1, 0.1], base: [0.2, 0.2, 0.2], overridden: true },
  ],
  snapshots: [{ name: '插装-细调', mtime: 1764900000, keys: 4 }],
  overrides_file: '/cfg/overrides.yaml', overrides_enabled: true,
}
let calls: Array<{ method: string; path: string; body: unknown }>

beforeEach(() => {
  calls = []
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    const method = init?.method ?? 'GET'
    if (method !== 'GET') calls.push({ method, path: url.pathname, body: init?.body ? JSON.parse(String(init.body)) : null })
    const body = method === 'GET' && url.pathname === '/api/settings' ? settingsDoc : { success: true, message: '已保存：录制帧率；需重启生效：recorder' }
    return new Response(JSON.stringify(body), { status: 200 })
  }))
  vi.spyOn(window, 'confirm').mockReturnValue(true)
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig),
    telemetryLink: { ...useTelemetryStore.getState().telemetryLink, state: 'live' },
    native: {
      safety: { state: 1, age_s: 0.01 },
      arms: { hw_left: { online: true, loop_rate_hz: 50, age_s: 0.01 }, hw_right: { online: false, age_s: 0.01 } },
    },
  })
})

afterEach(() => {
  cleanup()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

describe('系统 Tab（新平台）', () => {
  it('页头不再有旧平台的快照 / 应用配置 / 确认安全态按钮', async () => {
    render(<MemoryRouter initialEntries={['/settings']}><SettingsView /></MemoryRouter>)
    await screen.findByText('mc600_hw_left')
    for (const text of ['保存硬件快照', '应用配置', '确认安全态', '选择硬件快照']) expect(screen.queryByText(text)).toBeNull()
    expect(screen.queryByText(/HAL/)).toBeNull()
  })

  it('节点表按驱动显示在线 / 离线 / 无数据', async () => {
    render(<MemoryRouter initialEntries={['/settings#nodes']}><SettingsView /></MemoryRouter>)
    const row = (node: string) => within(screen.getByText(node).closest('tr') as HTMLElement)
    await screen.findByText('mc600_hw_left')
    expect(row('mc600_hw_left').getByText('在线')).toBeInTheDocument()
    expect(row('mc600_hw_left').getByText(/50 Hz/)).toBeInTheDocument()
    expect(row('mc600_hw_right').getByText('离线')).toBeInTheDocument()
    expect(row('pgea_hw_left').getByText('无数据')).toBeInTheDocument()
    expect(screen.getByText('1 个异常')).toBeInTheDocument()
  })

  it('录制参数：改值后保存，只发改过的键；格式不对时不能保存', async () => {
    render(<MemoryRouter initialEntries={['/settings#storage']}><SettingsView /></MemoryRouter>)
    const input = await screen.findByLabelText('录制帧率')
    fireEvent.change(input, { target: { value: 'abc' } })
    expect(screen.getByText('保存 1 项').closest('button')).toBeDisabled()
    fireEvent.change(input, { target: { value: '20' } })
    fireEvent.click(screen.getByText('保存 1 项'))
    await waitFor(() => expect(calls).toContainEqual({ method: 'POST', path: '/api/settings', body: { changes: { 'recording.fps': 20 } } }))
    expect(await screen.findByText(/需重启生效：recorder/)).toBeInTheDocument()
  })

  it('U-05：枚举 / 开关参数用下拉选择，发出的是正确类型', async () => {
    render(<MemoryRouter initialEntries={['/settings#storage']}><SettingsView /></MemoryRouter>)
    const codec = await screen.findByLabelText('视频编码')
    expect(codec.tagName).toBe('SELECT')
    fireEvent.change(codec, { target: { value: 'h264_nvenc' } })
    const rec = screen.getByLabelText('录制六维力')
    expect(rec.tagName).toBe('SELECT')
    fireEvent.change(rec, { target: { value: 'false' } })
    fireEvent.click(screen.getByText('保存 2 项'))
    await waitFor(() => expect(calls).toContainEqual({ method: 'POST', path: '/api/settings',
      body: { changes: { 'nodes.recorder.video_codec': 'h264_nvenc', 'nodes.recorder.record_force': false } } }))
  })

  it('参数快照：保存、加载、删除走原生接口', async () => {
    render(<MemoryRouter initialEntries={['/settings#snapshots']}><SettingsView /></MemoryRouter>)
    await screen.findByText('插装-细调')
    fireEvent.change(screen.getByPlaceholderText(/快照名/), { target: { value: '新快照' } })
    fireEvent.click(screen.getByText('保存当前参数为快照'))
    fireEvent.click(screen.getByText('加载'))
    fireEvent.click(screen.getByText('删除'))
    await waitFor(() => expect(calls.map((c) => `${c.method} ${c.path}`)).toEqual([
      'POST /api/settings/snapshots', 'POST /api/settings/snapshots/%E6%8F%92%E8%A3%85-%E7%BB%86%E8%B0%83/load',
      'DELETE /api/settings/snapshots/%E6%8F%92%E8%A3%85-%E7%BB%86%E8%B0%83',
    ]))
    expect(calls[0].body).toEqual({ name: '新快照' })
  })

  it('安全参数卡在安全与力觉 Tab：向量逗号分隔，显示出厂值，可恢复出厂', async () => {
    render(<MemoryRouter initialEntries={['/settings#params-safety']}><SettingsView /></MemoryRouter>)
    const input = await screen.findByLabelText('跟随误差限值')
    const card = within(input.closest('table')!.parentElement as HTMLElement)
    expect(card.getByText('（出厂 0.2, 0.2, 0.2）')).toBeInTheDocument()
    fireEvent.change(input, { target: { value: '0.1, 0.2' } })
    expect(card.getByText(/格式不对：跟随误差限值/)).toBeInTheDocument()
    fireEvent.change(input, { target: { value: '0.1，0.2 0.3' } })
    fireEvent.click(card.getByText('保存 1 项'))
    // U-05：恢复出厂值先确认；取消则不发请求
    const confirm = vi.spyOn(window, 'confirm').mockReturnValueOnce(false).mockReturnValueOnce(true)
    fireEvent.click(card.getByText('本组恢复出厂值'))
    expect(confirm).toHaveBeenCalledWith(expect.stringContaining('跟随误差限值'))
    fireEvent.click(card.getByText('本组恢复出厂值'))
    await waitFor(() => expect(calls).toEqual([
      { method: 'POST', path: '/api/settings', body: { changes: { 'nodes.safety_supervisor.following_error_limit': [0.1, 0.2, 0.3] } } },
      { method: 'POST', path: '/api/settings/reset', body: { keys: ['nodes.safety_supervisor.following_error_limit'] } },
    ]))
  })
})
