/** B-35 五-E 第 3e 步：视觉 Tab 按 sides.yaml 的相机逐路显示 camera_node 状态、预览与 UVC 控件。 */
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import type { NativeConfig } from '../api/nativeWire'
import { SettingsView } from './SettingsView'

const nativeConfig = {
  operator_to_hw: { left: 'hw_right', right: 'hw_left' }, arms: {}, cameras: ['microscope', 'global'],
  camera_info: {
    microscope: { connected: true, device: '/dev/video2', width: 1920, height: 1080, fps: 30, record: true },
    global: { connected: true, device: 'sim', width: 640, height: 480, fps: 30, record: false },
  },
} as unknown as NativeConfig
const controls = {
  success: true, device: '/dev/video2', saved: { gain: 12 },
  controls: [
    { name: 'auto_exposure', type: 'menu', min: 0, max: 3, step: 1, default: 3, value: 3, inactive: false,
      menu: [{ value: 1, label: 'Manual Mode' }, { value: 3, label: 'Aperture Priority Mode' }] },
    { name: 'exposure_time_absolute', type: 'int', min: 1, max: 5000, step: 1, default: 157, value: 157, inactive: true, menu: [] },
    { name: 'gain', type: 'int', min: 0, max: 100, step: 1, default: 0, value: 12, inactive: false, menu: [] },
    { name: 'pan_speed', type: 'int', min: -1, max: 1, step: 1, default: 0, value: 0, inactive: false, read_only: true, menu: [] },
  ],
}
let calls: Array<{ path: string; body: unknown }>

beforeEach(() => {
  calls = []
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    if ((init?.method ?? 'GET') !== 'GET') calls.push({ path: url.pathname, body: init?.body ? JSON.parse(String(init.body)) : null })
    if (url.pathname === '/api/camera/global/controls') return new Response(JSON.stringify({ detail: '相机 global 是合成画面，没有控件' }), { status: 409 })
    if (url.pathname.startsWith('/api/camera/microscope/controls')) return new Response(JSON.stringify({ ...controls, message: '已下发并保存：gain=30' }), { status: 200 })
    return new Response('{}', { status: 404 })
  }))
  vi.spyOn(window, 'confirm').mockReturnValue(true)
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig), nativeConfig,
    native: {
      cameras: {
        microscope: { online: true, device: '/dev/video2', width: 1920, height: 1080, fps: 29.6, fps_target: 30, frames: 1200, reconnects: 1, error: '', age_s: 0.1 },
        global: { online: false, device: 'sim', fps: 0, fps_target: 30, frames: 0, reconnects: 3, error: '打不开设备', age_s: 0.1 },
      },
    },
  })
})

afterEach(() => {
  cleanup()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

const card = async (title: string) => within((await screen.findByText(title)).closest('.ui-card') as HTMLElement)

describe('视觉 Tab（新平台）', () => {
  it('按配置列出相机：状态、帧率、录制标记；显微相机默认打开预览，离线相机显示错误', async () => {
    render(<MemoryRouter initialEntries={['/settings#cameras']}><SettingsView /></MemoryRouter>)
    const micro = await card('显微相机 · microscope')
    expect(micro.getByText('在线')).toBeInTheDocument()
    expect(micro.getByText('录入数据集')).toBeInTheDocument()
    expect(micro.getByText('29.6 / 30 fps')).toBeInTheDocument()
    expect(micro.getByText('1200 · 1')).toBeInTheDocument()
    expect(micro.getByAltText('microscope 预览')).toHaveAttribute('src', expect.stringContaining('/api/camera/microscope/mjpeg'))
    const glob = await card('全局相机 · global')
    expect(glob.getByText('离线')).toBeInTheDocument()
    expect(glob.getByText('打不开设备')).toBeInTheDocument()
    expect(glob.getByText('sim（合成画面）')).toBeInTheDocument()
    fireEvent.click(glob.getByText('打开预览'))
    expect(glob.getByText('相机不在线，暂无画面。')).toBeInTheDocument()
    expect(screen.queryByText(/PICO-4 视觉推流/)).toBeNull()
  })

  it('读取 UVC 控件：受约束的控件禁用，只下发改过的项并保存；可恢复默认', async () => {
    render(<MemoryRouter initialEntries={['/settings#camera-microscope']}><SettingsView /></MemoryRouter>)
    const micro = await card('显微相机 · microscope')
    fireEvent.click(micro.getByText('读取相机控件'))
    expect(await micro.findByLabelText('exposure_time_absolute')).toBeDisabled()
    expect(micro.getByLabelText('pan_speed')).toBeDisabled()                 // U-05：只读控件（R-07 新增 read_only）
    expect(micro.getByText('（已保存）')).toBeInTheDocument()
    fireEvent.change(micro.getByLabelText('gain'), { target: { value: '30' } })
    fireEvent.click(micro.getByText('下发 1 项'))
    await waitFor(() => expect(calls[0]).toEqual({ path: '/api/camera/microscope/controls', body: { values: { gain: 30 }, save: true } }))
    expect(await micro.findByText(/已下发并保存：gain=30/)).toBeInTheDocument()
    fireEvent.click(micro.getByText('恢复默认'))
    await waitFor(() => expect(calls[1]).toEqual({ path: '/api/camera/microscope/controls/reset', body: null }))
  })

  it('合成画面相机读取控件时显示后端原因', async () => {
    render(<MemoryRouter initialEntries={['/settings#camera-global']}><SettingsView /></MemoryRouter>)
    const glob = await card('全局相机 · global')
    fireEvent.click(glob.getByText('读取相机控件'))
    expect(await glob.findByText('相机 global 是合成画面，没有控件')).toBeInTheDocument()
  })
})
