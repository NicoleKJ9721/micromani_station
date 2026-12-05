/** B-35 第 4b 步：录制页的流程按钮跟随 safety_supervisor + 录制节点状态，全部走 8080 原生接口。 */
import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import * as api from '../api'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import type { NativeSnapshot } from '../api/nativeWire'
import RecordPage from './RecordPage'

let posts: Array<{ path: string; body: unknown }>
const recorder = (extra: Record<string, unknown> = {}) => ({ state_name: 'IDLE', writer_ready: true, dataset: 'demo_cam', task: '插装',
  dataset_root: '/data', saved_episodes: 2, total_frames: 600, frames: 0, elapsed_s: 0, measured_fps: 0, alignment_exceptions: 0,
  force_alarm_frames: 0, message: '', age_s: 0.05, ...extra })

function setSnap(state: number, rec: Record<string, unknown> = recorder()) {
  act(() => useTelemetryStore.setState({ native: { safety: { state, age_s: 0.01 }, recorder: rec } as NativeSnapshot }))
}

beforeEach(() => {
  posts = []
  vi.spyOn(api, 'fetchDatasets').mockResolvedValue([])
  vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = new URL(String(input))
    if ((init?.method ?? 'GET') !== 'GET') posts.push({ path: url.pathname, body: init?.body ? JSON.parse(String(init.body)) : null })
    return new Response(JSON.stringify({ success: true, message: 'ok' }), { status: 200 })
  }))
  vi.spyOn(window, 'confirm').mockReturnValue(true)
  useTelemetryStore.setState({ config: structuredClone(defaultConfig), telemetryLink: { ...useTelemetryStore.getState().telemetryLink, state: 'live' } })
  setSnap(1)
})
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals() })

const panel = () => within(screen.getByText('录制控制').closest('.ui-card') as HTMLElement)
const render_ = () => render(<MemoryRouter><RecordPage /></MemoryRouter>)

describe('录制页（新平台）', () => {
  it('推进按钮随状态变化：使能 → 开始遥操作 → 开始录制 → 停止录制 → 保存本条', async () => {
    render_()
    const expectStep = async (label: string, path: string) => {
      const btn = panel().getByRole('button', { name: label })
      fireEvent.click(btn)
      await waitFor(() => expect(posts.at(-1)?.path).toBe(path))
    }
    await expectStep('使能（两臂）', '/api/safety/arm')
    setSnap(2); await expectStep('开始遥操作', '/api/safety/start_teleop')
    setSnap(3); await expectStep('开始录制', '/api/safety/start_recording')
    setSnap(4, recorder({ state_name: 'RECORDING', frames: 300, elapsed_s: 10, measured_fps: 30 }))
    expect(panel().getByText('300')).toBeInTheDocument()
    await expectStep('停止录制', '/api/safety/stop_recording')
    setSnap(3, recorder({ state_name: 'PENDING', frames: 300, elapsed_s: 10, measured_fps: 30 }))
    expect(panel().getByRole('button', { name: '结束遥操作' })).toBeDisabled()
    await expectStep('保存本条', '/api/recorder/save')
  })

  it('录制节点未打开数据集时不能开始录制；切换数据集带名称与任务', async () => {
    setSnap(3, recorder({ writer_ready: false, dataset: '' }))
    render_()
    expect(panel().getByRole('button', { name: '开始录制' })).toBeDisabled()
    expect(panel().getAllByText(/先设定数据集/).length).toBeGreaterThan(0)
    fireEvent.change(panel().getByLabelText('数据集名'), { target: { value: 'insert_v1' } })
    fireEvent.change(panel().getByLabelText('任务描述'), { target: { value: '把方轴插入方孔' } })
    fireEvent.click(panel().getByRole('button', { name: '切换 / 新建数据集' }))
    await waitFor(() => expect(posts).toEqual([{ path: '/api/recorder/dataset', body: { name: 'insert_v1', task: '把方轴插入方孔' } }]))
  })

  it('录制中不能切换数据集；帧率低、对齐异常多、力超阈时给出提醒', () => {
    setSnap(4, recorder({ state_name: 'RECORDING', frames: 100, elapsed_s: 4, measured_fps: 25, alignment_exceptions: 30, force_alarm_frames: 5 }))
    render_()
    expect(panel().getByLabelText('数据集名')).toBeDisabled()
    expect(panel().getByText(/实测帧率 25.0 低于 30/)).toBeInTheDocument()
    expect(panel().getByText(/对齐异常 30%/)).toBeInTheDocument()
    expect(panel().getByText('5 帧力超提醒阈值')).toBeInTheDocument()
  })

  it('快捷键：空格推进、← 丢弃（确认后）、Esc 结束遥操作', async () => {
    setSnap(3, recorder({ state_name: 'PENDING', frames: 10 }))
    render_()
    fireEvent.keyDown(window, { key: 'ArrowLeft' })
    await waitFor(() => expect(posts.map((p) => p.path)).toEqual(['/api/recorder/discard']))
    setSnap(3)
    fireEvent.keyDown(window, { key: ' ' })
    await waitFor(() => expect(posts.map((p) => p.path)).toEqual(['/api/recorder/discard', '/api/safety/start_recording']))
    fireEvent.keyDown(window, { key: 'Escape' })
    await waitFor(() => expect(posts.at(-1)?.path).toBe('/api/safety/stop_teleop'))
    fireEvent.keyDown(window, { key: ' ', ctrlKey: true })
    expect(posts).toHaveLength(3)
  })
})
