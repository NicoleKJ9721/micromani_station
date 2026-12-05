import { act, cleanup, render, screen } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { MemoryRouter } from 'react-router-dom'
import * as api from '../api'
import { defaultConfig } from '../data'
import { useTelemetryStore } from '../stores/telemetry'
import { initialControlSafety } from '../utils/controlSafety'
import { SettingsView } from './SettingsView'

const initialFrame = structuredClone(useTelemetryStore.getState().frame)
const snapshotActions = {
  applyParameterSnapshot: useTelemetryStore.getState().applyParameterSnapshot,
  deleteParameterSnapshot: useTelemetryStore.getState().deleteParameterSnapshot,
}

beforeEach(() => {
  vi.spyOn(api, 'fetchMotionOrigin').mockResolvedValue({ ok: true, data: { origin: defaultConfig.motion.origin } })
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig), frame: structuredClone(initialFrame),
    history: [], logs: [], parameterSnapshots: [],
    controlSafety: initialControlSafety(),
    telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
    ...snapshotActions,
  })
})

afterEach(() => {
  cleanup()
  vi.useRealTimers()
  vi.restoreAllMocks()
  useTelemetryStore.setState(snapshotActions)
  window.localStorage.clear()
})

async function show(hash: string) {
  await act(async () => {
    render(<MemoryRouter initialEntries={['/settings#' + hash]}><SettingsView /></MemoryRouter>)
  })
}

describe('设置迁移回归', () => {
  it.each([['teleop-pico', '遥操作'], ['params-gripper', '遥操作'], ['cameras', '视觉'], ['force-grippers', '安全与力觉'],
    ['memory', '运动控制'], ['nodes', '系统连接']])('%s hash 打开 %s Tab 并挂载对应面板', async (hash, tab) => {
    await show(hash)
    expect(screen.getByRole('tab', { name: tab })).toHaveAttribute('aria-selected', 'true')
    expect(document.getElementById(hash)).not.toBeNull()
  })

  it('移除开机回工作原点设置', async () => {
    await show('hal')
    expect(screen.queryByText('开机回工作原点')).not.toBeInTheDocument()
    expect(useTelemetryStore.getState().config.motion).not.toHaveProperty('homeOnStartup')
  })

})
