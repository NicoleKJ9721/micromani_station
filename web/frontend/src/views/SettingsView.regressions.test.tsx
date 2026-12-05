import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react'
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

function deferred<T = unknown>() {
  let resolve!: (value: T) => void
  let reject!: (error: Error) => void
  const promise = new Promise<T>((finish, fail) => { resolve = finish; reject = fail })
  return { promise, resolve, reject }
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

function returnButton(side: 'left' | 'right') {
  return within(document.getElementById(`teleop-${side}`)!).getByRole('button', { name: '回工作原点' })
}

describe('设置迁移回归', () => {
  it('遥测断开后不再显示旧的物理状态，恢复后区分未知、在线和离线', async () => {
    const report = (live: boolean, physicalConnected: boolean | null) => {
      useTelemetryStore.setState((state) => ({
        telemetryLink: { state: live ? 'live' : 'offline', lastFrameReceivedAt: Date.now() },
        frame: { ...state.frame, wsOk: live, halOk: live, teleopHands: state.frame.teleopHands.map(
          (hand) => ({ ...hand, connected: false, physicalConnected }),
        ) },
      }))
    }
    report(false, false)
    await show('teleop-left')
    const card = document.getElementById('teleop-left')!
    for (const [live, physical] of [[false, false], [false, true], [true, null]] as const) {
      await act(async () => report(live, physical))
      expect(card).toHaveTextContent('物理状态未知')
      expect(card).not.toHaveTextContent('物理离线')
      expect(card).not.toHaveTextContent('连接失败')
      expect(card).not.toHaveTextContent('物理在线')
    }
    await act(async () => report(true, true))
    expect(card).toHaveTextContent('逻辑未连接 · 物理在线')
    await act(async () => report(true, false))
    expect(card).toHaveTextContent('主手物理离线')
  })

  it('主手后台连接在物理反馈到达后解除等待，后续掉线仍可断开', async () => {
    const connect = vi.spyOn(api, 'connectTeleopHand').mockResolvedValue({
      data: { connected: true, backgroundSync: true, physicalConnected: false },
    })
    useTelemetryStore.setState((state) => ({
      config: { ...state.config, teleop: { ...state.config.teleop, homeBeforeStart: false } },
    }))
    await show('teleop-left')
    const left = within(document.getElementById('teleop-left')!)
    await act(async () => { fireEvent.click(left.getByRole('button', { name: '连接主手' })) })
    expect(connect).toHaveBeenCalledWith('left')
    expect(left.getByRole('button', { name: '断开主手' })).toBeDisabled()

    await act(async () => {
      useTelemetryStore.setState((state) => ({ frame: {
        ...state.frame,
        teleopHands: state.frame.teleopHands.map((hand) => hand.side === 'left' ? { ...hand, connected: true } : hand),
      } }))
    })
    expect(left.getByRole('button', { name: '断开主手' })).toBeEnabled()

    await act(async () => {
      useTelemetryStore.setState((state) => ({ frame: {
        ...state.frame,
        teleopHands: state.frame.teleopHands.map((hand) => hand.side === 'left' ? { ...hand, connected: false } : hand),
      } }))
    })
    expect(left.getByRole('button', { name: '断开主手' })).toBeEnabled()
  })

  it.each(['resolve', 'reject'] as const)('回原点跨 Tab 防重入，并在 %s 后释放双方按钮', async (outcome) => {
    const request = deferred()
    const returnOrigin = vi.spyOn(api, 'returnMotionOriginSide').mockReturnValueOnce(request.promise).mockResolvedValue({ ok: true })
    useTelemetryStore.setState((state) => ({ frame: {
      ...state.frame, motionEnabled: { left: true, right: true },
      motionAxisEnabled: { left: Array(6).fill(true), right: Array(6).fill(true) },
    } }))
    await show('teleop-left')
    fireEvent.click(returnButton('left'))
    fireEvent.click(returnButton('left'))
    fireEvent.click(returnButton('right'))
    expect(returnOrigin).toHaveBeenCalledTimes(1)
    expect(returnButton('left')).toBeDisabled()
    expect(returnButton('right')).toBeDisabled()
    fireEvent.click(screen.getByRole('tab', { name: '系统连接' }))
    fireEvent.click(screen.getByRole('tab', { name: '遥操作' }))
    expect(returnButton('left')).toBeDisabled()
    expect(returnButton('right')).toBeDisabled()
    fireEvent.click(returnButton('right'))
    expect(returnOrigin).toHaveBeenCalledTimes(1)
    await act(async () => {
      if (outcome === 'resolve') request.resolve({ ok: true })
      else request.reject(new Error('HAL refused'))
    })
    expect(returnButton('left')).toBeEnabled()
    expect(returnButton('right')).toBeEnabled()
    if (outcome === 'reject') {
      expect(useTelemetryStore.getState().logs.some((log) => log.level === 'ERROR' && log.msg.includes('HAL refused'))).toBe(true)
    }
    await act(async () => { fireEvent.click(returnButton('right')) })
    expect(returnOrigin).toHaveBeenLastCalledWith('left')
    expect(returnOrigin).toHaveBeenCalledTimes(2)
  })

  it.each(['teleop', 'pico', 'teleop-left', 'teleop-right'])('%s hash 挂载对应的视觉或主手面板', async (hash) => {
    await show(hash)
    const isPico = hash === 'teleop' || hash === 'pico'
    expect(screen.getByRole('tab', { name: isPico ? '视觉' : '遥操作' })).toHaveAttribute('aria-selected', 'true')
    expect(document.getElementById(isPico ? 'teleop' : hash)).not.toBeNull()
  })

  it('移除开机回工作原点设置', async () => {
    await show('hal')
    expect(screen.queryByText('开机回工作原点')).not.toBeInTheDocument()
    expect(useTelemetryStore.getState().config.motion).not.toHaveProperty('homeOnStartup')
  })

})
