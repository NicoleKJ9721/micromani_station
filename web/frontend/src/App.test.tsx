import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, describe, expect, it, vi } from 'vitest'
import * as api from './api'
import App from './App'
import { LogPanel } from './components/LogPanel'
import { defaultConfig } from './data'
import { telemetryStaleAfterMs } from './hardwareStatus'
import { initialControlLease } from './stores/controlLease'
import { chartHistoryIntervalMs, uiFrameIntervalMs, useTelemetryStore } from './stores/telemetry'
import type { TelemetryFrame } from './types'
import { initialControlSafety } from './utils/controlSafety'

const initialFrame = structuredClone(useTelemetryStore.getState().frame)

/** Render the app and wait for the lazy route chunk to finish. */
async function renderApp() {
  render(<App />)
  await waitFor(
    () => {
      expect(document.querySelector('.app-shell')).toBeTruthy()
    },
    { timeout: 10000 },
  )
  await waitFor(
    () => {
      expect(
        document.querySelector(
          '.main-content .view-stack, .main-content .record-page, .main-content .hardware-settings-view, .main-content .hardware-dashboard-page',
        ),
      ).toBeTruthy()
    },
    { timeout: 10000 },
  )
}

afterEach(() => {
  cleanup()
  useTelemetryStore.getState().setDangerOverride(null)
  useTelemetryStore.getState().stopMock()
  useTelemetryStore.getState().stopBackend()
  useTelemetryStore.setState({
    config: structuredClone(defaultConfig),
    recording: false,
    controlSafety: initialControlSafety(),
    controlLease: initialControlLease(false),
    telemetryLink: { state: 'connecting', lastFrameReceivedAt: null },
    history: [],
    frame: {
      ...structuredClone(initialFrame),
      teleopHands: initialFrame.teleopHands.map((hand) => ({
        ...hand,
        connected: false,
        calibrated: false,
        openId: hand.side === 'left' ? defaultConfig.teleop.leftOpenId : defaultConfig.teleop.rightOpenId,
        deviceId: -1,
        pose: [0, 0, 0, 0, 0, 0],
        clutchPressed: false,
        gripperPressed: false,
        gripperGapMm: null,
        lastReadOk: false,
        message: 'logical teleop hand disconnected',
      })),
    },
  })
  window.localStorage.clear()
  window.history.pushState({}, '', '/')
  vi.useRealTimers()
  vi.restoreAllMocks()
  vi.unstubAllGlobals()
})

describe('AppStation M0 frontend', () => {
  it('renders the dashboard workbench', async () => {
    await renderApp()
    expect(screen.getByText('AppStation')).toBeInTheDocument()
    expect(screen.getByText('全局硬件状态')).toBeInTheDocument()
    // U-01：左栏硬件左臂，同时标出对应的操作者手（operator_to_hw）
    expect(screen.getByText('硬件左臂 · 操作者右手')).toBeInTheDocument()
    expect(screen.getByText('硬件右臂 · 操作者左手')).toBeInTheDocument()
    expect(screen.getAllByText('WS 30Hz').length).toBeGreaterThan(0)
    expect(screen.getAllByText('ROS 2').length).toBeGreaterThan(0)            // B-35：HAL → ROS 2
  })

  it('labels dashboard arm panels by their wrist camera side', async () => {
    const frame = structuredClone(useTelemetryStore.getState().frame)
    useTelemetryStore.setState({
      frame: {
        ...frame,
        cameras: frame.cameras.map((camera) => {
          if (camera.key === 'wrist_left') return { ...camera, label: 'Left Wrist Camera', health: 'ok' as const }
          if (camera.key === 'wrist_right') return { ...camera, label: 'Right Wrist Camera', health: 'ok' as const }
          return camera
        }),
      },
    })

    await renderApp()

    const armPanels = [...document.querySelectorAll<HTMLElement>('.arm-hardware-panel')]
    expect(armPanels).toHaveLength(2)
    expect(armPanels[0]).toHaveTextContent('Left Wrist Camera')
    expect(armPanels[1]).toHaveTextContent('Right Wrist Camera')
    const leftWristPanel = armPanels.find((panel) => panel.textContent?.includes('Left Wrist Camera'))
    const rightWristPanel = armPanels.find((panel) => panel.textContent?.includes('Right Wrist Camera'))
    expect(leftWristPanel).toBeTruthy()
    expect(rightWristPanel).toBeTruthy()
    expect(leftWristPanel!).toHaveTextContent('硬件左臂')
    expect(leftWristPanel!).not.toHaveTextContent('硬件右臂')
    expect(rightWristPanel!).toHaveTextContent('硬件右臂')
    expect(rightWristPanel!).not.toHaveTextContent('硬件左臂')
    // U-04：点左腕相机预览跳到“左腕相机”设置，不再反置
    fireEvent.click(leftWristPanel!.querySelector<HTMLElement>('.arm-camera-block .camera-preview')!)
    expect(window.location.hash).toBe('#camera-left')
  })

  it('renders all four camera previews (microscope, global, left/right wrist) on the main dashboard', async () => {
    await renderApp()

    const globalPanel = document.querySelector<HTMLElement>('.global-hardware-panel')
    expect(globalPanel).toBeTruthy()
    expect(globalPanel!.querySelector('.camera-preview-microscope')).toBeTruthy()
    expect(globalPanel!.querySelector('.camera-preview-global')).toBeTruthy()
    expect(document.querySelector('.arm-hardware-panel .camera-preview-wrist_left')).toBeTruthy()
    expect(document.querySelector('.arm-hardware-panel .camera-preview-wrist_right')).toBeTruthy()

    fireEvent.click(globalPanel!.querySelector<HTMLElement>('.camera-preview-microscope')!)
    expect(window.location.hash).toBe('#camera-microscope')
  })

  it('coalesces backend telemetry before committing UI frame and chart history updates', async () => {
    vi.useFakeTimers()

    class MockWebSocket {
      static OPEN = 1
      readyState = 1
      static instances: MockWebSocket[] = []
      readonly url: string
      onopen: ((event: Event) => void) | null = null
      onmessage: ((event: MessageEvent) => void) | null = null
      onclose: ((event: CloseEvent) => void) | null = null

      constructor(url: string) {
        this.url = url
        MockWebSocket.instances.push(this)
        window.setTimeout(() => {
          this.onopen?.(new Event('open'))
          this.onmessage?.({ data: JSON.stringify({ type: 'control_lease', data: {
            sessionId: 'frame-test', status: 'active', renewalOwner: 'backend',
          } }) } as MessageEvent)
        }, 0)
      }

      close() {
        this.onclose?.({ code: 1000 } as CloseEvent)
      }

      send() {}

      emitTelemetry(frame: TelemetryFrame) {
        this.onmessage?.({ data: JSON.stringify({ type: 'telemetry', data: frame }) } as MessageEvent)
      }
    }

    vi.stubGlobal('WebSocket', MockWebSocket)

    const baseFrame = structuredClone(useTelemetryStore.getState().frame)
    useTelemetryStore.setState({
      tick: 0,
      history: [],
      frame: {
        ...baseFrame,
        frameCount: 0,
        episodeCount: 0,
        recording: false,
        resource: { ...baseFrame.resource, wsHz: 30 },
      },
    })

    useTelemetryStore.getState().startBackend()
    await vi.advanceTimersByTimeAsync(0)
    const ws = MockWebSocket.instances[0]
    expect(ws).toBeTruthy()

    for (let frameCount = 1; frameCount <= 30; frameCount += 1) {
      ws.emitTelemetry({
        ...baseFrame,
        timestamp: Date.now(),
        elapsedSec: frameCount / 30,
        frameCount,
        episodeCount: 0,
        recording: false,
        resource: { ...baseFrame.resource, wsHz: 30 },
      })
      await vi.advanceTimersByTimeAsync(33)
    }

    await vi.advanceTimersByTimeAsync(uiFrameIntervalMs * 2)
    const state = useTelemetryStore.getState()
    expect(state.frame.frameCount).toBe(30)
    expect(state.tick).toBeGreaterThanOrEqual(10)
    expect(state.tick).toBeLessThan(30)
    expect(state.history.length).toBeGreaterThanOrEqual(6)
    expect(state.history.length).toBeLessThanOrEqual(Math.ceil((30 * 33) / chartHistoryIntervalMs) + 2)
    expect(state.history.length).toBeLessThan(state.tick)
    expect(state.telemetryLink.state).toBe('live')

    await vi.advanceTimersByTimeAsync(telemetryStaleAfterMs + 250)

    expect(useTelemetryStore.getState().telemetryLink.state).toBe('stale')
    expect(useTelemetryStore.getState().frame.wsOk).toBe(false)
  })

  it('renders the operator navigation in the requested order', async () => {
    await renderApp()
    const nav = screen.getByLabelText('主导航')
    const labels = within(nav).getAllByRole('link').map((link) => link.textContent)
    expect(labels).toEqual(['主页', '录制', '数据集', '设置'])
    // B-35：新平台后端暂无的三页保留在导航里但置灰、不可选中
    const disabled = Array.from(nav.querySelectorAll('[aria-disabled="true"]')).map((item) => item.textContent)
    expect(disabled).toEqual(['模型', '微调', '自动'])
  })

  it('keeps the global emergency stop available across pages', async () => {
    useTelemetryStore.setState((state) => ({
      config: { ...state.config, force: { ...state.config.force, source: 'nidaq' } },
    }))
    let resolveEmergency!: (value: Awaited<ReturnType<typeof api.emergencyStop>>) => void
    vi.spyOn(api, 'emergencyStop').mockImplementationOnce(() => new Promise((resolve) => {
      resolveEmergency = resolve
    }))
    const acknowledgeSpy = vi.spyOn(api, 'acknowledgeSafety')
    await renderApp()
    fireEvent.click(screen.getByRole('link', { name: '数据集' }))

    const emergencyButton = screen.getByRole('button', { name: '全局急停' })
    expect(emergencyButton).toBeInTheDocument()
    const dangerBeforeStop = useTelemetryStore.getState().frame.dangerIndex
    fireEvent.click(emergencyButton)

    expect(useTelemetryStore.getState().frame.dangerIndex).toBe(dangerBeforeStop)
    expect(useTelemetryStore.getState().controlSafety).toMatchObject({ emergencyRequested: true, emergencyPending: true })
    const resetButton = screen.getByRole('button', { name: '确认安全态' })
    expect(resetButton).toBeDisabled()
    fireEvent.click(resetButton)
    expect(acknowledgeSpy).not.toHaveBeenCalled()

    await act(async () => resolveEmergency({ success: true, message: 'ok' }))
    await waitFor(() => expect(resetButton).toBeEnabled())
    expect(emergencyButton).toHaveTextContent('安全锁定')
    fireEvent.click(resetButton)

    expect(resetButton).toBeDisabled()
    expect(useTelemetryStore.getState().controlSafety.emergencyRequested).toBe(true)
    await waitFor(() => expect(useTelemetryStore.getState().controlSafety.emergencyRequested).toBe(false))
    expect(acknowledgeSpy).toHaveBeenCalledTimes(1)
    expect(useTelemetryStore.getState().frame.forceStatus?.safety?.latched).toBe(false)
    expect(screen.queryByRole('button', { name: '确认安全态' })).not.toBeInTheDocument()
  })

  it('keeps the safety acknowledgement visible after a latched force trip is unloaded', async () => {
    await renderApp()
    // 固定反馈，避免 33ms 模拟帧在路由加载期间覆盖本用例的锁存事件。
    act(() => {
      useTelemetryStore.getState().stopMock()
      useTelemetryStore.setState((state) => ({
      frame: {
        ...state.frame,
        dangerIndex: 0.2,
        forceStatus: {
          source: 'hkvl_serial',
          safety: {
            latched: true,
            reason: 'left Fz stop threshold',
            canAcknowledge: true,
          },
        },
      },
      }))
    })

    expect(screen.getByRole('button', { name: '确认安全态' })).toBeInTheDocument()
    expect(screen.getByRole('button', { name: '全局急停' })).toHaveTextContent('安全锁定')
  })

  it('keeps the safety latch visible when acknowledgement is rejected', async () => {
    const acknowledgeSpy = vi.spyOn(api, 'acknowledgeSafety').mockRejectedValueOnce(
      new Error('双侧健康稳定时间不足 500 ms'),
    )
    useTelemetryStore.setState((state) => ({
      telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
      frame: {
        ...state.frame,
        wsOk: true,
        halOk: true,
        dangerIndex: 1.1,
        forceStatus: {
          source: 'hkvl_serial',
          safety: {
            latched: true,
            reason: 'left Fz stop threshold',
            canAcknowledge: true,
          },
        },
      },
    }))

    useTelemetryStore.getState().acknowledgeSafety()

    await waitFor(() => {
      expect(acknowledgeSpy).toHaveBeenCalledTimes(1)
      expect(useTelemetryStore.getState().frame.dangerIndex).toBe(1.1)
      expect(useTelemetryStore.getState().frame.forceStatus?.safety?.latched).toBe(true)
      expect(useTelemetryStore.getState().controlSafety.acknowledging).toBe(false)
      expect(useTelemetryStore.getState().logs.at(-1)?.msg).toContain('500 ms')
    })
  })

  it('navigates to the record workflow', async () => {
    await renderApp()
    fireEvent.click(screen.getByRole('link', { name: '录制' }))
    await act(async () => { await vi.dynamicImportSettled() })
    expect(within(screen.getByRole('main')).getByText('相机预览')).toBeInTheDocument()
    expect(screen.getByText('运动与力觉监看')).toBeInTheDocument()
    expect(screen.getByText('录制控制')).toBeInTheDocument()
    expect(screen.getByText('切换 / 新建数据集')).toBeInTheDocument()
    expect(screen.getByText('力觉安全监控')).toBeInTheDocument()
    expect(document.querySelector('.record-camera-placeholder-wrist_left')).toBeTruthy()
    expect(document.querySelector('.record-camera-placeholder-wrist_right')).toBeTruthy()
  })

  it('shows current-session recording history and opens the dataset page', async () => {
    window.history.pushState({}, '', '/record')
    useTelemetryStore.setState((state) => ({
      recordSession: {
        ...state.recordSession,
        episodeHistory: [
          {
            index: 7,
            frameCount: 321,
            durationS: 10.7,
            status: 'ok',
            maxForceLeft: 2.1,
            maxForceRight: 2.3,
            lateFrames: 0,
            cameraDrops: { global: 0, wristLeft: 0, wristRight: 0 },
          },
        ],
      },
    }))
    await renderApp()

    expect(screen.getByText('#007')).toBeInTheDocument()
    expect(screen.getByText('321 帧 / 10.7s')).toBeInTheDocument()
    expect(screen.getByText('OK')).toBeInTheDocument()

    fireEvent.click(screen.getByRole('button', { name: '查看全部 ->' }))

    expect(await screen.findByText('数据集质检 Dataset')).toBeInTheDocument()
  })

  it('marks dashboard PICO hand status from the native snapshot (B-35)', async () => {
    const t = Date.now() / 1000
    useTelemetryStore.setState((state) => ({
      telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
      frame: { ...state.frame, wsOk: true },
      native: {
        t,
        safety: { state: 2, active_faults: [], last_estop_source: '', age_s: 0.01 },
        xr: { connected: true, battery_percent: 80, left: { tracked: true }, right: { tracked: false }, age_s: 0.01 },
        teleop: { gear: 1, clutch_engaged: [false, false], blocker: ['', ''], age_s: 0.01 },
        grippers: { hw_left: { online: true, initialized: true, enabled: true, opening_mm: 6.5, temperature_c: 32,
          thermal_state: 0, force_percent: 20, age_s: 0.01 } },
      },
    }))

    await renderApp()

    // 硬件左臂 = 操作者右手：右手柄未追踪 → 注意
    const leftPanel = screen.getByText('硬件左臂 · 操作者右手').closest('section')
    const teleopChip = leftPanel?.querySelector<HTMLElement>('.device-chip-row button:last-child')
    expect(teleopChip).toHaveClass('device-chip-warn')
    expect(teleopChip).toHaveTextContent('未追踪')
    const gripperChip = Array.from(leftPanel?.querySelectorAll<HTMLElement>('.device-chip-row button') ?? [])
      .find((chip) => chip.textContent?.includes('夹爪'))
    expect(gripperChip).toHaveClass('device-chip-ok')
    expect(gripperChip).toHaveTextContent('6.5mm · 32℃')
    expect(screen.getByText('PICO 4 遥操作')).toBeInTheDocument()
    expect(screen.queryByText('HalServer.exe')).toBeNull()
    expect(screen.queryByText(/Omega\.7/)).toBeNull()
  })

  it('does not expose origin capture from the record workflow store', async () => {
    expect(useTelemetryStore.getState()).not.toHaveProperty('captureRecordMotionOrigin')
  })

  it('does not skip reset from a repeated Space shortcut after saving', async () => {
    window.history.pushState({}, '', '/record')
    await renderApp()
    useTelemetryStore.setState((state) => ({
      recording: false,
      recordSession: {
        ...state.recordSession,
        phase: 'resetting',
        phaseStartedAt: Date.now(),
        latestQualityReport: null,
      },
    }))

    fireEvent.keyDown(window, { key: ' ', repeat: true })

    expect(useTelemetryStore.getState().recordSession.phase).toBe('resetting')
    expect(useTelemetryStore.getState().recording).toBe(false)
  })

  it('does not bind F12 to emergency stop', async () => {
    await renderApp()
    fireEvent.keyDown(window, { key: 'F12' })
    expect(screen.queryByText('安全恢复确认')).not.toBeInTheDocument()
    expect(useTelemetryStore.getState().frame.dangerIndex).not.toBe(1.1)
  })

  it('renders the dataset quality review workbench', async () => {
    await renderApp()
    fireEvent.click(screen.getByRole('link', { name: '数据集' }))
    await waitFor(() => {
      expect(screen.getByText('数据集质检 Dataset')).toBeInTheDocument()
    })
    expect(screen.getByText('同步视频检查')).toBeInTheDocument()
    // U-01：数据集页与总览 / 录制页同一排法，标题写明硬件臂与操作者手
    expect(screen.getByText('硬件左臂 · 操作者右手 轨迹')).toBeInTheDocument()
    expect(screen.getByText('硬件右臂 · 操作者左手 轨迹')).toBeInTheDocument()
    expect(screen.getByText('硬件左臂 · 操作者右手 力觉曲线')).toBeInTheDocument()
    expect(screen.getByText('硬件右臂 · 操作者左手 力觉曲线')).toBeInTheDocument()
    // U-06：质检区不再是写死的绿勾
    expect(screen.queryByText('三路相机与状态帧同步')).not.toBeInTheDocument()
    expect(document.querySelector('[aria-label="质检结果"]')).toBeTruthy()
    expect(document.querySelector('[aria-label="质检结果"]')!.textContent).toMatch(/质检结论|没有质检结论/)
  })

  it('opens focused hardware settings from dashboard module buttons', async () => {
    await renderApp()
    const motionButton = document.querySelector<HTMLButtonElement>('.arm-hardware-panel .device-chip-row button')
    expect(motionButton).toBeTruthy()
    fireEvent.click(motionButton!)
    expect(window.location.pathname).toBe('/settings')
    expect(window.location.hash).toBe('#motion-left')
    await waitFor(() => {
      expect(screen.getByText('MC600 · 硬件左臂')).toBeInTheDocument()       // B-35：运动 Tab 改为新平台卡片
    })
    expect(screen.getByText('手动控制', { selector: 'strong' })).toBeInTheDocument()
  })

  it('global status bar shows PICO 4 from the native snapshot (B-35)', async () => {
    await renderApp()
    const statusBar = document.querySelector<HTMLElement>('.status-bar')
    expect(statusBar).toBeTruthy()
    await waitFor(() => expect(statusBar).toHaveTextContent('PICO 4 未连接'))
    expect(statusBar).not.toHaveTextContent('10.90.129.166')                 // 不再显示旧平台的 ADB 地址
    act(() => {
      useTelemetryStore.setState((state) => ({
        telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
        frame: { ...state.frame, wsOk: true },
        native: { xr: { connected: true, battery_percent: -1, left: { tracked: true }, right: { tracked: true }, age_s: 0.01 } },
      }))
    })
    await waitFor(() => expect(statusBar).toHaveTextContent('PICO 4 已连接'))
  })

  it('only keeps camera grid overlays on the global preview', async () => {
    await renderApp()
    const globalFrame = document.querySelector<HTMLElement>('.camera-frame-global')
    const leftWristFrame = document.querySelector<HTMLElement>('.camera-frame-wrist_left')
    const rightWristFrame = document.querySelector<HTMLElement>('.camera-frame-wrist_right')

    expect(globalFrame?.querySelector('.camera-grid')).toBeTruthy()
    expect(globalFrame?.querySelector('.camera-reticle')).toBeTruthy()
    expect(leftWristFrame?.querySelector('.camera-grid')).toBeNull()
    expect(leftWristFrame?.querySelector('.camera-reticle')).toBeNull()
    expect(rightWristFrame?.querySelector('.camera-grid')).toBeNull()
    expect(rightWristFrame?.querySelector('.camera-reticle')).toBeNull()
  })

  it('shows millisecond timestamps and full native diagnostic messages in the log panel', async () => {
    useTelemetryStore.setState({
      logPanelOpen: true,
      logs: [
        {
          id: 9001,
          ts: Date.UTC(2026, 4, 19, 14, 18, 46, 827),
          channel: '[HAL]',
          level: 'INFO',
          msg: 'component=TELEOP event=teleop_status seq=9001 monoMs=42 session_id=test op_id=- sideMap=left->right raw=[X:0.001] reqPulse=[X:9] emitPulse=[X:8] filtered=[X:1.6]',
        },
      ],
    })

    render(<LogPanel />)

    fireEvent.click(screen.getByRole('button', { name: '显示诊断日志' }))
    expect(screen.getByText((text) => text.endsWith('.827'))).toBeInTheDocument()
    expect(screen.getByText(/event=teleop_status/)).toHaveAttribute(
      'title',
      'component=TELEOP event=teleop_status seq=9001 monoMs=42 session_id=test op_id=- sideMap=left->right raw=[X:0.001] reqPulse=[X:9] emitPulse=[X:8] filtered=[X:1.6]',
    )
  })

  it('filters teleop Roll diagnostics from quick log panel presets', async () => {
    useTelemetryStore.setState({
      logPanelOpen: true,
      logs: [
        {
          id: 9001,
          ts: Date.UTC(2026, 4, 19, 14, 18, 46, 827),
          channel: '[HAL]',
          level: 'INFO',
          msg: 'component=TELEOP event=teleop_axis_trace seq=9001 monoMs=42 session_id=test op_id=- source=left target=right axis=Roll rawPose=[Roll:12.5] rawDelta=[Roll:0.5]',
        },
        {
          id: 9002,
          ts: Date.UTC(2026, 4, 19, 14, 18, 47, 827),
          channel: '[HAL]',
          level: 'INFO',
          msg: 'component=TELEOP event=teleop_axis_trace seq=9002 monoMs=43 session_id=test op_id=- source=left target=right axis=X rawPose=[X:0.001] rawDelta=[X:0.001]',
        },
      ],
    })

    render(<LogPanel />)

    fireEvent.click(screen.getByRole('button', { name: '显示诊断日志' }))
    fireEvent.click(screen.getByRole('button', { name: '日志筛选' }))
    expect(screen.getByText(/axis=Roll/)).toBeInTheDocument()
    expect(screen.getByText(/axis=X/)).toBeInTheDocument()

    fireEvent.click(screen.getByRole('button', { name: 'Roll' }))

    expect(screen.getByText(/axis=Roll/)).toBeInTheDocument()
    expect(screen.queryByText(/axis=X/)).not.toBeInTheDocument()
  })

})
