import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { defaultConfig } from '../data'
import type { TelemetryFrame } from '../types'

let store: typeof import('./telemetry').useTelemetryStore
let requests: Array<{ path: string; resolve: (response: Response) => void; reject: (error: Error) => void }>

class OfflineSocket {
  static OPEN = 1
  readyState = 1
  send = vi.fn()
  static instances: OfflineSocket[] = []
  onopen: (() => void) | null = null
  onmessage: ((event: { data: string }) => void) | null = null
  onerror: (() => void) | null = null
  onclose: ((event: { code: number }) => void) | null = null
  constructor() { OfflineSocket.instances.push(this) }
  close() {}
  emit(frame: TelemetryFrame) { this.onmessage?.({ data: JSON.stringify({ type: 'telemetry', data: frame }) }) }
}

async function settle() { await vi.advanceTimersByTimeAsync(0) }
async function respond(index: number, body: unknown = { ok: true }, status = 200) {
  requests[index].resolve(new Response(JSON.stringify(body), { status, headers: { 'Content-Type': 'application/json' } }))
  await settle()
}
function liveFrame(patch: Partial<TelemetryFrame> = {}): TelemetryFrame {
  return { ...store.getState().frame, timestamp: Date.now(), wsOk: true, halOk: true,
    motionAxisEnabled: { left: [true, true, true, true, true, true], right: [true, true, true, true, true, true] },
    motionEnabled: { left: true, right: true },
    forceStatus: { safety: { latched: false, canAcknowledge: true } }, ...patch }
}
async function connect() {
  store.getState().startBackend()
  await settle()
  const socket = OfflineSocket.instances.at(-1)!
  socket.onmessage?.({ data: JSON.stringify({ type: 'control_lease', data: { sessionId: 'safety-test', renewalOwner: 'backend', status: 'active' } }) })
  socket.emit(liveFrame())
  await vi.advanceTimersByTimeAsync(100)
  return socket
}

beforeEach(async () => {
  vi.resetModules()
  vi.useFakeTimers()
  vi.stubEnv('MODE', 'development')
  window.sessionStorage.clear()
  requests = []
  OfflineSocket.instances = []
  vi.stubGlobal('WebSocket', OfflineSocket)
  vi.stubGlobal('fetch', vi.fn((input: RequestInfo | URL) => {
    const path = new URL(String(input)).pathname
    if (path === '/api/settings') return Promise.resolve(new Response(JSON.stringify(defaultConfig)))
    if (path === '/api/settings/snapshots') return Promise.resolve(new Response('[]'))
    if (path === '/api/config') return Promise.resolve(new Response('{}', { status: 404 }))   // 原生配置（B-35）：测试里不提供
    if (path === '/api/hardware/status') return Promise.resolve(new Response('{}'))
    if (path === '/api/pico/network/auto-configure') return Promise.resolve(new Response(JSON.stringify({ ok: true, data: { config: defaultConfig, network: {} } })))
    return new Promise<Response>((resolve, reject) => requests.push({ path, resolve, reject }))
  }))
  store = (await import('./telemetry')).useTelemetryStore
  store.setState({ frame: liveFrame(), telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
    // 本组覆盖 HTTP/急停时序，未建 WS 的用例显式提供已确认租约夹具。
    controlLease: { required: true, status: 'active', sessionId: 'safety-test', expiresAt: performance.now() + 2500, reason: '' },
  })
})

afterEach(() => {
  store.getState().stopBackend()
  vi.clearAllTimers()
  vi.useRealTimers()
  vi.unstubAllEnvs()
  vi.unstubAllGlobals()
  window.sessionStorage.clear()
})

describe('真实 HTTP 分支的急停保护（全部网络隔离）', () => {
  it('急停发送失败保留门闩且不伪造已停反馈，仍能再次急停', async () => {
    const frame = store.getState().frame
    store.getState().triggerEmergencyStop()
    expect(store.getState().frame).toBe(frame)
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
    expect(requests.map((request) => request.path)).toEqual(['/api/safety/estop'])
    requests[0].reject(new Error('连接失败'))
    await settle()
    expect(store.getState().controlSafety).toMatchObject({ emergencyRequested: true, emergencyPending: false, emergencyError: expect.stringContaining('连接失败') })
    store.setState({ telemetryLink: { state: 'offline', lastFrameReceivedAt: null } })
    store.getState().triggerEmergencyStop()                                   // 网关离线也照样再发
    expect(requests.map((request) => request.path)).toEqual(['/api/safety/estop', '/api/safety/estop'])
    await respond(1, { success: true, message: '已急停' })
  })

  it('急停请求失败后的页面重新初始化仍保留急停意图', async () => {
    store.getState().triggerEmergencyStop()
    requests[0].reject(new Error('连接失败'))
    await settle()
    vi.resetModules()
    const reloadedStore = (await import('./telemetry')).useTelemetryStore
    expect(reloadedStore.getState().controlSafety.emergencyRequested).toBe(true)
  })

  it('显示订阅异常不能阻止急停网络请求', async () => {
    const unsubscribe = store.subscribe(() => { throw new Error('显示订阅失败') })
    expect(() => store.getState().triggerEmergencyStop()).toThrow('显示订阅失败')
    unsubscribe()
    expect(requests[0].path).toBe('/api/safety/estop')
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
    await respond(0)
  })
  it('急停请求超时显示未确认，并保持禁止运动', async () => {
    store.getState().triggerEmergencyStop()
    await vi.advanceTimersByTimeAsync(5_001)
    expect(store.getState().controlSafety).toMatchObject({ emergencyPending: false, emergencyRequested: true, emergencyError: expect.stringContaining('超时') })
  })

  it('HTTP 200 的业务拒绝不会被当作急停成功', async () => {
    store.getState().triggerEmergencyStop()
    await respond(0, { success: false, message: 'HAL 未接受' })
    expect(store.getState().controlSafety.emergencyError).toContain('HAL 未接受')
  })

  it('安全确认响应成功但始终没有解除反馈时允许重新核验', async () => {
    store.getState().triggerEmergencyStop()
    await respond(0)
    store.getState().acknowledgeSafety()
    await respond(1)
    await vi.advanceTimersByTimeAsync(5_001)
    expect(store.getState().controlSafety).toMatchObject({ emergencyRequested: true, acknowledging: false, emergencyError: expect.stringContaining('未获得安全解除反馈') })
  })

  it('旧确认响应不能解除较新的急停', async () => {
    store.getState().triggerEmergencyStop()
    await respond(0)
    store.getState().acknowledgeSafety()
    expect(requests[1].path).toBe('/api/safety/ack')
    store.getState().triggerEmergencyStop()
    await respond(1)
    expect(store.getState().controlSafety).toMatchObject({ emergencyRequested: true, acknowledging: false, acknowledgeAfterFrame: null })
    await respond(2)
  })

  it('确认成功仍等待后续明确未锁存的遥测；保留未知轴且不自动使能', async () => {
    const socket = await connect()
    socket.emit(liveFrame({ forceStatus: { safety: { latched: true, canAcknowledge: true } } }))
    store.getState().acknowledgeSafety()
    await respond(0)
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
    expect(store.getState().frame.forceStatus?.safety?.latched).toBe(true)
    socket.emit(liveFrame({ motionAxisEnabled: { left: [false, false, false, false, false, false], right: [false, false, null, null, null, null] } }))
    expect(store.getState().controlSafety.emergencyRequested).toBe(false)
    expect(store.getState().frame.motionAxisEnabled.right[2]).toBeNull()
    expect(requests.map((request) => request.path)).toEqual(['/api/safety/ack'])
  })

  it('R-01：后端锁存在别处（其他页面 / 命令行）确认解除后，本页同步释放急停意图', async () => {
    const socket = await connect()
    socket.emit(liveFrame({ forceStatus: { safety: { latched: true, canAcknowledge: true } } }))
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
    expect(window.sessionStorage.getItem('appstation.emergencyRequested.v1')).toBe('1')
    socket.emit(liveFrame())
    await vi.advanceTimersByTimeAsync(100)
    expect(store.getState().controlSafety.emergencyRequested).toBe(false)
    expect(window.sessionStorage.getItem('appstation.emergencyRequested.v1')).toBeNull()
    expect(requests.map((request) => request.path)).toEqual([])
  })

  it('R-01：本页急停尚未见到后端锁存时，未锁存帧不会自动释放意图', async () => {
    const socket = await connect()
    store.getState().triggerEmergencyStop()
    await respond(0)
    socket.emit(liveFrame())
    await vi.advanceTimersByTimeAsync(100)
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
  })

  it('R-01：原生后端未锁存时确认安全态只做本地核验，不再调后端 ack（避免刷新后死锁）', async () => {
    window.sessionStorage.setItem('appstation.emergencyRequested.v1', '1')
    vi.resetModules()
    store = (await import('./telemetry')).useTelemetryStore
    store.setState({ frame: liveFrame(), telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
      controlLease: { required: false, status: 'active', sessionId: null, expiresAt: null, reason: '' },
      native: { safety: { state: 1, age_s: 0.01 } } })
    expect(store.getState().controlSafety.emergencyRequested).toBe(true)
    store.getState().acknowledgeSafety()
    expect(store.getState().controlSafety.emergencyRequested).toBe(false)
    expect(window.sessionStorage.getItem('appstation.emergencyRequested.v1')).toBeNull()
    expect(requests.map((request) => request.path)).toEqual([])
  })

  it('自动运行的迟到启动响应不能覆盖停止', async () => {
    store.getState().setAutoRunning(true)
    store.getState().setAutoRunning(false)
    await respond(1)
    await respond(0)
    expect(store.getState().autoRunning).toBe(false)
  })

})
