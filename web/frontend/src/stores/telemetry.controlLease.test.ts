import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import type { TelemetryFrame } from '../types'

let store: typeof import('./telemetry').useTelemetryStore
let time = 0
let fetchSpy: ReturnType<typeof vi.fn>

class Socket {
  static OPEN = 1
  static instances: Socket[] = []
  readyState = 1
  onopen: (() => void) | null = null
  onmessage: ((event: { data: string }) => void) | null = null
  onerror: (() => void) | null = null
  onclose: ((event: { code: number }) => void) | null = null
  send = vi.fn()
  close = vi.fn(() => { this.readyState = 3; this.onclose?.({ code: 1000 }) })
  url?: string
  constructor(url?: string) { this.url = url; Socket.instances.push(this) }
  emit(type: string, data: unknown) { this.onmessage?.({ data: JSON.stringify({ type, data }) }) }
}

function confirm(socket: Socket, status = 'active') {
  socket.emit('control_lease', { sessionId: 's1', status, renewalOwner: 'backend' })
}
async function live(socket: Socket, patch: Partial<TelemetryFrame> = {}) {
  socket.emit('telemetry', { ...store.getState().frame, wsOk: true, halOk: true, timestamp: Date.now(),
    motionAxisEnabled: { left: [true, true, true, true, true, true], right: [true, true, true, true, true, true] },
    forceStatus: { safety: { latched: false, canAcknowledge: true } }, ...patch })
  await vi.advanceTimersByTimeAsync(100)
}
const commands = () => fetchSpy.mock.calls.map(([url]) => new URL(String(url)).pathname).filter((path) => /\/api\/(motion|force|gripper|safety)\//.test(path))

beforeEach(async () => {
  vi.resetModules()
  vi.useFakeTimers()
  vi.stubEnv('MODE', 'development')
  time = 0
  vi.spyOn(performance, 'now').mockImplementation(() => time)
  window.sessionStorage.clear()
  Socket.instances = []
  vi.stubGlobal('WebSocket', Socket)
  fetchSpy = vi.fn().mockResolvedValue(new Response('{}', { status: 503 }))
  vi.stubGlobal('fetch', fetchSpy)
  store = (await import('./telemetry')).useTelemetryStore
})
afterEach(() => {
  store.getState().stopBackend()
  vi.clearAllTimers(); vi.useRealTimers(); vi.restoreAllMocks(); vi.unstubAllEnvs(); vi.unstubAllGlobals()
  window.sessionStorage.clear()
  window.history.replaceState({}, '', '/')
})


it('控制权冲突后不自动重试抢占', async () => {
  store.getState().startBackend()
  Socket.instances.at(-1)!.onclose?.({ code: 1008 })
  await vi.advanceTimersByTimeAsync(16_000)
  expect(Socket.instances).toHaveLength(1)
  expect(store.getState().controlLease.reason).toContain('另一页面持有控制权')
})


it('重连后从后端恢复中断片段，不自动新建或结束会话', async () => {
  store.getState().startBackend()
  const socket = Socket.instances.at(-1)!
  socket.emit('record_status', { active: true, recording: false, safetyInterrupted: true,
    datasetName: 'retained', task: 'recover', frameCount: 42 })
  expect(store.getState().recordSession).toMatchObject({ phase: 'interrupted', datasetName: 'retained', recorderFrameCount: 42 })
  expect(fetchSpy.mock.calls.some(([url]) => /\/record\/session\/(finish|create)/.test(String(url)))).toBe(false)
})

describe('真实前端控制租约（HTTP 与 WS 均为离线替身）', () => {
  it('ACK 也必须有新鲜租约，并保留显式操作者动作', async () => {
    store.getState().startBackend()
    const socket = Socket.instances.at(-1)!
    await live(socket, { forceStatus: { safety: { latched: true, canAcknowledge: true } } })
    store.getState().acknowledgeSafety()
    expect(commands()).toEqual([])
    confirm(socket)
    expect(commands()).toEqual([])
    store.getState().acknowledgeSafety()
    expect(commands()).toEqual(['/api/safety/ack'])
  })

  it('WS error 后的旧确认和正常遥测都不能复活旧连接', async () => {
    store.getState().startBackend()
    const socket = Socket.instances.at(-1)!
    await live(socket); confirm(socket)
    socket.onerror?.()
    confirm(socket)
    await live(socket)
    expect(socket.send).not.toHaveBeenCalled()
    expect(store.getState().controlLease.status).toBe('expired')
    expect(store.getState().telemetryLink.state).toBe('offline')
  })

})


