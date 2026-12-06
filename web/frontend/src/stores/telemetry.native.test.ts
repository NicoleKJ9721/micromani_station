/** T-04：原生快照不再每拍单独提交——连续量随 frame 合并、≤10 Hz；离散状态（安全 / 录制）一变立即提交。 */
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'

let store: typeof import('./telemetry').useTelemetryStore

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
}

const snap = (state: number, x: number) => JSON.stringify({
  t: x, safety: { state, active_faults: [], age_s: 0.01 },
  arms: { hw_left: { online: true, age_s: 0.01, cmd_pos: [x, 0, 0, 0, 0, 0] } },
  recorder: { state_name: 'IDLE', age_s: 0.01 },
})

beforeEach(async () => {
  vi.resetModules()
  vi.useFakeTimers()
  vi.stubEnv('MODE', 'development')
  window.sessionStorage.clear()
  OfflineSocket.instances = []
  vi.stubGlobal('WebSocket', OfflineSocket)
  vi.stubGlobal('fetch', vi.fn(() => Promise.resolve(new Response('{}', { status: 404 }))))
  store = (await import('./telemetry')).useTelemetryStore
})

afterEach(() => {
  store.getState().stopBackend()
  vi.clearAllTimers()
  vi.useRealTimers()
  vi.unstubAllEnvs()
  vi.unstubAllGlobals()
})

describe('原生快照提交节流（T-04）', () => {
  it('20 Hz 连续量最多 10 Hz 提交；急停等离散状态立即提交', async () => {
    store.getState().startBackend()
    await vi.advanceTimersByTimeAsync(0)
    const ws = OfflineSocket.instances.at(-1)!
    ws.onopen?.()
    let nativeCommits = 0
    const unsub = store.subscribe((s, prev) => { if (s.native !== prev.native) nativeCommits += 1 })
    for (let i = 0; i < 20; i += 1) {                     // 1 s、20 份快照
      ws.onmessage?.({ data: snap(2, i) })
      await vi.advanceTimersByTimeAsync(50)
    }
    expect(nativeCommits).toBeGreaterThanOrEqual(5)
    expect(nativeCommits).toBeLessThanOrEqual(11)         // 首份（离散键初始化）+ ≤10 Hz
    nativeCommits = 0
    ws.onmessage?.({ data: snap(5, 99) })                  // 急停锁存：不等 frame 合并
    expect(nativeCommits).toBe(1)
    expect((store.getState().native?.safety as { state: number }).state).toBe(5)
    unsub()
  })
})
