/**
 * 新平台原生接口（网关 8080）——B-35 改道第 1 步。
 *
 * 原生 /ws 每 50 ms 推一份网关快照（不带 type 字段）。这里把它翻译成本前端已有的 telemetry / record_status / log
 * 消息，旧页面不用一次全改；后续各页逐步改为直接读原生快照（store.native）。
 * 单位与侧别：数组一律按**硬件侧**排列（[0:6] 硬件左、[6:12] 硬件右），平移 µm、转角 °，力 N / N·m。
 * 门控（只在 ARMED 运动、越软限位拒绝……）全部在原生后端，前端不再持有“控制租约”。
 */

export const nativeBase: string = import.meta.env.VITE_NATIVE_BASE
  || `${window.location.protocol}//${window.location.hostname}:${import.meta.env.VITE_NATIVE_PORT || '8080'}`
export const nativeWsUrl: string = `${nativeBase.replace(/^http/, 'ws')}/ws`

export type HwSide = 'hw_left' | 'hw_right'
export const HW_SIDES: HwSide[] = ['hw_left', 'hw_right']
export const SIDE_OF: Record<HwSide, 'left' | 'right'> = { hw_left: 'left', hw_right: 'right' }
export const SAFETY_STATE_NAMES = ['OFFLINE', 'READY', 'ARMED', 'TELEOP', 'RECORDING', 'ESTOP_LATCHED'] as const
const ENABLED_STATES = new Set([2, 3, 4])
const STALE_S = 0.5
const CAMERA_LABEL: Record<string, string> = { global: '全局', wrist_left: '左腕', wrist_right: '右腕', microscope: '显微' }
const LEVEL: Record<string, 'INFO' | 'WARNING' | 'ERROR' | 'DEBUG'> = { info: 'INFO', warn: 'WARNING', error: 'ERROR', debug: 'DEBUG' }

/** 原生 /api/config（gateway.web_config）。 */
export interface NativeArmConfig {
  axis_map: number[]
  axis_sign: number[]
  enabled_axes: boolean[]
  soft_min: number[]
  soft_max: number[]
  has_gripper: boolean
  mc600_port?: string
  pgea_port?: string | null
  pgea_slave?: number | null
  hkvl_port?: string | null
}
export interface NativeConfig {
  contract: string
  operator_to_hw: Record<'left' | 'right', HwSide>
  axis_names: string[]
  axis_units: string[]
  arms: Partial<Record<HwSide, NativeArmConfig>>
  gripper_max_mm: number
  following_error_limit: number[] | null
  force_warn: number[]
  cameras: string[]
  camera_info: Record<string, { connected: boolean; device: string; width: number; height: number; fps: number; record: boolean }>
  recording_available: boolean
  manual: { max_step: number[]; default_speed: number[]; max_speed: number[] } | null
}

type Rec = Record<string, unknown>
/** 原生快照（只列本前端用到的字段；其余原样保留在 store.native 里）。 */
export interface NativeSnapshot extends Rec {
  t?: number
  safety?: Rec
  teleop?: Rec
  xr?: Rec
  arms?: Partial<Record<HwSide, Rec | null>>
  grippers?: Partial<Record<HwSide, Rec | null>>
  force?: Partial<Record<HwSide, Rec | null>>
  force_status?: Partial<Record<HwSide, Rec | null>>
  recorder?: Rec
  cameras?: Record<string, Rec | null>
  events?: Array<{ t?: number; level?: string; text?: string }>
}

/** {success, message} 回包。 */
export interface NativeResult { success: boolean; message: string; [k: string]: unknown }

export async function fetchNativeConfig(): Promise<NativeConfig> {
  const r = await fetch(`${nativeBase}/api/config`)
  if (!r.ok) throw new Error(`/api/config ${r.status}`)
  return r.json() as Promise<NativeConfig>
}

/** 原生 POST：网关不可达 / HTTP 错误都折成 success=false，界面统一显示 message。 */
export async function nativePost(path: string, body?: unknown): Promise<NativeResult> {
  try {
    const r = await fetch(`${nativeBase}${path}`, body === undefined ? { method: 'POST' }
      : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) })
    const res = await r.json().catch(() => ({})) as Rec
    if (!r.ok) {
      const d = res.detail
      return { success: false, message: typeof d === 'string' ? d : (d && typeof d === 'object' && 'message' in d ? String((d as Rec).message) : `HTTP ${r.status}`) }
    }
    return { success: res.success !== false, message: String(res.message ?? ''), ...res }
  } catch (e) {
    return { success: false, message: `网关不可达：${(e as Error).message}` }
  }
}

export function isNativeSnapshot(value: unknown): value is NativeSnapshot {
  return Boolean(value) && typeof value === 'object' && !Array.isArray(value)
    && !('type' in (value as Rec)) && 'safety' in (value as Rec)
}

function num(v: unknown, d = 0): number {
  const n = typeof v === 'number' ? v : Number(v)
  return Number.isFinite(n) ? n : d
}
function rec(v: unknown): Rec | null {
  return v && typeof v === 'object' && !Array.isArray(v) ? v as Rec : null
}
export function fresh(v: unknown): v is Rec {
  const r = rec(v)
  return r !== null && num(r.age_s, 1e9) < STALE_S
}
export function safetyState(snap: NativeSnapshot): number {
  return fresh(snap.safety) ? Math.trunc(num(snap.safety.state)) : 0
}

/** 物理轴（mm / °）→ 语义轴，平移换成 µm。 */
export function semanticUi(cfg: NativeConfig | null, hw: HwSide, physical: unknown): number[] {
  const a = cfg?.arms[hw]
  if (!a || !Array.isArray(physical) || physical.length < 6) return [0, 0, 0, 0, 0, 0]
  return [0, 1, 2, 3, 4, 5].map((i) => {
    const v = num(physical[a.axis_map[i]]) * num(a.axis_sign[i], 1)
    return i < 3 ? v * 1000 : v
  })
}

/** 每条连接一个：记住上次的录制状态与事件时刻，只发变化。 */
export class NativeWireTranslator {
  private t0 = performance.now()
  private lastEventT = Date.now() / 1000
  private lastRecord = ''
  private logId = 0
  private hz = 0
  private lastMs = 0

  private readonly getConfig: () => NativeConfig | null

  constructor(getConfig: () => NativeConfig | null) {
    this.getConfig = getConfig
  }

  private tickHz(): number {
    const now = performance.now()
    if (this.lastMs) {
      const inst = 1000 / Math.max(now - this.lastMs, 1)
      this.hz = this.hz <= 0 ? inst : this.hz * 0.8 + inst * 0.2
    }
    this.lastMs = now
    return Math.round(this.hz * 10) / 10
  }

  /** 一份原生快照 → 若干条旧格式消息（telemetry 必有；record_status 变化时；每条新事件一条 log）。 */
  translate(snap: NativeSnapshot): Rec[] {
    const out: Rec[] = [{ type: 'telemetry', data: this.frame(snap) }]
    const rs = recordStatus(snap)
    const key = JSON.stringify(rs)
    if (key !== this.lastRecord) {
      this.lastRecord = key
      out.push({ type: 'record_status', data: rs })
    }
    for (const e of snap.events ?? []) {
      const t = num(e.t)
      if (t <= this.lastEventT) continue
      this.lastEventT = t
      out.push({ type: 'log', data: { id: ++this.logId, ts: Math.round(t * 1000), channel: '[BACKEND]',
        level: LEVEL[e.level ?? 'info'] ?? 'INFO', msg: String(e.text ?? '') } })
    }
    return out
  }

  frame(snap: NativeSnapshot): Rec {
    const cfg = this.getConfig()
    const safety = rec(snap.safety) ?? {}
    const state = safetyState(snap)
    const latched = state === 5
    const joints: number[] = []
    const grip: number[] = []
    const motionEnabled: Rec = {}
    const axisEnabled: Rec = {}
    const axisConfirmed: Rec = {}
    const forces: Record<string, number[]> = {}
    const forceSides: Rec = {}
    const gripSides: Rec = {}
    for (const hw of HW_SIDES) {
      const side = SIDE_OF[hw]
      const arm = snap.arms?.[hw]
      const online = fresh(arm) && Boolean(arm.online)
      joints.push(...semanticUi(cfg, hw, rec(arm)?.cmd_pos))
      const en = online ? ENABLED_STATES.has(state) : null
      motionEnabled[side] = en
      axisEnabled[side] = [en, en, en, en, en, en]
      axisConfirmed[side] = Array(6).fill(Boolean(en))
      const g = rec(snap.grippers?.[hw])
      const gOk = fresh(g) && Boolean(g.online)
      grip.push(num(g?.opening_mm))
      gripSides[side] = { ok: gOk, connected: gOk, enabled: gOk && Boolean(g?.enabled) && !g?.disable_latched,
        initialized: gOk && Boolean(g?.initialized), positionMm: g ? num(g.opening_mm) : null,
        temperatureC: g ? num(g.temperature_c) : null, message: g ? String(g.error_text ?? '') : '离线' }
      const f = snap.force?.[hw]
      const fOk = fresh(f)
      const vals = fOk && Array.isArray(f.values) ? (f.values as unknown[]).slice(0, 6).map((v) => num(v) / 1000) : []
      forces[side] = vals.length === 6 ? vals : [0, 0, 0, 0, 0, 0]
      const st = rec(snap.force_status?.[hw]) ?? {}
      forceSides[side] = { healthy: fOk && st.connected !== false && !st.error, connected: Boolean(st.connected ?? fOk),
        port: String(st.port ?? ''), sampleHz: num(st.sample_hz), message: String(st.error ?? '') }
    }
    const rec0 = rec(snap.recorder) ?? {}
    const cams: Rec[] = []
    for (const [key, raw] of Object.entries(snap.cameras ?? {})) {
      const c = rec(raw)
      if (!(key in CAMERA_LABEL) || c === null) continue
      const ok = fresh(c) && Boolean(c.online)
      cams.push({ key, label: CAMERA_LABEL[key], fps: num(c.fps), timestampSkewMs: 0, frameAgeMs: num(c.frame_age_s) * 1000,
        health: ok ? 'ok' : (c.error ? 'error' : 'pending'), backend: 'v4l2', workerActive: ok })
    }
    const xr = rec(snap.xr) ?? {}
    const xrOk = fresh(xr) && Boolean(xr.connected)
    const clutch = Array.isArray(rec(snap.teleop)?.clutch_engaged) ? rec(snap.teleop)!.clutch_engaged as unknown[] : []
    const hands = (['left', 'right'] as const).map((side, i) => {
      const h = rec(xr[side]) ?? {}
      const tracked = xrOk && Boolean(h.tracked)
      return { side, pose: [0, 0, 0, 0, 0, 0], connected: tracked, physicalConnected: xrOk, calibrated: tracked,
        clutchPressed: Boolean(clutch[i]), gripperPressed: num(h.trigger) > 0.5, lastReadOk: tracked,
        openId: i, deviceId: i, serial: 'PICO 4', systemName: 'PICO 4 / XRoboToolkit',
        message: tracked ? '' : (xrOk ? '手柄未追踪' : '头显未连接'), leftHanded: null, gripperGapMm: null }
    })
    const armsOk = HW_SIDES.every((hw) => { const a = snap.arms?.[hw]; return fresh(a) && Boolean(a.online) })
    return {
      timestamp: Date.now(), elapsedSec: (performance.now() - this.t0) / 1000,
      jointPositions: joints, gripperPositions: grip,
      motionEnabled, motionAxisEnabled: axisEnabled, motionAxisEnabledConfirmed: axisConfirmed,
      forceLeft: forces.left, forceRight: forces.right,
      forceStatus: { source: 'hkvl_serial', sides: forceSides,
        safety: { latched, canAcknowledge: latched, reason: latched ? String(safety.last_estop_source ?? '') : '' },
        calibration: { state: 'ready', progress: 100 }, compliance: { enabled: false } },
      gripperStatus: { running: Object.values(gripSides).some((s) => Boolean(rec(s)?.ok)), sides: gripSides },
      dangerIndex: latched ? 1.1 : 0,
      recording: state === 4, episodeCount: Math.trunc(num(rec0.saved_episodes)), frameCount: Math.trunc(num(rec0.frames)),
      halOk: armsOk, wsOk: true, cameras: cams, teleopHands: hands,
      queueDepth: { left: 0, right: 0 },
      resource: { uiFps: 0, wsHz: this.tickHz(), cpuPct: 0, memMb: 0 },
      processStatus: [
        { name: 'drivers', label: 'ROS 2 驱动节点', status: armsOk ? 'running' : 'not_running', cpuPct: 0, memMb: 0 },
        { name: 'gateway', label: 'Web 网关', status: 'running', cpuPct: 0, memMb: 0 },
        { name: 'recorder', label: '录制节点', status: fresh(rec0) ? 'running' : 'not_running', cpuPct: 0, memMb: 0 },
      ],
    }
  }
}

export function recordStatus(snap: NativeSnapshot): Rec {
  const r = rec(snap.recorder) ?? {}
  return { active: Boolean(r.dataset), recording: safetyState(snap) === 4, datasetName: String(r.dataset ?? ''),
    task: String(r.task ?? ''), frames: Math.trunc(num(r.frames)), episodeCount: Math.trunc(num(r.saved_episodes)),
    message: String(r.message ?? ''), state: String(r.state_name ?? '') }
}
