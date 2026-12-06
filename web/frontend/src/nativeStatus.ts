/**
 * 新平台设备状态（B-35 五-E 第 2 步）：总览页等直接从原生快照算状态，不再经旧平台的硬件探测 / 诊断项。
 * 状态沿用旧界面的 ConnectionState（ok / warn / error / checking / pending），颜色与标签不变。
 */
import { fresh, safetyState, type HwSide, type NativeConfig, type NativeSnapshot } from './api/nativeWire'
import type { ConnectionState } from './types'

type Rec = Record<string, unknown>
const rec = (v: unknown): Rec | null => (v && typeof v === 'object' && !Array.isArray(v) ? v as Rec : null)
const num = (v: unknown): number | null => (typeof v === 'number' && Number.isFinite(v) ? v : null)

export const SAFETY_CN = ['设备未就绪', '就绪', '已使能', '遥操作中', '录制中', '急停锁存'] as const
export const GEAR_CN = ['粗', '中', '精'] as const

export interface Status { state: ConnectionState; value: string; detail: string }

/** 安全状态条：急停锁存 = 故障色；有告警 = 注意；未就绪 = 待确认。 */
export function safetyStatus(snap: NativeSnapshot | null): Status {
  if (!snap || !fresh(snap.safety)) return { state: 'pending', value: '无安全监督数据', detail: 'safety_supervisor 未运行或网关断开' }
  const s = safetyState(snap)
  const faults = Array.isArray(snap.safety.active_faults) ? (snap.safety.active_faults as unknown[]).map(String) : []
  const src = String(snap.safety.last_estop_source ?? '')
  const state: ConnectionState = s === 5 ? 'error' : s === 0 ? 'pending' : faults.length ? 'warn' : 'ok'
  const detail = s === 5 ? `急停来源：${src || '未知'}；确认现场安全后在顶部“复位确认”`
    : faults.length ? `告警：${faults.join('、')}` : '无告警（safety_supervisor 监视外部急停、设备心跳 / 离线、跟随误差、夹爪过热、遥操作时的 PICO 数据；软限位由驱动拒单，力值只提醒）'
  return { state, value: SAFETY_CN[s] ?? `状态 ${s}`, detail }
}

/** 驱动层在线情况（两臂滑台 / 夹爪 / 力传感器 + 相机）。 */
export function driversStatus(snap: NativeSnapshot | null, hz: number): Status {
  if (!snap) return { state: 'pending', value: '等待网关快照', detail: '原生 /ws 未连上' }
  let online = 0
  let total = 0
  for (const group of [snap.arms, snap.grippers, snap.force] as Array<Rec | undefined>) {
    for (const item of Object.values(group ?? {})) {
      total += 1
      const r = rec(item)
      if (fresh(r) && (r.online !== false)) online += 1
    }
  }
  const cams = Object.values(snap.cameras ?? {})
  const camOn = cams.filter((c) => fresh(c) && Boolean(rec(c)?.online)).length
  const recOn = fresh(snap.recorder)
  const state: ConnectionState = total === 0 || online === 0 ? 'error' : online < total ? 'warn' : 'ok'
  return { state, value: `驱动 ${online}/${total} 在线 · 相机 ${camOn}/${cams.length}`,
    detail: `遥测 ${hz.toFixed(0)} Hz · 录制节点${recOn ? '在线' : '离线'}` }
}

export function picoStatus(snap: NativeSnapshot | null): Status {
  const xr = rec(snap?.xr)
  if (!snap || !fresh(xr) || !xr.connected) return { state: 'pending', value: '头显未连接', detail: 'PICO 4 / XRoboToolkit：在头显里打开串流应用' }
  const teleop = rec(snap.teleop)
  const hand = (side: 'left' | 'right') => (rec(xr[side])?.tracked ? '追踪' : '未追踪')
  const tracked = ['left', 'right'].filter((s) => rec(xr[s])?.tracked).length
  const rawBattery = num(xr.battery_percent)
  const battery = rawBattery !== null && rawBattery >= 0 ? rawBattery : null   // −1 = 头显未上报
  const gear = num(teleop?.gear)
  return { state: tracked === 2 ? 'ok' : 'warn',
    value: `已连接${battery !== null ? ` · 电量 ${battery.toFixed(0)}%` : ''}`,
    detail: `左手柄${hand('left')} · 右手柄${hand('right')}${gear !== null ? ` · 档位 ${GEAR_CN[gear] ?? gear}` : ''}` }
}

export function cameraStatus(snap: NativeSnapshot | null, cfg: NativeConfig | null, key: string): Status {
  const c = rec(snap?.cameras?.[key])
  const info = cfg?.camera_info?.[key]
  if (info && !info.connected) return { state: 'pending', value: '未接入', detail: '配置里标为未连接（sides.yaml cameras）' }
  if (!c || !fresh(c)) return { state: 'pending', value: '无状态', detail: '相机节点未运行' }
  if (!c.online) return { state: 'error', value: '离线', detail: String(c.error ?? '打不开设备') }
  const w = num(c.width)
  const h = num(c.height)
  const fps = num(c.fps)
  // R-10：实测帧率低于配置的 90% 标注意色（USB 带宽 / 曝光过长常见）
  const target = info?.fps ?? num(c.target_fps)
  const slow = fps !== null && target !== null && target !== undefined && target > 0 && fps < 0.9 * target
  return { state: slow ? 'warn' : 'ok', value: `${w ?? '?'}×${h ?? '?'} @ ${fps !== null ? fps.toFixed(0) : '?'} fps`,
    detail: `${String(c.device ?? '')}${c.record ? ' · 录制' : ' · 只预览'}${slow ? ` · 低于设定 ${target} fps` : ''}` }
}

export function armStatus(snap: NativeSnapshot | null, cfg: NativeConfig | null, hw: HwSide): Status {
  const a = rec(snap?.arms?.[hw])
  const port = cfg?.arms[hw]?.mc600_port ?? ''
  if (!a || !fresh(a)) return { state: 'pending', value: port || 'MC600', detail: 'mc600 驱动未运行' }
  if (!a.online) return { state: 'error', value: port || 'MC600', detail: String(a.fault_text || '控制器离线') }
  const fault = num(a.fault_code) ?? 0
  return { state: fault ? 'warn' : 'ok', value: port || 'MC600',
    detail: fault ? String(a.fault_text || `故障码 ${fault}`) : `${(num(a.loop_rate_hz) ?? 0).toFixed(0)} Hz` }
}

/** 平移三轴最大跟随误差（µm）；编码器当量未知时为 null。 */
export function followingErrorUm(snap: NativeSnapshot | null, hw: HwSide): number | null {
  const a = rec(snap?.arms?.[hw])
  if (!a || !fresh(a) || !Array.isArray(a.following_error)) return null
  const vals = (a.following_error as unknown[]).slice(0, 3).map(num).filter((v): v is number => v !== null)
  return vals.length ? Math.max(...vals.map((v) => Math.abs(v) * 1000)) : null
}

export function followingStatus(snap: NativeSnapshot | null, cfg: NativeConfig | null, hw: HwSide): Status {
  const e = followingErrorUm(snap, hw)
  if (e === null) return { state: 'pending', value: '—', detail: '编码器当量未标定或滑台离线' }
  const limit = cfg?.following_error_limit ? cfg.following_error_limit[0] * 1000 : null
  const state: ConnectionState = limit !== null && e > limit ? 'error' : limit !== null && e > limit * 0.7 ? 'warn' : 'ok'
  return { state, value: `${e.toFixed(1)} µm`, detail: limit !== null ? `限值 ${limit.toFixed(0)} µm` : '未设限值' }
}

export function gripperStatus(snap: NativeSnapshot | null, hw: HwSide): Status {
  const g = rec(snap?.grippers?.[hw])
  if (!g || !fresh(g)) return { state: 'pending', value: '无状态', detail: 'pgea 驱动未运行' }
  if (!g.online) return { state: 'error', value: '离线', detail: String(g.fault_text || g.error_text || '通信失败') }
  const mm = num(g.opening_mm)
  const t = num(g.temperature_c)
  const thermal = num(g.thermal_state) ?? 0
  const value = `${mm !== null ? `${mm.toFixed(1)}mm` : '—'}${t !== null ? ` · ${t.toFixed(0)}℃` : ''}`
  if (thermal === 2) return { state: 'error', value, detail: '过热保护：拒收指令' }
  if (!g.initialized) return { state: 'warn', value, detail: '未初始化' }
  if (g.disable_latched || !g.enabled) return { state: 'warn', value, detail: '已断使能' }
  if (thermal === 1) return { state: 'warn', value, detail: '温度偏高，已降力' }
  return { state: 'ok', value, detail: `力 ${num(g.force_percent) ?? '?'}%` }
}

export function forceStatus(snap: NativeSnapshot | null, cfg: NativeConfig | null, hw: HwSide): Status {
  const st = rec(snap?.force_status?.[hw])
  const port = cfg?.arms[hw]?.hkvl_port ?? ''
  if (!st || !fresh(st)) return { state: 'pending', value: port || 'HKVL-36A', detail: 'hkvl 驱动未运行' }
  if (!st.connected || st.error) return { state: 'error', value: port || 'HKVL-36A', detail: String(st.error || '串口未连接') }
  const hz = num(st.sample_hz)
  return { state: st.tared ? 'ok' : 'warn', value: port || 'HKVL-36A',
    detail: `${hz !== null ? `${hz.toFixed(0)} Hz` : ''}${st.tared ? '' : ' · 未去皮'}` }
}

/** 操作者某只手的 PICO 手柄：追踪 / 离合 / 不跟随原因。i：0 = 操作者左手。 */
export function handStatus(snap: NativeSnapshot | null, side: 'left' | 'right'): Status {
  const xr = rec(snap?.xr)
  if (!snap || !fresh(xr) || !xr.connected) return { state: 'pending', value: '未连接', detail: '' }
  const h = rec(xr[side])
  if (!h?.tracked) return { state: 'warn', value: '未追踪', detail: '' }
  const i = side === 'left' ? 0 : 1
  const teleop = rec(snap.teleop)
  const clutch = Array.isArray(teleop?.clutch_engaged) && Boolean((teleop.clutch_engaged as unknown[])[i])
  const blocker = Array.isArray(teleop?.blocker) ? String((teleop.blocker as unknown[])[i] ?? '') : ''
  return { state: 'ok', value: clutch ? '跟随中' : '已追踪', detail: blocker }
}

/** 顶栏 / 底栏的安全胶囊：锁存与本地急停请求优先（离线时也不隐藏已知锁存），其次原生安全状态；数据不可用时不冒充正常。 */
export function safetyPill(o: { latched: boolean; requested: boolean; available: boolean; snap: NativeSnapshot | null }): { state: ConnectionState; label: string } {
  if (o.latched) return { state: 'error', label: '安全 急停锁存' }
  if (o.requested) return { state: 'error', label: '安全 已请求急停' }
  if (!o.available) return { state: 'pending', label: '安全 不可用' }
  const s = safetyStatus(o.snap)
  return { state: s.state, label: `安全 ${s.value}` }
}

/** ROS 2 节点在线表（设置页“系统连接”与录制页共用）。 */
const NODE_HW_CN: Record<string, string> = { hw_left: '左', hw_right: '右' }

export interface NodeRow { name: string; node: string; ok: boolean | null; detail: string }

export function nodeRows(snap: NativeSnapshot | null): NodeRow[] {
  const rows: NodeRow[] = []
  const age = (r: Rec | null | undefined) => (r && typeof r.age_s === 'number' ? `${(r.age_s * 1000).toFixed(0)} ms 前` : '—')
  const hz = (r: Rec | null | undefined) => (r && typeof r.loop_rate_hz === 'number' ? `${r.loop_rate_hz.toFixed(0)} Hz · ` : '')
  const add = (name: string, node: string, r: Rec | null | undefined, onlineKey = 'online') =>
    rows.push({ name, node, ok: r ? fresh(r) && r[onlineKey] !== false : null, detail: `${hz(r)}${age(r)}` })
  add('安全监督', 'safety_supervisor', snap?.safety as Rec | undefined, '_')
  for (const hw of ['hw_left', 'hw_right']) add(`${NODE_HW_CN[hw]}臂 MC600`, `mc600_${hw}`, snap?.arms?.[hw as 'hw_left'] as Rec | undefined)
  for (const hw of ['hw_left', 'hw_right']) add(`${NODE_HW_CN[hw]}夹爪 PGEA`, `pgea_${hw}`, snap?.grippers?.[hw as 'hw_left'] as Rec | undefined)
  for (const hw of ['hw_left', 'hw_right']) add(`${NODE_HW_CN[hw]}六维力 HKVL`, `hkvl_${hw}`, snap?.force_status?.[hw as 'hw_left'] as Rec | undefined, 'connected')
  add('PICO 桥', 'pico_bridge', snap?.xr as Rec | undefined, '_')
  add('遥操作映射', 'teleop_mapper', snap?.teleop as Rec | undefined, '_')
  add('录制', 'recorder', snap?.recorder as Rec | undefined, '_')
  for (const [key, c] of Object.entries(snap?.cameras ?? {})) add(`相机 ${key}`, `camera_${key}`, c as Rec | null)
  return rows
}

