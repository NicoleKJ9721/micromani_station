/*
 * 阅读导航 02｜前端契约与状态
 * 职责：Zustand 全局状态中枢；处理配置保存队列、WebSocket、遥测节流、手动控制与录制状态。
 * 先看：useTelemetryStore → queueConfigSave。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import { create } from 'zustand'
import { forceSampleReady, isForceVoltage } from '../forceDisplay'
import {
  acknowledgeSafety as acknowledgeSafetyApi,
  emergencyStop as emergencyStopApi,
  fetchHardwareStatus,
  mockMode,
  startAutoExecution,
  stopAutoExecution,
  type RecordStatusApi,
  wsUrl,
} from '../api/index'
import { defaultConfig, logChannels } from '../data'
import { telemetryStaleAfterMs } from '../hardwareStatus'
import { isWireRecord, parseLogEntry, parseTelemetryFrame, wireFrameIsLatched } from './telemetryIngress'
import { canAcknowledgeControlSafety, controlSafetyBlockReason, initialControlSafety, type ControlSafetyState } from '../utils/controlSafety'
import { createControlLeaseSession, initialControlLease, type ControlLeaseState } from './controlLease'
import { fetchNativeConfig, isNativeSnapshot, NativeWireTranslator, safetyState, type NativeConfig, type NativeSnapshot } from '../api/nativeWire'
import type {
  AppConfig,
  DiagnosticItem,
  LogEntry,
  LogLevel,
  ManualControlState,
  ProcessStatus,
  RecordSessionState,
  TelemetryFrame,
  TelemetryLinkStatus,
  TelemetrySample,
} from '../types'

const maxLogEntries = 5000
export const uiFrameIntervalMs = 66
// 页面不可见时降低 UI 提交频率，避免后台标签页持续整树重渲染。
export const uiFrameIntervalHiddenMs = 400
export const chartHistoryIntervalMs = 100
export const mockTelemetryIntervalMs = 33
// Keep mock history short enough for smooth chart rendering during long demos.
const maxHistorySamples = 120
const emergencyIntentStorageKey = 'appstation.emergencyRequested.v1'

function persistEmergencyIntent(requested: boolean) {
  if (mockMode) return
  try {
    if (requested) window.sessionStorage.setItem(emergencyIntentStorageKey, '1')
    else window.sessionStorage.removeItem(emergencyIntentStorageKey)
  } catch {
    // 存储不可用不能阻断急停发送；当前页面的内存门闩仍保持生效。
  }
}

function initialSessionControlSafety(): ControlSafetyState {
  const safety = initialControlSafety()
  if (mockMode) return safety
  try {
    safety.emergencyRequested = window.sessionStorage.getItem(emergencyIntentStorageKey) === '1'
  } catch {
    // 沙箱或隐私模式可能禁止持久化，继续使用内存门闩。
  }
  return safety
}
const cameraLabels = {
  global: '全局相机',
  wrist_left: '左腕相机',
  wrist_right: '右腕相机',
  microscope: '显微相机',
} as const
type RecordResetSide = ManualControlState['selectedSide']
const defaultRecordResetRequiredSides: RecordResetSide[] = ['left']
function normalizedRecordResetSides(value: unknown, fallback: RecordResetSide[]): RecordResetSide[] {
  if (!Array.isArray(value)) return fallback.slice()
  const sides = value.filter((side): side is RecordResetSide => side === 'left' || side === 'right')
  return sides.length > 0 ? Array.from(new Set(sides)) : fallback.slice()
}
// 配置请求共用保存队列；追踪录制启动时，应同时检查它是否等待最近一次配置落盘。
let configSaveQueue: Promise<{ active: AppConfig; draft: AppConfig }> | undefined
type ConfigEdit = (config: AppConfig) => AppConfig
let rejectedEditsUndo: ConfigEdit | undefined

// 仍显示为被拒值的字段换回拒绝前的生效值；之后又改过或已被后端刷新的字段保持当前值。

/** 排队中的写入可取前一项生效的配置。队列清空后，下一次操作使用当时的草稿。 */
export function queueSettingsWrite(
  write: (active: AppConfig, draft: AppConfig) => Promise<AppConfig | undefined>,
  rejectedDraft?: ConfigEdit,
) {
  const current = useTelemetryStore.getState().config
  // 队列已排空时，被后端明确拒绝的值仍留在草稿里；单项编辑以拒绝前的生效值为基准，避免连带失败。
  const base = rejectedEditsUndo ? rejectedEditsUndo(current) : current
  const previous = configSaveQueue ?? Promise.resolve({ active: base, draft: current })
  const next = previous.then(({ active, draft }) => write(active, draft))
  // 后续单项编辑从生效值开始。显式应用或录制前保存仍可重试刚才的草稿。
  const tail = next.then(
    (saved) => {
      if (!saved) return previous
      rejectedEditsUndo = undefined
      return { active: saved, draft: saved }
    },
    () => previous.then(({ active }) => ({ active, draft: rejectedDraft ? rejectedDraft(active) : active })),
  )
  configSaveQueue = tail
  const clear = () => {
    if (configSaveQueue === tail) configSaveQueue = undefined
  }
  void tail.then(clear)
  return next
}






const initialRecordSession: RecordSessionState = {
  startError: null,
  datasetName: 'micro_assembly_v1',
  task: 'Assemble ICF target component',
  targetEpisodes: 50,
  episodeTimeS: 30,
  resetTimeS: 10,
  currentEpisode: 0,
  savedEpisodes: 0,
  sessionSavedEpisodes: 0,
  episodeHistory: [],
  latestQualityReport: null,
  phase: 'idle',
  phaseStartedAt: null,
  recorderFps: 0,
  recorderFrameCount: 0,
  recorderLateFrames: 0,
  recorderElapsedS: 0,
  recorderTotalS: -1,
  resetPending: false,
  resetRequiredSides: defaultRecordResetRequiredSides,
  resetReturnedSides: [],
  resetReady: false,
  returnOriginInFlight: false,
  forceTareActive: false,
  speedMode: 'fine',
}
/** 读取对应的本地状态或存储数据。 */
function cloneConfig<T>(value: T): T {
  return structuredClone(value)
}




interface TelemetryStore {
  tick: number
  frame: TelemetryFrame
  history: TelemetrySample[]
  logs: LogEntry[]
  config: AppConfig
  recording: boolean
  autoRunning: boolean
  episodeCount: number
  frameCount: number
  logPanelOpen: boolean
  dangerOverride: number | null
  controlSafety: ControlSafetyState
  controlLease: ControlLeaseState
  /** 新平台原生快照与配置（B-35：页面逐步改为直接读这里）。 */
  native: NativeSnapshot | null
  nativeConfig: NativeConfig | null
  observerMode: boolean
  setObserverMode: (observe: boolean) => void
  recordSession: RecordSessionState
  mockTimer: number | null
  backendWs: WebSocket | null
  backendReconnectTimer: number | null
  backendReconnectAttempts: number
  telemetryLink: TelemetryLinkStatus
  startMock: () => void
  stopMock: () => void
  startBackend: () => void
  stopBackend: () => void
  setLogPanelOpen: (open: boolean) => void
  triggerEmergencyStop: () => void
  setAutoRunning: (running: boolean) => void
  setDangerOverride: (danger: number | null) => void
  acknowledgeSafety: () => void
  injectLog: (level: LogLevel, msg: string, channel?: LogEntry['channel']) => void
}

const emptyFrame: TelemetryFrame = {
  timestamp: Date.now(),
  elapsedSec: 0,
  jointPositions: Array.from({ length: 12 }, () => 0),
  gripperPositions: [-1, -1],
  motionEnabled: { left: null, right: null },
  motionAxisEnabled: { left: Array.from({ length: 6 }, () => null), right: Array.from({ length: 6 }, () => null) },
  motionAxisEnabledConfirmed: { left: Array.from({ length: 6 }, () => false), right: Array.from({ length: 6 }, () => false) },
  forceLeft: [0, 0, 0, 0, 0, 0],
  forceRight: [0, 0, 0, 0, 0, 0],
  forceStatus: {
    source: defaultConfig.force.source,
    sides: {
      left: { connected: false, healthy: false },
      right: { connected: false, healthy: false },
    },
    safety: { latched: false, reason: '', canAcknowledge: false },
    compliance: { enabled: false },
  },
  dangerIndex: 0,
  recording: false,
  episodeCount: 0,
  frameCount: 0,
  halOk: true,
  wsOk: true,
  cameras: [
    { key: 'global', label: cameraLabels.global, fps: 0, timestampSkewMs: 0, frameAgeMs: 9999, health: 'pending' },
    { key: 'wrist_left', label: cameraLabels.wrist_left, fps: 0, timestampSkewMs: 0, frameAgeMs: 9999, health: 'pending' },
    { key: 'wrist_right', label: cameraLabels.wrist_right, fps: 0, timestampSkewMs: 0, frameAgeMs: 9999, health: 'pending' },
  ],
  queueDepth: { left: 20, right: 18 },
  resource: { uiFps: 60, wsHz: 30, cpuPct: 18, memMb: 386 },
  processStatus: [],
  teleopHands: [
    {
      side: 'left',
      connected: false,
      calibrated: false,
      openId: 0,
      deviceId: -1,
      serial: '',
      systemName: '',
      leftHanded: null,
      pose: [0, 0, 0, 0, 0, 0],
      clutchPressed: false,
      gripperPressed: false,
      gripperGapMm: null,
      lastReadOk: false,
      message: '',
    },
    {
      side: 'right',
      connected: false,
      calibrated: false,
      openId: 1,
      deviceId: -1,
      serial: '',
      systemName: '',
      leftHanded: null,
      pose: [0, 0, 0, 0, 0, 0],
      clutchPressed: false,
      gripperPressed: false,
      gripperGapMm: null,
      lastReadOk: false,
      message: '',
    },
  ],
}
/** Build deterministic process rows for mock telemetry mode. */
function nextProcessStatus(t: number, autoRunning: boolean): ProcessStatus[] {
  return [
    {
      name: 'hal',
      label: 'HalServer.exe',
      status: 'running',
      pid: 4128,
      cpuPct: 2.5 + Math.sin(t * 0.6) * 0.8,
      memMb: 48,
      autoRestart: true,
    },
    {
      name: 'backend',
      label: 'FastAPI Backend',
      status: 'running',
      pid: 5204,
      cpuPct: 12 + Math.sin(t * 0.8) * 4,
      memMb: 420 + Math.sin(t * 0.3) * 18,
      autoRestart: true,
    },
    {
      name: 'policy',
      label: 'PolicyServer',
      status: autoRunning ? 'running' : 'not_running',
      pid: autoRunning ? 6810 : undefined,
      cpuPct: autoRunning ? 44 + Math.sin(t) * 10 : 0,
      memMb: autoRunning ? 1650 : 0,
      vramGb: autoRunning ? 5.2 + Math.sin(t * 0.4) * 0.3 : undefined,
    },
    {
      name: 'recorder',
      label: 'DataRecorder',
      status: 'running',
      pid: 5222,
      cpuPct: 8 + Math.cos(t * 0.5) * 2,
      memMb: 310,
    },
    {
      name: 'wsl',
      label: 'WSL2 Bridge',
      status: autoRunning ? 'running' : 'degraded',
      pid: autoRunning ? 6932 : undefined,
      cpuPct: autoRunning ? 16 : 0,
      memMb: autoRunning ? 940 : 0,
    },
  ]
}
/** Synthesize one mock telemetry frame that exercises dashboard edge states. */
function buildFrame(state: TelemetryStore): TelemetryFrame {
  // The mock signal is deterministic so tests and visual checks stay stable.
  const tick = state.tick + 1
  const t = tick / 50
  const jointPositions = Array.from({ length: 12 }, (_, index) => {
    const linearScale = index % 6 < 3 ? 520 : 85
    return Math.sin(t * (0.22 + index * 0.015) + index * 0.74) * linearScale
  })
  const forceLeftRaw = [
    Math.sin(t * 1.8) * 0.8,
    Math.cos(t * 1.3) * 0.5,
    1.4 + Math.sin(t * 0.9) * 0.45,
    Math.sin(t * 1.2) * 0.012,
    Math.cos(t * 1.1) * 0.01,
    Math.sin(t * 0.7) * 0.009,
  ]
  const forceRightRaw = [
    Math.cos(t * 1.1) * 0.6,
    Math.sin(t * 1.6) * 0.7,
    0.95 + Math.cos(t * 0.8) * 0.35,
    Math.cos(t * 0.9) * 0.011,
    Math.sin(t * 1.4) * 0.013,
    Math.cos(t * 0.6) * 0.007,
  ]
  const forceLeft = state.recordSession.forceTareActive
    ? [
        Math.sin(t * 0.9) * 0.035,
        Math.cos(t * 0.8) * 0.028,
        Math.sin(t * 0.7) * 0.045,
        Math.sin(t * 0.6) * 0.003,
        Math.cos(t * 0.55) * 0.003,
        Math.sin(t * 0.5) * 0.002,
      ]
    : forceLeftRaw
  const forceRight = state.recordSession.forceTareActive
    ? [
        Math.cos(t * 0.75) * 0.033,
        Math.sin(t * 0.85) * 0.03,
        Math.cos(t * 0.65) * 0.042,
        Math.cos(t * 0.5) * 0.003,
        Math.sin(t * 0.58) * 0.003,
        Math.cos(t * 0.48) * 0.002,
      ]
    : forceRightRaw
  const pulse = Math.sin(t * 0.18) > 0.92 ? 0.38 : 0
  const computedDanger = Math.min(1.16, Math.max(0, Math.sin(t * 0.31) * 0.48 + pulse))
  const dangerIndex = state.dangerOverride ?? (state.recordSession.forceTareActive ? Math.min(0.18, computedDanger) : computedDanger)
  const recordActive = state.recordSession.phase === 'recording'
  const frameCount = recordActive ? state.recordSession.recorderFrameCount : state.recording ? state.frameCount + 1 : state.frameCount
  const queueLeft = Math.round(45 + Math.sin(t * 1.1) * 22 + (state.autoRunning ? 18 : -24))
  const queueRight = Math.round(42 + Math.cos(t * 1.05) * 20 + (state.autoRunning ? 16 : -22))
  const leftTeleopConnected = state.config.teleop.leftConnected
  const rightTeleopConnected = state.config.teleop.rightConnected

  return {
    timestamp: Date.now(),
    elapsedSec: t,
    jointPositions,
    gripperPositions: [
      clamp(state.config.gripper.targetLeftMm + Math.sin(t * 0.5) * 0.25, 0, state.config.gripper.strokeMm),
      clamp(state.config.gripper.targetRightMm + Math.cos(t * 0.55) * 0.25, 0, state.config.gripper.strokeMm),
    ],
    motionEnabled: { left: false, right: false },
    motionAxisEnabled: {
      left: Array.from({ length: 6 }, () => false),
      right: Array.from({ length: 6 }, () => false),
    },
    motionAxisEnabledConfirmed: {
      left: Array.from({ length: 6 }, () => false),
      right: Array.from({ length: 6 }, () => false),
    },
    forceLeft,
    forceRight,
    forceStatus: {
      source: state.config.force.source,
      sampleVoltage: state.config.force.source === 'nidaq' && !state.config.force.calibrationEnabled,
      protocol: state.config.force.serial.protocol,
      sides: {
        left: { port: state.config.force.serial.leftPort, connected: true, healthy: true, sampleAgeMs: 1, sampleHz: 1000, crcErrors: 0 },
        right: { port: state.config.force.serial.rightPort, connected: true, healthy: true, sampleAgeMs: 1, sampleHz: 1000, crcErrors: 0 },
      },
      safety: { latched: dangerIndex >= 1, reason: dangerIndex >= 1 ? '模拟安全锁存' : '', canAcknowledge: dangerIndex >= 1 },
      compliance: { enabled: state.config.force.compliance.enabled },
    },
    dangerIndex,
    recording: state.recording || recordActive,
    episodeCount: state.recordSession.currentEpisode || state.episodeCount,
    frameCount,
    halOk: true,
    wsOk: true,
    cameras: [
      {
        key: 'global',
        label: cameraLabels.global,
        fps: 29.8 + Math.sin(t * 0.4) * 0.2,
        timestampSkewMs: 3 + Math.sin(t) * 2,
        frameAgeMs: 26 + Math.sin(t * 1.3) * 6,
        health: 'ok',
      },
      {
        key: 'wrist_left',
        label: cameraLabels.wrist_left,
        fps: 29.6 + Math.cos(t * 0.5) * 0.25,
        timestampSkewMs: 5 + Math.cos(t * 1.2) * 3,
        frameAgeMs: 31 + Math.cos(t * 1.1) * 7,
        health: 'ok',
      },
      {
        key: 'wrist_right',
        label: cameraLabels.wrist_right,
        fps: 29.7 + Math.sin(t * 0.7) * 0.2,
        timestampSkewMs: 4 + Math.sin(t * 0.9) * 3,
        frameAgeMs: 29 + Math.sin(t * 1.5) * 5,
        health: 'ok',
      },
    ],
    teleopHands: [
      {
        side: 'left',
        connected: leftTeleopConnected,
        physicalConnected: true,
        calibrated: false,
        openId: state.config.teleop.leftOpenId,
        deviceId: 0,
        serial: 'test-left',
        systemName: 'test Omega.7',
        leftHanded: true,
        pose: leftTeleopConnected
          ? [
              Math.sin(t * 0.6) * 0.025,
              Math.cos(t * 0.5) * 0.018,
              Math.sin(t * 0.45 + 0.8) * 0.022,
              0,
              0,
              Math.sin(t * 0.4) * 4.5,
            ]
          : [0, 0, 0, 0, 0, 0],
        clutchPressed: leftTeleopConnected && Math.sin(t * 0.8) > 0.4,
        gripperPressed: leftTeleopConnected && Math.cos(t * 0.7) > 0.45,
        gripperGapMm: null,
        lastReadOk: leftTeleopConnected,
        message: leftTeleopConnected ? 'test fixture' : 'logical teleop hand disconnected',
      },
      {
        side: 'right',
        connected: rightTeleopConnected,
        physicalConnected: true,
        calibrated: false,
        openId: state.config.teleop.rightOpenId,
        deviceId: 1,
        serial: 'test-right',
        systemName: 'test Omega.7',
        leftHanded: false,
        pose: rightTeleopConnected
          ? [
              Math.sin(t * 0.6 + 1) * 0.025,
              Math.cos(t * 0.5 + 1) * 0.018,
              Math.sin(t * 0.45 + 1.8) * 0.022,
              0,
              0,
              Math.sin(t * 0.4 + 1) * 4.5,
            ]
          : [0, 0, 0, 0, 0, 0],
        clutchPressed: rightTeleopConnected && Math.sin(t * 0.8 + 1) > 0.4,
        gripperPressed: rightTeleopConnected && Math.cos(t * 0.7 + 1) > 0.45,
        gripperGapMm: null,
        lastReadOk: rightTeleopConnected,
        message: rightTeleopConnected ? 'test fixture' : 'logical teleop hand disconnected',
      },
    ],
    queueDepth: {
      left: Math.max(0, Math.min(100, queueLeft)),
      right: Math.max(0, Math.min(100, queueRight)),
    },
    resource: {
      uiFps: 59.4 + Math.sin(t) * 0.4,
      wsHz: 30,
      cpuPct: 22 + Math.sin(t * 0.6) * 8,
      memMb: 520 + Math.cos(t * 0.25) * 30,
    },
    processStatus: nextProcessStatus(t, state.autoRunning),
  }
}

let _logIdSeq = 0
/** Create a bounded in-memory log entry for UI-only events. */
function makeLog(level: LogLevel, msg: string, channel?: LogEntry['channel']): LogEntry {
  const id = ++_logIdSeq
  return {
    id,
    ts: Date.now(),
    channel: channel ?? logChannels[id % logChannels.length],
    level,
    msg,
  }
}
/** 重连重放不占用日志容量；本地与后端编号相同但内容不同的记录仍保留。 */
function appendLog(logs: LogEntry[], entry: LogEntry) {
  if (logs.some((existing) => existing.id === entry.id && existing.ts === entry.ts
    && existing.channel === entry.channel && existing.level === entry.level && existing.msg === entry.msg)) return logs
  return [...logs, entry].slice(-maxLogEntries)
}

/** Strip a backend telemetry frame down to the fields rendered in charts. */
function telemetrySampleFromFrame(frame: TelemetryFrame, config: AppConfig): TelemetrySample {
  // 图表只保留绘制需要的字段，避免历史缓冲持有整帧对象造成渲染压力。
  return {
    time: frame.elapsedSec,
    forceVoltage: isForceVoltage(config.force, frame.forceStatus),
    forceHealthy: {
      left: frame.wsOk && frame.halOk && forceSampleReady(frame.forceStatus, 'left'),
      right: frame.wsOk && frame.halOk && forceSampleReady(frame.forceStatus, 'right'),
    },
    joints: frame.jointPositions,
    forceLeft: frame.forceLeft,
    forceRight: frame.forceRight,
    danger: frame.dangerIndex,
    queueLeft: frame.queueDepth.left,
    queueRight: frame.queueDepth.right,
  }
}
/** Append chart history without retaining old full telemetry frames. */
function appendTelemetryHistory(history: TelemetrySample[], sample: TelemetrySample) {
  const nextHistory = history.length >= maxHistorySamples
    ? history.slice(history.length - maxHistorySamples + 1)
    : history.slice()
  nextHistory.push(sample)
  return nextHistory
}

type TelemetryStorePatch = Partial<TelemetryStore>
type TelemetryStoreSet = (partial: TelemetryStorePatch | ((state: TelemetryStore) => TelemetryStorePatch), replace?: false) => void
type TelemetryStoreGet = () => TelemetryStore

let pendingBackendFrame: TelemetryFrame | null = null
/**
 * T-04：原生快照不再每拍单独 set（那会在 rAF 合并的 frame 提交之外再多一次 20 Hz 提交，所有订阅 native 的卡片
 * 每秒重渲染 20 次）。连续量随 frame 同拍提交且最多 10 Hz；安全状态 / 录制状态等离散量一变立即提交。
 */
let pendingNative: NativeSnapshot | null = null
let lastNativeCommitAt = 0
let lastNativeDiscreteKey = ''
const NATIVE_COMMIT_INTERVAL_MS = 100
function nativeDiscreteKey(snap: NativeSnapshot): string {
  const rec = snap.recorder && typeof snap.recorder === 'object' ? snap.recorder as Record<string, unknown> : {}
  const mem = snap.memory && typeof snap.memory === 'object' ? snap.memory as Record<string, unknown> : {}
  return [safetyState(snap), rec.state_name ?? rec.state ?? '', rec.saved_episodes ?? '', rec.writer_ready ?? '',
    JSON.stringify(mem.replay ?? null)].join('|')
}
let backendFrameDelayTimer: number | null = null
let backendFrameRaf: number | null = null
let backendStaleWatchdogTimer: number | null = null
let lastBackendFrameReceivedAt: number | null = null
let lastBackendFrameCommitAt = 0
let lastBackendHistoryCommitAt = 0
let backendVisibilityHandler: (() => void) | null = null
let backendConnectionGeneration = 0
let backendObserverMode: boolean | null = null
/** 页面重新可见时立即提交积压 frame，避免切回后仍按隐藏节流。 */
function installBackendVisibilityFlush(set: TelemetryStoreSet, get: TelemetryStoreGet) {
  if (backendVisibilityHandler || typeof document === 'undefined') return
  backendVisibilityHandler = () => {
    if (document.hidden) return
    lastBackendFrameCommitAt = 0
    lastBackendHistoryCommitAt = 0
    if (pendingBackendFrame) {
      flushPendingBackendFrame(set, get, true)
    }
  }
  document.addEventListener('visibilitychange', backendVisibilityHandler)
}
function removeBackendVisibilityFlush() {
  if (!backendVisibilityHandler || typeof document === 'undefined') return
  document.removeEventListener('visibilitychange', backendVisibilityHandler)
  backendVisibilityHandler = null
}
/** 描述当前方法的功能边界。 */
function recordProgressFromStatus(session: RecordSessionState, status: RecordStatusApi) {
  const count = (value: number | undefined, fallback: number) =>
    typeof value === 'number' && Number.isSafeInteger(value) && value >= 0 ? value : fallback
  return {
    currentEpisode: count(status.episodeIndex, session.currentEpisode),
    savedEpisodes: count(status.savedEpisodes, session.savedEpisodes),
    sessionSavedEpisodes: count(status.sessionSavedEpisodes, session.sessionSavedEpisodes),
  }
}
function recordSessionFromStatus(
  state: TelemetryStore,
  status: RecordStatusApi,
  datasetName: string,
  task: string,
  now = Date.now(),
): RecordSessionState {
  const backendElapsedS = typeof status.elapsedS === 'number' && Number.isFinite(status.elapsedS) ? Math.max(0, status.elapsedS) : 0
  const backendFrameCount = typeof status.frameCount === 'number' && Number.isFinite(status.frameCount) ? Math.max(0, status.frameCount) : 0
  const backendFps = typeof status.fps === 'number' && Number.isFinite(status.fps) ? Math.max(0, status.fps) : 30
  const resetRequiredSides = normalizedRecordResetSides(status.resetRequiredSides, defaultRecordResetRequiredSides)
  const resetReturnedSides = normalizedRecordResetSides(status.resetReturnedSides, [])
  const resetPending = Boolean(status.resetPending)
  return {
    ...state.recordSession,
    ...recordProgressFromStatus(state.recordSession, status),
    datasetName: typeof status.datasetName === 'string' ? status.datasetName : datasetName,
    task: typeof status.task === 'string' ? status.task : task,
    latestQualityReport: null,
    phase: status.safetyInterrupted ? 'interrupted' : 'recording',
    phaseStartedAt: status.safetyInterrupted ? null : now - backendElapsedS * 1000,
    recorderFps: backendFps,
    recorderFrameCount: backendFrameCount,
    recorderLateFrames: 0,
    recorderElapsedS: backendElapsedS,
    recorderTotalS: state.recordSession.episodeTimeS,
    resetPending,
    resetRequiredSides,
    participation: status.participation ?? state.recordSession.participation,
    resetReturnedSides,
    resetReady: Boolean(status.resetReady),
  }
}
function backendFrameCommitIsUrgent(previous: TelemetryFrame, next: TelemetryFrame) {
  return previous.wsOk !== next.wsOk
    || previous.forceStatus?.safety?.latched !== next.forceStatus?.safety?.latched
    || previous.forceStatus?.safety?.canAcknowledge !== next.forceStatus?.safety?.canAcknowledge
    || previous.halOk !== next.halOk
    || previous.recording !== next.recording
    || previous.episodeCount !== next.episodeCount
    || previous.motionEnabled.left !== next.motionEnabled.left
    || previous.motionEnabled.right !== next.motionEnabled.right
    || previous.motionAxisEnabled.left.some((value, index) => value !== next.motionAxisEnabled.left[index])
    || previous.motionAxisEnabled.right.some((value, index) => value !== next.motionAxisEnabled.right[index])
    || (previous.motionAxisEnabledConfirmed?.left ?? []).some((value, index) => value !== (next.motionAxisEnabledConfirmed?.left ?? [])[index])
    || (previous.motionAxisEnabledConfirmed?.right ?? []).some((value, index) => value !== (next.motionAxisEnabledConfirmed?.right ?? [])[index])
    || (previous.dangerIndex < 1 && next.dangerIndex >= 1)
}
/** 当前 UI 提交节流间隔：隐藏页降频，可见页约 15Hz。 */
function currentUiFrameIntervalMs() {
  if (typeof document !== 'undefined' && document.hidden) return uiFrameIntervalHiddenMs
  return uiFrameIntervalMs
}
/** 构建当前流程需要的数据结构。 */
function nextRecordSessionFromBackend(state: TelemetryStore, frame: TelemetryFrame): RecordSessionState {
  if (state.recordSession.phase !== 'recording') return state.recordSession
  if (!frame.recording && (frame.forceStatus?.safety?.latched || state.controlSafety.emergencyRequested)) {
    return { ...state.recordSession, phase: 'interrupted', phaseStartedAt: null, recorderFps: 0 }
  }
  return {
    ...state.recordSession,
    recorderFrameCount: Math.max(state.recordSession.recorderFrameCount, frame.frameCount),
    recorderFps: frame.recording ? Math.max(0, frame.resource.wsHz) : state.recordSession.recorderFps,
    recorderElapsedS: state.recordSession.phaseStartedAt
      ? Math.max(0, (Date.now() - state.recordSession.phaseStartedAt) / 1000)
      : state.recordSession.recorderElapsedS,
  }
}
/** 处理对应的用户交互。 */
function commitBackendFrame(set: TelemetryStoreSet, frame: TelemetryFrame, forceHistory: boolean) {
  const now = Date.now()
  let historyCommitted = false
  set((state) => {
    const shouldCommitHistory =
      forceHistory
      || state.history.length === 0
      || lastBackendHistoryCommitAt === 0
      || now - lastBackendHistoryCommitAt >= chartHistoryIntervalMs
    const nextFrame = !mockMode || state.dangerOverride === null ? frame : { ...frame, dangerIndex: state.dangerOverride }
    const unlatched = frame.halOk && frame.wsOk && frame.forceStatus?.safety?.latched === false
    const safety = state.controlSafety
    const acknowledged = unlatched && safety.acknowledgeAfterFrame !== null
      && backendSafetyFrameSequence > safety.acknowledgeAfterFrame
    // R-01：后端锁存 → 解锁发生在别处（设置页卡片、录制页、其他标签页、命令行），本页没走 acknowledgeSafety，也要同步释放。
    const releasedElsewhere = !acknowledged && unlatched && safety.emergencyRequested && safety.latchObserved
      && !safety.emergencyPending && !safety.acknowledging
    if (acknowledged || releasedElsewhere) persistEmergencyIntent(false)
    historyCommitted = shouldCommitHistory
    const nativePatch = pendingNative !== null && now - lastNativeCommitAt >= NATIVE_COMMIT_INTERVAL_MS
      ? { native: pendingNative } : {}
    if ('native' in nativePatch) {
      pendingNative = null
      lastNativeCommitAt = now
    }
    return {
      ...nativePatch,
      tick: state.tick + 1,
      frame: nextFrame,
      ...(acknowledged || releasedElsewhere ? { controlSafety: { ...initialControlSafety(), generation: safety.generation } } : {}),
      ...(releasedElsewhere ? { logs: appendLog(state.logs, makeLog('INFO', '后端急停锁存已在别处确认解除，界面同步解除锁定；伺服保持断开', '[SAFETY]')) } : {}),
      telemetryLink: {
        state: 'live',
        lastFrameReceivedAt: lastBackendFrameReceivedAt ?? now,
      },
      recording: !controlSafetyBlockReason(state, false) && nextFrame.recording,
      episodeCount: nextFrame.episodeCount,
      frameCount: nextFrame.frameCount,
      recordSession: nextRecordSessionFromBackend(state, nextFrame),
      ...(shouldCommitHistory ? { history: appendTelemetryHistory(state.history, telemetrySampleFromFrame(frame, state.config)) } : {}),
    }
  })
  lastBackendFrameCommitAt = now
  if (historyCommitted) lastBackendHistoryCommitAt = now
}
/** 描述当前方法的功能边界。 */
function flushPendingBackendFrame(set: TelemetryStoreSet, get: TelemetryStoreGet, force = false) {
  const frame = pendingBackendFrame
  if (!frame) return
  const now = Date.now()
  const intervalMs = currentUiFrameIntervalMs()
  if (!force && lastBackendFrameCommitAt > 0 && now - lastBackendFrameCommitAt < intervalMs) {
    schedulePendingBackendFrame(set, get)
    return
  }
  pendingBackendFrame = null
  commitBackendFrame(set, frame, force)
}
/** 描述当前方法的功能边界。 */
function schedulePendingBackendFrame(set: TelemetryStoreSet, get: TelemetryStoreGet) {
  if (backendFrameDelayTimer !== null || backendFrameRaf !== null) return
  const intervalMs = currentUiFrameIntervalMs()
  const elapsed = lastBackendFrameCommitAt > 0 ? Date.now() - lastBackendFrameCommitAt : intervalMs
  const delayMs = Math.max(0, intervalMs - elapsed)
  backendFrameDelayTimer = window.setTimeout(() => {
    backendFrameDelayTimer = null
   /** 描述当前方法的功能边界。 */
   const flush = () => {
      backendFrameRaf = null
      flushPendingBackendFrame(set, get)
    }
    if (typeof window.requestAnimationFrame === 'function') {
      backendFrameRaf = window.requestAnimationFrame(flush)
      return
    }
    flush()
  }, delayMs)
}
/** 描述当前方法的功能边界。 */
function enqueueBackendFrame(set: TelemetryStoreSet, get: TelemetryStoreGet, frame: TelemetryFrame) {
  const urgent = backendFrameCommitIsUrgent(get().frame, frame)
  pendingBackendFrame = frame
  if (urgent) {
    clearPendingBackendFrameFlush()
    pendingBackendFrame = frame
    flushPendingBackendFrame(set, get, true)
    return
  }
  schedulePendingBackendFrame(set, get)
}
/** 删除对应数据并同步界面状态。 */
function startBackendStaleWatchdog(set: TelemetryStoreSet, get: TelemetryStoreGet) {
  if (backendStaleWatchdogTimer !== null) return
  backendStaleWatchdogTimer = window.setInterval(() => {
    const receivedAt = lastBackendFrameReceivedAt
    if (
      get().telemetryLink.state === 'live'
      && receivedAt !== null
      && Date.now() - receivedAt > telemetryStaleAfterMs
    ) {
      set((state) => ({
        telemetryLink: { state: 'stale', lastFrameReceivedAt: receivedAt },
        frame: { ...state.frame, wsOk: false },
        controlSafety: interruptedControlSafety(state.controlSafety),
      }))
    }
  }, 250)
}
function stopBackendStaleWatchdog() {
  if (backendStaleWatchdogTimer !== null) window.clearInterval(backendStaleWatchdogTimer)
  backendStaleWatchdogTimer = null
}
function clearPendingBackendFrameFlush() {
  if (backendFrameDelayTimer !== null) {
    window.clearTimeout(backendFrameDelayTimer)
    backendFrameDelayTimer = null
  }
  if (backendFrameRaf !== null && typeof window.cancelAnimationFrame === 'function') {
    window.cancelAnimationFrame(backendFrameRaf)
  }
  backendFrameRaf = null
  pendingBackendFrame = null
  lastBackendFrameCommitAt = 0
  lastBackendHistoryCommitAt = 0
  pendingNative = null
  lastNativeCommitAt = 0
  lastNativeDiscreteKey = ''
}

// 设置卡会展开整组旧值。将实际改动的字段合入前一次写入结果，保留快照的其他字段。

/** 应用当前现场硬件的前端配置迁移。 */
export function normalizeConfig(config: AppConfig): AppConfig {
  if ('homeOnStartup' in config.motion) {
    const motion = { ...config.motion }
    delete motion.homeOnStartup
    config = { ...config, motion }
  }
  // 只迁移已发布的旧默认路径，保留用户后来确认的稳定绑定。
  const oldGlobalIdentities = [
    'USB\\VID_0ABD&PID_8050&MI_00\\7&1396F44D&0&0000',
    'USB\\VID_0ABD&PID_8050&MI_00\\7&124CCBA8&0&0000',
  ]
  if (oldGlobalIdentities.includes(config.cameras.globalIdentity ?? '')) {
    const cameras = { ...config.cameras, global: defaultConfig.cameras.global, globalIdentity: defaultConfig.cameras.globalIdentity }
    const oldWristIdentities = [
      'USB\\VID_0ABD&PID_8050&MI_00\\7&398F0A3&0&0000',
      'USB\\VID_0ABD&PID_8050&MI_00\\7&7861A93&0&0000',
      'USB\\VID_0ABD&PID_8050&MI_00\\8&3724732E&0&0000',
    ]
    for (const role of ['wristLeft', 'wristRight'] as const) {
      if (oldWristIdentities.includes(cameras[`${role}Identity`] ?? '')) {
        cameras[role] = 'index -1'
        cameras[`${role}Identity`] = ''
      }
    }
    config = { ...config, cameras }
  }
  const hasExplicitCameraIdentity = (['globalIdentity', 'wristLeftIdentity', 'wristRightIdentity'] as const)
    .some((key) => config.cameras[key] && config.cameras[key] !== defaultConfig.cameras[key])
  const hasPreviousImx258CameraDefaults =
    config.cameras.global === 'AR0234 / index 1'
    && config.cameras.wristLeft === 'IMX258 / index 2'
    && config.cameras.wristRight === 'IMX258 / index 0'
  const hasPreviousImx335CameraDefaults =
    config.cameras.global === 'IMX335 / index 1'
    && config.cameras.wristLeft === 'IMX335 / index 2'
    && config.cameras.wristRight === 'IMX335 / index 0'
  const hasLegacyReversedWristCameras =
    config.cameras.global === 'AR0234 / index 2'
    && config.cameras.wristLeft === 'IMX258 / index 1'
    && config.cameras.wristRight === 'IMX258 / index 0'
  const hasLegacyCyclicCameraRoles =
    config.cameras.global === 'AR0234 / index 2'
    && config.cameras.wristLeft === 'IMX258 / index 0'
    && config.cameras.wristRight === 'IMX258 / index 1'
  const hasStalePicoIp = config.picoVision.ip === '10.90.132.51'
  if (
    !hasPreviousImx258CameraDefaults
    && !hasPreviousImx335CameraDefaults
    && !hasLegacyReversedWristCameras
    && !hasLegacyCyclicCameraRoles
    && !hasStalePicoIp
  ) {
    return config
  }
  const next = cloneConfig(config)
  if (!hasExplicitCameraIdentity && (
    hasPreviousImx258CameraDefaults
    || hasPreviousImx335CameraDefaults
    || hasLegacyReversedWristCameras
    || hasLegacyCyclicCameraRoles
  )) {
    next.cameras = {
      ...next.cameras,
      global: defaultConfig.cameras.global,
      globalIdentity: defaultConfig.cameras.globalIdentity,
      wristLeft: defaultConfig.cameras.wristLeft,
      wristLeftIdentity: defaultConfig.cameras.wristLeftIdentity,
      wristRight: defaultConfig.cameras.wristRight,
      wristRightIdentity: defaultConfig.cameras.wristRightIdentity,
    }
  }
  if (hasStalePicoIp) {
    next.picoVision = {
      ...next.picoVision,
      ip: defaultConfig.picoVision.ip,
      gateway: defaultConfig.picoVision.gateway,
      ifIndex: defaultConfig.picoVision.ifIndex,
    }
  }
  return next
}
/** 计算对应的业务值或展示值。 */
export function diagnosticsFromHardwareStatus(
  diagnostics: DiagnosticItem[],
  status: Awaited<ReturnType<typeof fetchHardwareStatus>>,
): DiagnosticItem[] {
  return diagnostics.map((item) => {
    if (item.key === 'hal-health' && (status.runtime?.backendDeployment || status.runtime?.halDeployment)) {
      const backendDeployment = status.runtime?.backendDeployment
      const halDeployment = status.runtime?.halDeployment
      const restartMessages = [backendDeployment, halDeployment]
        .filter((deployment) => deployment?.restartRequired)
        .map((deployment) => deployment?.message)
        .filter((message): message is string => Boolean(message))
      const restartRequired = Boolean(backendDeployment?.restartRequired || halDeployment?.restartRequired)
      return {
        ...item,
        status: restartRequired ? 'warn' : 'ok',
        remediation: restartMessages.join('; ') || halDeployment?.message || backendDeployment?.message || item.remediation,
      }
    }
    if (item.key.startsWith('cam-') && status.camera) {
      return { ...item, status: status.camera.ok ? 'ok' : 'error', remediation: status.camera.message }
    }
    if (item.key.startsWith('ati-') && status.force) {
      if (status.force.source === 'hkvl_serial') {
        return {
          ...item,
          status: 'pending',
          remediation: '当前数据源为 HAL 原生 HKVL-36A；NI-DAQ 探测已跳过',
        }
      }
      return { ...item, status: status.force.ok ? 'ok' : 'error', remediation: status.force.message }
    }
    if (item.key === 'gripper' && status.gripper) {
      return {
        ...item,
        status: status.gripper.ok === true ? 'ok' : status.gripper.ok === null ? 'pending' : 'error',
        remediation: status.gripper.message,
      }
    }
    if (item.key === 'omega7' && status.omega7) {
      return { ...item, status: status.omega7.ok ? 'ok' : 'error', remediation: status.omega7.message }
    }
    return item
  })
}

/** 计算对应的业务值或展示值。 */
function clamp(value: number, min: number, max: number) {
  return Math.min(max, Math.max(min, value))
}
/** 构建当前流程需要的数据结构。 */
function advanceRecordSession(session: RecordSessionState): RecordSessionState {
  if (session.phase === 'idle') return session

  const now = Date.now()
  const phaseStartedAt = session.phaseStartedAt ?? now
  const elapsedS = Math.max(0, (now - phaseStartedAt) / 1000)
  const totalS =
    session.phase === 'recording'
      ? session.episodeTimeS
      : session.phase === 'resetting'
        ? session.resetTimeS
        : -1
  const recorderFrameCount =
    session.phase === 'recording'
      ? Math.max(session.recorderFrameCount, Math.floor(elapsedS * 30))
      : session.recorderFrameCount
  const recorderFps =
    session.phase === 'recording'
      ? 29.7 + Math.sin(now / 850) * 0.25
      : session.phase === 'saving' || session.phase === 'finishing'
        ? session.recorderFps
        : 0
  const recorderLateFrames =
    session.phase === 'recording' && elapsedS > 12 && Math.floor(elapsedS) % 17 === 0
      ? Math.max(session.recorderLateFrames, 1)
      : session.recorderLateFrames

  return {
    ...session,
    phaseStartedAt,
    recorderElapsedS: elapsedS,
    recorderTotalS: totalS,
    recorderFrameCount,
    recorderFps,
    recorderLateFrames,
  }
}

let backendSafetyFrameSequence = 0
let autoRequestId = 0
let backendLeaseSession: ReturnType<typeof createControlLeaseSession> | null = null

/** 网络成功只说明请求返回；超时后仍保留急停门闩，允许再次发送急停。 */
async function safetyRequestWithDeadline(request: Promise<unknown>) {
  let timer: ReturnType<typeof setTimeout> | undefined
  try {
    await Promise.race([request, new Promise<never>((_, reject) => {
      timer = setTimeout(() => reject(new Error('安全请求超时，未确认硬件状态')), 5_000)
    })])
  } finally {
    if (timer !== undefined) clearTimeout(timer)
  }
}

function rejectUnsafeControl(get: TelemetryStoreGet, set: TelemetryStoreSet): boolean {
  const reason = controlSafetyBlockReason(get(), !mockMode)
  if (!reason) return false
  set((state) => ({ logs: appendLog(state.logs, makeLog('WARNING', reason, '[SAFETY]')) }))
  return true
}


function assertControlGeneration(get: TelemetryStoreGet, generation: number) {
  if (get().controlSafety.generation !== generation) throw new Error('控制流程已被安全事件取消，请重新操作')
  const reason = controlSafetyBlockReason(get(), !mockMode)
  if (reason) throw new Error(reason)
}

function interruptedControlSafety(safety: ControlSafetyState): ControlSafetyState {
  return { ...safety, generation: safety.generation + 1, emergencyPending: false,
    acknowledging: false, acknowledgeAfterFrame: null,
    emergencyError: safety.emergencyRequested ? '遥测中断，未确认硬件状态' : safety.emergencyError }
}

export const useTelemetryStore = create<TelemetryStore>((set, get) => ({
  tick: 0,
  frame: emptyFrame,
  history: [],
  logs: [makeLog('INFO', mockMode ? 'M0 test telemetry fixture started at 30Hz' : 'Backend telemetry initializing', '[BACKEND]')],
  config: defaultConfig,
  recording: false,
  autoRunning: false,
  episodeCount: 42,
  frameCount: 0,
  logPanelOpen: false,
  controlSafety: initialSessionControlSafety(),
  observerMode: false,
  setObserverMode: (observe) => {
    // 沿用关闭控制连接的执行侧保护；只切换租约，不自动解除急停或使能。
    get().stopBackend()
    backendObserverMode = observe
    set({ observerMode: observe })
    get().startBackend()
  },
  controlLease: initialControlLease(!mockMode),
  dangerOverride: null,
  recordSession: initialRecordSession,
  mockTimer: null,
  backendWs: null,
  native: null,
  nativeConfig: null,
  backendReconnectTimer: null,
  backendReconnectAttempts: 0,
  telemetryLink: { state: 'connecting', lastFrameReceivedAt: null },

/** 启动对应流程。 */
startMock: () => {
    if (get().mockTimer) return
    const timer = window.setInterval(() => {
      backendSafetyFrameSequence += 1
      set((state) => {
        const recordSession = advanceRecordSession(state.recordSession)
        const frame = buildFrame({ ...state, recordSession })
        const tick = state.tick + 1
        let logs = state.logs
        if (tick % 25 === 0) {
          logs = appendLog(
            logs,
            makeLog('INFO', `Frame ${frame.frameCount} OK, ws=${frame.resource.wsHz}Hz`, '[BACKEND]'),
          )
        }
        if (frame.dangerIndex > 0.82 && tick % 20 === 0) {
          logs = appendLog(logs, makeLog('WARNING', `danger_index=${frame.dangerIndex.toFixed(2)}`, '[SAFETY]'))
        }
        return {
          tick,
          frame,
          ...(state.controlSafety.acknowledgeAfterFrame !== null
            && backendSafetyFrameSequence > state.controlSafety.acknowledgeAfterFrame
            && frame.forceStatus?.safety?.latched === false
            ? { controlSafety: { ...initialControlSafety(), generation: state.controlSafety.generation } } : {}),
          telemetryLink: { state: 'live', lastFrameReceivedAt: Date.now() },
          recordSession,
          frameCount: frame.frameCount,
          history: state.history.length === 0 || tick % Math.max(1, Math.round(chartHistoryIntervalMs / mockTelemetryIntervalMs)) === 0
            ? appendTelemetryHistory(state.history, telemetrySampleFromFrame(frame, state.config))
            : state.history,
          logs,
        }
      })
    }, mockTelemetryIntervalMs)
    set({ mockTimer: timer })
  },

/** 停止对应流程。 */
stopMock: () => {
    const timer = get().mockTimer
    if (timer) window.clearInterval(timer)
    set((state) => ({
      mockTimer: null,
      ...(timer ? {
        frame: { ...state.frame, wsOk: false },
        telemetryLink: { state: 'offline' as const, lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
      } : {}),
    }))
  },

/** 启动对应流程。 */
startBackend: () => {
    if (get().backendWs) return
    backendObserverMode ??= new URL(wsUrl).searchParams.get('mode') === 'observe'
      || new URLSearchParams(window.location.search).get('mode') === 'observe'
    set({ observerMode: backendObserverMode })
    const connectionGeneration = ++backendConnectionGeneration
    const connectionIsCurrent = () => backendConnectionGeneration === connectionGeneration
    startBackendStaleWatchdog(set, get)
    installBackendVisibilityFlush(set, get)
    set((state) => ({
      controlLease: initialControlLease(),
      telemetryLink: { state: 'connecting', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
    }))
    clearPendingBackendFrameFlush()
    const reconnectTimer = get().backendReconnectTimer
    if (reconnectTimer) {
      window.clearTimeout(reconnectTimer)
      set({ backendReconnectTimer: null })
    }
    // 新平台原生配置（轴映射 / 软限位 / 相机）：组遥测帧要用，失败则下一次重连再取。
    void fetchNativeConfig()
      .then((nativeConfig) => { if (connectionIsCurrent()) set({ nativeConfig }) })
      .catch((error) => {
        if (!connectionIsCurrent()) return
        set((state) => ({
          logs: appendLog(state.logs, makeLog('ERROR', `原生配置读取失败：${String(error)}`, '[BACKEND]')),
        }))
      })
    // B-35 第 5 步：旧平台的 /api/settings（整份 AppConfig）、参数快照、硬件探测在新平台没有对应接口，不再拉取；
    // 页面改读原生快照与 /api/config（nativeConfig），store.config 只剩旧组件的本地默认值。
    let ws: WebSocket
    try {
      const target = new URL(wsUrl)
      if (backendObserverMode) target.searchParams.set('mode', 'observe')
      else target.searchParams.delete('mode')
      ws = new WebSocket(target.toString())
    } catch (error) {
      backendConnectionGeneration += 1
      stopBackendStaleWatchdog()
      removeBackendVisibilityFlush()
      set((state) => ({
        frame: { ...state.frame, wsOk: false },
        telemetryLink: { state: 'offline', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
        logs: appendLog(state.logs, makeLog('ERROR', `Backend WebSocket 创建失败：${String(error)}`, '[BACKEND]')),
      }))
      return
    }
    backendLeaseSession?.dispose()
    let transportRestartReason: string | null = null
    const leaseSession = createControlLeaseSession({
      isCurrent: () => connectionIsCurrent() && get().backendWs === ws,
      close: (reason, restartRequired) => {
        if (restartRequired) transportRestartReason = reason
        try {
          set((state) => ({ logs: appendLog(state.logs, makeLog('WARNING', `安全租约关闭连接：${reason}`, '[SAFETY]')) }))
        } finally {
          ws.close()
        }
      },
      publish: (controlLease) => {
        if (!connectionIsCurrent() || get().backendWs !== ws) return
        const invalidated = get().controlLease.status === 'active' && controlLease.status !== 'active'
        set((state) => ({ controlLease,
          ...(invalidated ? { controlSafety: interruptedControlSafety(state.controlSafety), autoRunning: false } : {}),
        }))
      },
    })
    backendLeaseSession = leaseSession
    if (backendObserverMode) {
      leaseSession.dispose()
      set({ controlLease: { ...initialControlLease(), reason: '只读观察模式，未申请控制权' } })
    }
    const translator = new NativeWireTranslator(() => get().nativeConfig)
    ws.onopen = () => {
      if (get().backendWs !== ws) return
      set((state) => ({
        // 新平台不设页面级控制租约：运动门控（ARMED、软限位、急停锁存）全部在原生网关 / safety_supervisor。
        controlLease: backendObserverMode ? state.controlLease
          : { required: false, status: 'active', sessionId: null, expiresAt: null, reason: '' },
        backendReconnectAttempts: 0,
        telemetryLink: { state: 'connecting', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
        logs: appendLog(state.logs, makeLog('INFO', `Backend WebSocket connected: ${wsUrl}`, '[BACKEND]')),
      }))
    }
    ws.onmessage = (event) => {
      if (get().backendWs !== ws || !connectionIsCurrent()) return
      let raw: unknown
      try {
        raw = JSON.parse(String(event.data))
      } catch {
        raw = null
      }
      if (isNativeSnapshot(raw)) {
        // 原生快照 → 旧格式消息，逐条走下面原有的处理（B-35 过渡：页面迁完后直接读 store.native）
        const key = nativeDiscreteKey(raw)
        if (key !== lastNativeDiscreteKey) {                // 离散状态跳变：立即提交（急停、录制状态不能等）
          lastNativeDiscreteKey = key
          pendingNative = null
          lastNativeCommitAt = Date.now()
          set({ native: raw })
        } else {
          pendingNative = raw                                // 连续量：随下一次 frame 提交（≤10 Hz）
        }
        // R-08：翻译结果直接是对象，不再 stringify 后又 parse（20 Hz）
        for (const message of translator.translate(raw)) handleWireMessage(message)
        return
      }
      handleWireMessage(raw)
    }
    const handleWireMessage = (message: unknown) => {
      let telemetryMessage = false
      try {
        if (!isWireRecord(message)) throw new Error('WebSocket 消息格式无效')
        if (leaseSession.receive(message)) return
        if (message.type === 'record_status' && isWireRecord(message.data)
          && message.data.active === true && message.data.recording === false && message.data.safetyInterrupted === true) {
          const status = message.data as RecordStatusApi
          set((state) => ['idle', 'recording', 'interrupted'].includes(state.recordSession.phase) ? {
            recording: false,
            recordSession: recordSessionFromStatus(state, status, state.recordSession.datasetName, state.recordSession.task),
          } : {})
          return
        }
        if (message.type === 'telemetry') {
          telemetryMessage = true
          if (wireFrameIsLatched(message.data)) {
            if (!get().controlSafety.emergencyRequested) {
              persistEmergencyIntent(true)
              set((state) => ({
                controlSafety: { ...initialControlSafety(), generation: state.controlSafety.generation + 1, emergencyRequested: true,
                  latchObserved: true },
                autoRunning: false,
              }))
            } else if (!get().controlSafety.latchObserved) {
              set((state) => ({ controlSafety: { ...state.controlSafety, latchObserved: true } }))
            }
          }
          const frame = parseTelemetryFrame(message.data)
          backendSafetyFrameSequence += 1
          lastBackendFrameReceivedAt = Date.now()
          enqueueBackendFrame(set, get, frame)
          // 说明当前代码块的功能用途。
          return
        }
        if (message.type === 'log') {
          const entry = parseLogEntry(message.data)
          set((state) => ({ logs: appendLog(state.logs, entry) }))
          return
        }
        if (message.type === 'config') {
          set({ config: normalizeConfig(message.data as AppConfig) })
        }
      } catch (error) {
        if (telemetryMessage) {
          leaseSession.revoke('遥测数据无效，控制租约已撤销')
          clearPendingBackendFrameFlush()
          set((state) => ({
            frame: { ...state.frame, wsOk: false },
            telemetryLink: { state: 'stale', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
            controlSafety: interruptedControlSafety(state.controlSafety),
          }))
        }
        set((state) => ({
          logs: appendLog(state.logs, makeLog('WARNING', `backend ws message ignored: ${String(error)}`, '[BACKEND]')),
        }))
      }
    }
    ws.onerror = () => {
      if (get().backendWs !== ws) return
      leaseSession.dispose()
      backendConnectionGeneration += 1
      clearPendingBackendFrameFlush()
      set((state) => ({
        frame: { ...state.frame, wsOk: false },
        telemetryLink: { state: 'offline', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
        logs: appendLog(state.logs, makeLog('ERROR', 'Backend WebSocket error', '[BACKEND]')),
        controlSafety: interruptedControlSafety(state.controlSafety),
        controlLease: { ...initialControlLease(), status: 'expired', reason: '连接错误，控制租约已撤销' },
      }))
    }
    ws.onclose = (event) => {
      if (get().backendWs !== ws) {
        return
      }
      leaseSession.dispose()
      backendConnectionGeneration += 1
      clearPendingBackendFrameFlush()
      if (event.code === 1008 || transportRestartReason !== null) {
        set((state) => ({
          backendWs: null,
          backendReconnectTimer: null,
          controlSafety: interruptedControlSafety(state.controlSafety),
          controlLease: { ...initialControlLease(), status: 'expired', reason: transportRestartReason ?? '另一页面持有控制权；可切换到观察模式，或稍后显式重连' },
          frame: { ...state.frame, wsOk: false },
          telemetryLink: { state: 'offline', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
        }))
        return
      }
      const attempts = get().backendReconnectAttempts + 1
      // 指数退避重连，避免后端重启时前端持续打满连接请求。
      const delayMs = Math.min(1000 * 2 ** Math.min(attempts - 1, 4), 15000)
      const reconnectTimer = window.setTimeout(() => {
        set({ backendReconnectTimer: null })
        get().startBackend()
      }, delayMs)
      set((state) => ({
        backendWs: null,
        backendReconnectTimer: reconnectTimer,
        backendReconnectAttempts: attempts,
        controlSafety: interruptedControlSafety(state.controlSafety),
        controlLease: { ...initialControlLease(), status: 'expired', reason: '连接断开，控制租约已撤销' },
        frame: { ...state.frame, wsOk: false },
        telemetryLink: { state: 'offline', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
        logs: appendLog(
          state.logs,
          makeLog(
            'WARNING',
            `Backend WebSocket closed; reconnecting in ${(delayMs / 1000).toFixed(0)}s (code=${event.code})`,
            '[BACKEND]',
          ),
        ),
      }))
    }
    set({ backendWs: ws })
  },

/** 停止对应流程。 */
stopBackend: () => {
    backendLeaseSession?.dispose()
    backendLeaseSession = null
    backendConnectionGeneration += 1
    const ws = get().backendWs
    // 先停止传输，再通知显示订阅；显示层抛错也不能保持旧租约续租。
    if (ws) {
      ws.onopen = null
      ws.onmessage = null
      ws.onerror = null
      ws.onclose = null
      ws.close()
    }
    const timer = get().backendReconnectTimer
    if (timer) window.clearTimeout(timer)
    stopBackendStaleWatchdog()
    removeBackendVisibilityFlush()
    clearPendingBackendFrameFlush()
    set((state) => ({
      backendWs: null,
      backendReconnectTimer: null,
      backendReconnectAttempts: 0,
      telemetryLink: { state: 'offline', lastFrameReceivedAt: state.telemetryLink.lastFrameReceivedAt },
      controlSafety: interruptedControlSafety(state.controlSafety),
      controlLease: { ...initialControlLease(get().controlLease.required), status: 'expired', reason: '连接已停止，控制租约已撤销' },
    }))
  },

/** 设置当前流程的对应状态。 */
setLogPanelOpen: (open) => set({ logPanelOpen: open }),

/** 急停：先发请求并接住失败，再上本地门闩（显示与存储异常不能阻断请求发送）。 */
triggerEmergencyStop: () => {
    const generation = get().controlSafety.generation + 1
    // 先发急停并接住失败；显示订阅或存储异常不能使硬件请求根本没有发送。
    void safetyRequestWithDeadline(emergencyStopApi()).then(() => {
      if (get().controlSafety.generation !== generation) return
      set((state) => ({
        controlSafety: { ...state.controlSafety, emergencyPending: false },
        logs: appendLog(state.logs, makeLog('WARNING', '急停请求已返回；保持保护，核查硬件反馈后再确认安全态', '[SAFETY]')),
      }))
    }).catch((error) => {
      if (get().controlSafety.generation !== generation) return
      set((state) => ({
        controlSafety: { ...state.controlSafety, emergencyPending: false, emergencyError: String(error) },
        logs: appendLog(state.logs, makeLog('ERROR', `急停未确认：${String(error)}；请使用实体急停并检查设备`, '[SAFETY]')),
      }))
    })
    persistEmergencyIntent(true)
    set((state) => ({
      controlSafety: { ...initialControlSafety(), generation, emergencyRequested: true, emergencyPending: true },
      recording: false,
      autoRunning: false,
      logPanelOpen: true,
      recordSession: {
        ...state.recordSession,
        phase: state.recordSession.phase === 'recording' || state.recordSession.phase === 'interrupted' ? 'interrupted' : state.recordSession.phase === 'starting' ? 'idle' : state.recordSession.phase,
        phaseStartedAt: null,
        recorderFps: 0,
        recorderElapsedS: state.recordSession.recorderElapsedS,
        recorderTotalS: -1,
        resetPending: false,
        resetReturnedSides: [],
        resetReady: false,
        returnOriginInFlight: false,
      },
      logs: appendLog(state.logs, makeLog('ERROR', '操作员请求急停，禁止新运动；尚未确认硬件停止', '[SAFETY]')),
    }))
  },

/** 设置当前流程的对应状态。 */
setAutoRunning: (running) => {
    if (running && rejectUnsafeControl(get, set)) return
    const requestId = ++autoRequestId
    const generation = get().controlSafety.generation
    if (!running) set({ autoRunning: false })
    void (running ? startAutoExecution() : stopAutoExecution()).then(() => {
      if (requestId !== autoRequestId) return
      if (running) assertControlGeneration(get, generation)
      set((state) => ({
        autoRunning: running,
        logs: appendLog(state.logs, makeLog(running ? 'INFO' : 'WARNING', running ? 'Auto policy loop started' : 'Auto policy loop stopped', '[POLICY]')),
      }))
    }).catch((error) => {
      if (requestId !== autoRequestId) return
      set((state) => ({
        autoRunning: false,
        logs: appendLog(state.logs, makeLog('ERROR', `auto command failed: ${String(error)}`, '[POLICY]')),
      }))
    })
  },

/** 设置当前流程的对应状态。 */
setDangerOverride: (danger) => {
    if (!mockMode) return
    set((state) => ({
      dangerOverride: danger,
      frame: {
        ...state.frame,
        dangerIndex: danger ?? state.frame.dangerIndex,
      },
    }))
  },

/** 应用对应配置或状态。 */
acknowledgeSafety: () => {
    if (!canAcknowledgeControlSafety(get())) return
    const current = get()
    if (!mockMode && current.native && current.frame.forceStatus?.safety?.latched === false && current.controlSafety.emergencyRequested) {
      // 新鲜遥测显示后端没有急停锁存（急停请求没送达，或已在别处确认后本页刷新过）：后端无可确认，核验后释放本地意图。
      persistEmergencyIntent(false)
      set((state) => ({
        controlSafety: { ...initialControlSafety(), generation: state.controlSafety.generation },
        logs: appendLog(state.logs, makeLog('INFO', '已核验：后端不在急停锁存，解除界面锁定；伺服保持断开', '[SAFETY]')),
      }))
      return
    }
    const generation = get().controlSafety.generation
    set((state) => ({ controlSafety: { ...state.controlSafety, acknowledging: true, emergencyError: null } }))
    void safetyRequestWithDeadline(acknowledgeSafetyApi())
      .then(() => {
        if (get().controlSafety.generation !== generation) return
        const acknowledgeAfterFrame = backendSafetyFrameSequence
        set((state) => ({
          controlSafety: { ...state.controlSafety, acknowledgeAfterFrame },
          logs: appendLog(state.logs, makeLog('INFO', '安全确认请求已返回，等待新的未锁存反馈；不会自动恢复运动', '[SAFETY]')),
        }))
        setTimeout(() => {
          const safety = get().controlSafety
          if (safety.generation !== generation || !safety.acknowledging || safety.acknowledgeAfterFrame !== acknowledgeAfterFrame) return
          set((state) => ({ controlSafety: { ...state.controlSafety, acknowledging: false, acknowledgeAfterFrame: null,
            emergencyError: '未获得安全解除反馈，请检查硬件后重试确认' } }))
        }, 5_000)
      })
      .catch((error) => {
        if (get().controlSafety.generation !== generation) return
        set((state) => ({
          controlSafety: { ...state.controlSafety, acknowledging: false, acknowledgeAfterFrame: null, emergencyError: String(error) },
          logs: appendLog(state.logs, makeLog('ERROR', `safety acknowledge failed: ${String(error)}`, '[SAFETY]')),
        }))
      })
  },

/** 描述当前方法的功能边界。 */
injectLog: (level, msg, channel) =>
    set((state) => ({
      logs: appendLog(state.logs, makeLog(level, msg, channel)),
    })),

}))


