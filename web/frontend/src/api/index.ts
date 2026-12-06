import type { Participation } from '../types'
import { nativeBase, nativePost, nativeWsUrl } from './nativeWire'
/*
 * 阅读导航 02｜前端契约与状态
 * 职责：封装后端 HTTP 请求、错误信息、相机 URL 与页面生命周期命令。
 * 先看：sendRuntimeLifecycleCommand → installRuntimeLifecycleOnClose → installRuntimeReleaseOnClose → installAutoShutdownOnClose。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import type {
  AppConfig,
  DatasetApi,
  DatasetCameraKeyApi,
  DatasetEpisodeApi,
  DatasetEpisodeStatusApi,
  ManualControlSide,
  MotionHomeReferenceConfig,
  MotionOriginConfig,
  MotionWorkOriginOffsetConfig,
  RecordQualityAssessment,
  RecordTrainingQuality,
} from '../types'

/** B-35 第 5 步：18082 兼容层已删除，所有接口都在原生网关（8080）。旧接口函数里还没迁的路径会得到 404。 */
export const apiBase = import.meta.env.VITE_API_BASE || nativeBase
/** 遥测走原生 /ws（8080），由 stores/telemetry 用 api/nativeWire 翻译。 */
export const wsUrl = import.meta.env.VITE_WS_URL || nativeWsUrl
export const mockMode = import.meta.env.MODE === 'test'

/** 旧形状命令（POST /api/...，{ok:false} 视为拒绝）。新平台只剩自动 / 使能等少数仍引用的旧入口在用，后端没有对应路由时会报 404。 */
async function postCommand(path: string, body?: unknown): Promise<unknown> {
  const apiPath = path.startsWith('/api/') ? path : `/api${path.startsWith('/') ? path : `/${path}`}`
  if (mockMode) return { ok: true, path, body, ts: Date.now() }
  const response = await fetch(`${apiBase}${apiPath}`, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    signal: AbortSignal.timeout(10_000),
  })
  const result = await response.json().catch(() => null) as { ok?: boolean; message?: string } | null
  if (!response.ok || result?.ok === false) throw new Error(result?.message ?? `HTTP ${response.status}`)
  return result
}









export interface MotionOriginDriftAxis {
  axis: string
  deltaPulse: number
  deltaUi: number
  absDeltaUi: number
  unit: 'um' | 'deg'
  threshold: number
}

export interface MotionOriginDriftSide {
  side: ManualControlSide
  baseline: 'current' | 'previous'
  axes: MotionOriginDriftAxis[]
}

export interface MotionOriginCaptureDrift {
  requiresConfirmation: boolean
  thresholds: {
    translationUm: number
    rotationDeg: number
  }
  sides: MotionOriginDriftSide[]
}

export interface ApiCommandError extends Error {
  status?: number
  code?: string
  payload?: unknown
  drift?: MotionOriginCaptureDrift
}

export type {
  DatasetApi,
  DatasetCameraKeyApi,
  DatasetCameraResolutionApi,
  DatasetEpisodeApi,
  DatasetEpisodeSampleApi,
  DatasetEpisodeStatusApi,
  DatasetFeatureApi,
  DatasetFeatureSummaryApi,
} from '../types'

export interface PolicyModelApi {
  id: string
  name: string
  status: string
  note: string
  latencyMs: number
  updatedAt: number
}

export interface FineTuneJobApi {
  id: string
  datasetId: string
  baseModel: string
  outputDir: string
  status: string
  createdAt: number
  updatedAt?: number
  message: string
}


export interface HardwareProbeStatus {
  camera?: { ok: boolean; message: string }
  force?: { ok: boolean | null; message: string; source?: 'nidaq' | 'hkvl_serial' | string }
  gripper?: {
    ok: boolean | null
    message: string
    ports?: Array<{ side: string; port: string; slaveId: number; baudrate: number }>
  }
  omega7?: {
    ok: boolean
    message: string
    hands?: Array<{
      side: string
      requestedId: number
      connected: boolean
      lastReadOk: boolean
      deviceId: number | string
      serial: string
    }>
  }
  pico?: { ok: boolean; message: string }
  runtime?: {
    backendDeployment?: {
      restartRequired?: boolean
      message?: string
      latestPath?: string | null
    }
    halDeployment?: {
      restartRequired?: boolean
      message?: string
      components?: Record<string, { pendingNext?: boolean }>
    }
  }
}
/** Probe hardware status without changing device state. */
export async function fetchHardwareStatus(): Promise<HardwareProbeStatus> {
  if (mockMode) return {}
  throw new Error('新平台没有旧硬件探测接口（节点状态见设置 → 系统连接）')
}

export class CommandTimeoutError extends Error {}




export interface WristCameraCandidate {
  index: number
  devicePath: string
  identity: string
  name: string
  preview?: string
  error?: string
}



export interface PicoCommandResponse {
  ok: boolean
  data?: {
    ok?: boolean
    message?: string
    stdout?: string
    stderr?: string
  }
  ts?: number
}
export interface PicoNetworkInfo {
  ifIndex: number
  gateway: string
  localIp: string
  interfaceAlias: string
  prefixLength: number
  selection: 'direct-subnet' | 'related-address' | 'system-route' | 'active-interface'
  changed: boolean
}
export interface PicoNetworkAutoConfigureResponse {
  ok: boolean
  data: {
    network: PicoNetworkInfo
    config: AppConfig
  }
  ts?: number
}



export interface MotionPreviousRestoreStatus {
  available: boolean
  restorable: boolean
  message: string
}

export interface MotionOriginResponse {
  ok: boolean
  data?: {
    origin?: MotionOriginConfig
    homeReference?: MotionHomeReferenceConfig
    workOriginOffset?: MotionWorkOriginOffsetConfig
    config?: AppConfig
    originCaptureDrift?: MotionOriginCaptureDrift
    previousRestore?: MotionPreviousRestoreStatus
  }
}



/** 启动对应流程。 */
/** 停止对应流程。 */
/** 从后端读取对应数据。 */

// 说明当前代码块的功能用途。

export interface RecordStatusApi {
  participation?: Participation
  safetyInterrupted?: boolean
  active?: boolean
  recording?: boolean
  datasetName?: string
  task?: string
  episodeIndex?: number
  savedEpisodes?: number
  sessionSavedEpisodes?: number
  frameCount?: number
  elapsedS?: number
  fps?: number
  resetPending?: boolean
  resetRequiredSides?: Array<'left' | 'right'>
  resetReturnedSides?: Array<'left' | 'right'>
  resetReady?: boolean
}

export interface RecordSessionCommandResponse {
  ok?: boolean
  data?: RecordStatusApi
  ts?: number
}

export interface RecordEpisodeSaveApi {
  id?: string
  episodeIndex?: number
  frames?: number
  durationS?: number
  lateFrames?: number
  maxForceLeft?: number
  maxForceRight?: number
  cameraDrops?: Partial<Record<DatasetCameraKeyApi, number>>
  cameraMinFps?: Partial<Record<DatasetCameraKeyApi, number>>
  cameraWorkerFallbacks?: string[]
  maxSkewMs?: number
  warnings?: string[]
  trainingQuality?: RecordTrainingQuality
  qualityAssessment?: RecordQualityAssessment
}

export interface SaveEpisodeResponse {
  ok?: boolean
  data?: {
    episode?: RecordEpisodeSaveApi
    status?: RecordStatusApi
  }
  ts?: number
}


/** 数据集浏览 / 复核走新平台网关（8080，B-32 接口形状同旧平台）；新建、导出、Hub 上传新后端没有，界面置灰。 */
export const datasetBase = nativeBase

/**
 * 读取本地数据集列表。
 *
 * 业务背景：复核页依赖该列表展示可见片段、结构摘要和本地数据集状态。
 *
 * 返回数据集摘要数组；模拟模式下返回空数组。
 * 当响应状态非成功状态时抛出错误。
 */
export async function fetchDatasets(): Promise<DatasetApi[]> {
  if (mockMode) return []
  const response = await fetch(`${datasetBase}/api/datasets`)
  if (!response.ok) throw new Error(`datasets fetch failed: ${response.status}`)
  const payload = await response.json() as { data?: { datasets?: DatasetApi[] } }
  return payload.data?.datasets ?? []
}

/**
 * 读取指定片段的复核详情。
 *
 * 业务背景：复核页需要按需查看特征形状、抽样轨迹和相机分辨率来源，
 * 该函数保留后端响应外层结构，只向调用方暴露数据里的片段。
 *
 * 第一个参数是本地数据集编号，必须是后端可解析的安全目录名。
 * 第二个参数是片段编号，例如“片段_000001”。
 * 返回后端片段详情；模拟模式下返回空值。
 * 当响应状态非成功状态时抛出错误。
 */
export async function fetchDatasetEpisodeApi(datasetId: string, episodeId: string): Promise<DatasetEpisodeApi | null> {
  if (mockMode) return null
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}/episodes/${encodeURIComponent(episodeId)}`)
  if (!response.ok) throw new Error(`episode fetch failed: ${response.status}`)
  const payload = await response.json() as { data?: { episode?: DatasetEpisodeApi } }
  return payload.data?.episode ?? null
}
/** 描述当前方法的功能边界。 */
export async function renameDatasetApi(datasetId: string, name: string) {
  if (mockMode) return { ok: true, data: {}, ts: Date.now() }
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}`, {
    method: 'PATCH',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ name }),
  })
  if (!response.ok) throw new Error(`dataset rename failed: ${response.status}`)
  return response.json() as Promise<unknown>
}
/** 描述当前方法的功能边界。 */
export async function saveDatasetReviewApi(datasetId: string) {
  if (mockMode) return { ok: true, data: {}, ts: Date.now() }
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}/review/save`, { method: 'POST' })
  if (!response.ok) throw new Error(`dataset review save failed: ${response.status}`)
  return response.json() as Promise<unknown>
}

/** 描述当前方法的功能边界。 */
export interface DatasetHubUploadRequest {
  repoId: string
  localPath?: string
  token?: string
  private?: boolean
  dryRun?: boolean
}

/** 删除对应数据并同步界面状态。 */
export async function deleteDatasetApi(datasetId: string) {
  if (mockMode) return { ok: true, data: {}, ts: Date.now() }
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}`, { method: 'DELETE' })
  if (!response.ok) throw new Error(`dataset delete failed: ${response.status}`)
  return response.json() as Promise<unknown>
}
/** 描述当前方法的功能边界。 */
export async function updateDatasetEpisodeApi(datasetId: string, episodeId: string, patch: { name?: string; status?: DatasetEpisodeStatusApi }) {
  if (mockMode) return { ok: true, data: {}, ts: Date.now() }
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}/episodes/${encodeURIComponent(episodeId)}`, {
    method: 'PATCH',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(patch),
  })
  if (!response.ok) throw new Error(`episode update failed: ${response.status}`)
  return response.json() as Promise<unknown>
}
/** 删除对应数据并同步界面状态。 */
export async function deleteDatasetEpisodeApi(datasetId: string, episodeId: string) {
  if (mockMode) return { ok: true, data: {}, ts: Date.now() }
  const response = await fetch(`${datasetBase}/api/datasets/${encodeURIComponent(datasetId)}/episodes/${encodeURIComponent(episodeId)}`, { method: 'DELETE' })
  if (!response.ok) throw new Error(`episode delete failed: ${response.status}`)
  return response.json() as Promise<unknown>
}

// 说明当前代码块的功能用途。

// 说明当前代码块的功能用途。
/** 设置当前流程的对应状态。 */
export const setSpeedMode = (mode: 'coarse' | 'medium' | 'fine') =>
  postCommand('/teleop/speed', { mode })


// 说明当前代码块的功能用途。
/** 发送或封装对应的后端命令。 */
export const emergencyStop = () => nativeCommand('/api/safety/estop')
/** 应用对应配置或状态。 */
export const acknowledgeSafety = () => nativeCommand('/api/safety/ack')

/** 原生接口命令：{success:false} 或网关不可达都抛错（store 的急停 / 复位逻辑靠异常判断失败）。急停不受前端门控拦截。 */
async function nativeCommand(path: string, body?: unknown) {
  if (mockMode) return { ok: true, path, body, ts: Date.now() }
  const r = await nativePost(path, body)
  if (!r.success) throw new Error(r.message || '后端拒绝请求')
  return r
}
/** 从后端读取对应数据。 */
export async function fetchModels(): Promise<{ models: PolicyModelApi[]; activeModelId: string }> {
  if (mockMode) return { models: [], activeModelId: '' }
  const response = await fetch(`${apiBase}/api/models`)
  if (!response.ok) throw new Error(`models fetch failed: ${response.status}`)
  const payload = await response.json() as { data?: { models?: PolicyModelApi[]; activeModelId?: string } }
  return { models: payload.data?.models ?? [], activeModelId: payload.data?.activeModelId ?? '' }
}
/** 发送或封装对应的后端命令。 */
export const importModelApi = (name: string, path = '') =>
  postCommand('/models/import', { name, path })
/** 启动对应流程。 */
export const startModelApi = (modelId: string) =>
  postCommand(`/models/${encodeURIComponent(modelId)}/start`)
/** 停止对应流程。 */
export const stopModelApi = (modelId: string) =>
  postCommand(`/models/${encodeURIComponent(modelId)}/stop`)
/** 启动对应流程。 */
export const startAutoExecution = (modelId?: string) =>
  postCommand('/auto/start', { modelId })
/** 停止对应流程。 */
export const stopAutoExecution = () =>
  postCommand('/auto/stop')
/** 发送或封装对应的后端命令。 */
export const queueAutoAction = (payload: unknown) =>
  postCommand('/auto/action', payload)
/** 发送或封装对应的后端命令。 */
export const dispatchNextAutoAction = () =>
  postCommand('/auto/dispatch_next')
/** 从后端读取对应数据。 */
export async function fetchFineTuneJobs(): Promise<FineTuneJobApi[]> {
  if (mockMode) return []
  const response = await fetch(`${apiBase}/api/fine_tune/jobs`)
  if (!response.ok) throw new Error(`fine-tune jobs fetch failed: ${response.status}`)
  const payload = await response.json() as { data?: { jobs?: FineTuneJobApi[] } }
  return payload.data?.jobs ?? []
}
/** 启动对应流程。 */
export const startFineTuneJobApi = (datasetId: string, baseModel: string, outputDir?: string) =>
  postCommand('/fine_tune/jobs', { datasetId, baseModel, outputDir })
/** 停止对应流程。 */
export const cancelFineTuneJobApi = (jobId: string) =>
  postCommand(`/fine_tune/jobs/${encodeURIComponent(jobId)}/cancel`)
