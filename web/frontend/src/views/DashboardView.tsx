/*
 * 阅读导航 01｜入口与界面
 * 职责：组合平台、双臂和硬件状态概览，提供设备与设置导航。
 * 先看：diagnosticState → cameraByKey → forceMagnitude → stateText。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import { Bot, Cpu, Gamepad2, Hand, Microscope, RadioTower, ShieldCheck, Waves } from 'lucide-react'
import type { ReactNode } from 'react'
import { useNavigate } from 'react-router-dom'
import { CameraPreview } from '../components/CameraPreview'
import { AxisGroupChart, ForceChart } from '../components/Charts'
import { forceChannelLevel, forceFeedbackLive, forceSampleReady, formatForceReadout, isForceVoltage, nativeForceLimits, reportedForceDanger } from '../forceDisplay'
import { MetricPill } from '../components/MetricPill'
import { UiSpace, UiTag, UiText } from '../components/ui'
import { forceChannels, forceSensorModelLabel } from '../data'
import { armLabel, frameSideForOperator, HW_COLUMNS, hwForOperator, operatorForHw, wristCameraForHw } from '../operatorSides'
import { numberArrayEqual, useFrameField } from '../stores/frameSelectors'
import { useTelemetryStore } from '../stores/telemetry'
import { armStatus, cameraStatus, driversStatus, followingStatus, forceStatus as nativeForceStatus, gripperStatus, handStatus, picoStatus, safetyStatus } from '../nativeStatus'
import type { HwSide, NativeConfig } from '../api/nativeWire'
import type { CameraTelemetry, ConnectionState, TelemetrySample } from '../types'

const semanticAxes = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw']
const fallbackCameraLabel: Record<CameraTelemetry['key'], string> = {
  microscope: '显微相机',
  global: '全局相机',
  wrist_left: '左腕相机',
  wrist_right: '右腕相机',
}
/** 兜底构造未出帧/未连接相机的预览遥测对象，确保主界面始终展示全部 4 路相机。 */
function resolveCamera(
  cameras: CameraTelemetry[],
  key: CameraTelemetry['key'],
  fallbackHealth: ConnectionState = 'pending',
): CameraTelemetry {
  const existing = cameras.find((camera) => camera.key === key)
  if (existing) return existing
  return {
    key,
    label: fallbackCameraLabel[key],
    fps: 0,
    timestampSkewMs: 0,
    frameAgeMs: 0,
    health: fallbackHealth,
  }
}
/** 优先从后端配置读取相机真实分辨率。 */
function formatCameraResolution(cfg: NativeConfig | null, key: CameraTelemetry['key']): string | undefined {
  const info = cfg?.camera_info?.[key]
  return info ? `${info.width}×${info.height}` : undefined
}
/** 计算对应的业务值或展示值。 */
function forceMagnitude(values: number[]) {
  return Math.sqrt(values.slice(0, 3).reduce((sum, value) => sum + value * value, 0))
}
/** 格式化对应数值用于界面展示。 */
function stateText(state: ConnectionState) {
  if (state === 'ok') return '正常'
  if (state === 'warn') return '注意'
  if (state === 'error') return '故障'
  if (state === 'checking') return '检查中'
  return '待确认'
}
/** 格式化对应数值用于界面展示。 */
function stateTone(state: ConnectionState): 'success' | 'warning' | 'error' | 'processing' | 'muted' {
  if (state === 'ok') return 'success'
  if (state === 'warn') return 'warning'
  if (state === 'error') return 'error'
  if (state === 'checking') return 'processing'
  return 'muted'
}
/** 格式化对应数值用于界面展示。 */
function formatAxisValue(value: number, index: number) {
  return index < 3 ? `${value.toFixed(1)} µm` : `${value.toFixed(2)}°`
}
/** 格式化对应数值用于界面展示。 */
function formatGripperValue(value: number | undefined) {
  return typeof value === 'number' && Number.isFinite(value) && value >= 0 ? `${value.toFixed(1)}mm` : '不可用'
}

const axisReadoutGroups = [
  { key: 'translation', label: '平移', start: 0, axes: semanticAxes.slice(0, 3) },
  { key: 'rotation', label: '旋转', start: 3, axes: semanticAxes.slice(3, 6) },
]

const forceReadoutGroups = [
  { key: 'force', label: '力', channels: forceChannels.slice(0, 3), start: 0 },
  { key: 'moment', label: '力矩', channels: forceChannels.slice(3, 6), start: 3 },
]
/** 渲染当前界面单元，并连接所需数据。 */
function HardwareStatusButton({
  label,
  state,
  value,
  detail,
  icon,
  onClick,
}: {
  label: string
  state: ConnectionState
  value: string
  detail: string
  icon: ReactNode
  onClick: () => void
}) {
  return (
    <button className={`hardware-status-button hardware-status-${state}`} type="button" onClick={onClick}>
      <span className="hardware-status-button-head">
        <span>{icon}{label}</span>
        <UiTag>{stateText(state)}</UiTag>
      </span>
      <b>{value}</b>
      <small>{detail}</small>
    </button>
  )
}
/** 渲染当前界面单元，并连接所需数据。 */
function DeviceChip({
  label,
  state,
  value,
  title,
  icon,
  onClick,
}: {
  label: string
  state: ConnectionState
  value: string
  title?: string
  icon: ReactNode
  onClick: () => void
}) {
  return (
    <button className={`device-chip device-chip-${state}`} type="button" onClick={onClick} title={title}>
      {icon}
      <span>{label}</span>
      <b>{value}</b>
    </button>
  )
}
/** 全局硬件状态（方案 B：顶部并排展示显微 + 全局两路相机预览，右侧为 4 项全局状态卡）。 */
function GlobalHardwarePanel() {
  const navigate = useNavigate()
  const native = useTelemetryStore((state) => state.native)
  const nativeConfig = useTelemetryStore((state) => state.nativeConfig)
  const wsHz = useTelemetryStore((state) => state.frame.resource.wsHz)
  const cameras = useTelemetryStore((state) => state.frame.cameras)
  const wsLive = useTelemetryStore((state) => state.telemetryLink.state === 'live' && state.frame.wsOk)
  const requested = useTelemetryStore((state) => state.controlSafety.emergencyRequested)
  const snap = wsLive ? native : null
  const drivers = driversStatus(snap, wsHz)
  const pico = picoStatus(snap)
  const microscope = cameraStatus(snap, nativeConfig, 'microscope')
  const safety = safetyStatus(snap)
  const safetyState: ConnectionState = requested ? 'error' : safety.state
  const microscopeCamera = resolveCamera(cameras, 'microscope', microscope.state)
  const globalCamera = resolveCamera(cameras, 'global')
 /** 描述当前方法的功能边界。 */
 const go = (hash: string) => navigate(`/settings#${hash}`)

  return (
    <section className="hardware-panel global-hardware-panel">
      <div className="hardware-section-title">
        <span><ShieldCheck size={18} />全局硬件状态</span>
        <UiSpace size={6} wrap>
          <MetricPill state={drivers.state} label="ROS 2" />
          <MetricPill state={microscopeCamera.health} label="显微相机" />
          <MetricPill state={globalCamera.health} label="全局相机" />
          <MetricPill state={pico.state} label="PICO 4" />
          <MetricPill state={safetyState} label={requested ? '已请求急停' : safety.value} />
        </UiSpace>
      </div>
      <div className="global-hardware-layout">
        <div className="global-camera-pair">
          <CameraPreview
            camera={microscopeCamera}
            compact
            streamWidth={960}
            allowFullscreen
            resolution={formatCameraResolution(nativeConfig, 'microscope')}
            onClick={() => go('camera-microscope')}
          />
          <CameraPreview
            camera={globalCamera}
            compact
            allowFullscreen
            resolution={formatCameraResolution(nativeConfig, 'global')}
            onClick={() => go('camera-global')}
          />
        </div>
        <div className="global-hardware-grid">
          <HardwareStatusButton
            label="ROS 2 驱动节点"
            state={drivers.state}
            value={drivers.value}
            detail={drivers.detail}
            icon={<RadioTower size={15} />}
            onClick={() => go('nodes')}
          />
          <HardwareStatusButton
            label="PICO 4 遥操作"
            state={pico.state}
            value={pico.value}
            detail={pico.detail}
            icon={<Gamepad2 size={15} />}
            onClick={() => go('teleop-pico')}
          />
          <HardwareStatusButton
            label="显微相机"
            state={microscope.state}
            value={microscope.value}
            detail={microscope.detail}
            icon={<Microscope size={15} />}
            onClick={() => go('camera-microscope')}
          />
          <HardwareStatusButton
            label="安全状态"
            state={safetyState}
            value={requested ? '已请求急停' : safety.value}
            detail={safety.detail}
            icon={<ShieldCheck size={15} />}
            onClick={() => go('safety')}
          />
        </div>
      </div>
    </section>
  )
}
/** 渲染当前界面单元，并连接所需数据。 */
function ArmHardwarePanel({
  side,
  history,
}: {
  side: 'left' | 'right'
  history: TelemetrySample[]
}) {
  const navigate = useNavigate()
  const forceSource = useTelemetryStore((state) => state.frame.forceStatus?.source ?? state.config.force.source)
  const voltage = useTelemetryStore((state) => isForceVoltage(state.config.force, state.frame.forceStatus))
  const live = useTelemetryStore(forceFeedbackLive)
  const safety = useTelemetryStore((state) => state.config.safety)
  const dangerIndex = useTelemetryStore(reportedForceDanger)
  const requested = useTelemetryStore((state) => state.controlSafety.emergencyRequested)
  const forceStatus = useTelemetryStore((state) => state.frame.forceStatus)
  const wsLive = useTelemetryStore((state) => state.telemetryLink.state === 'live' && state.frame.wsOk)
  const native = useTelemetryStore((state) => (wsLive ? state.native : null))
  const nativeConfig = useTelemetryStore((state) => state.nativeConfig)
  const forceLeft = useFrameField((frame) => frame.forceLeft, numberArrayEqual)
  const forceRight = useFrameField((frame) => frame.forceRight, numberArrayEqual)
  const jointPositions = useFrameField((frame) => frame.jointPositions, numberArrayEqual)
  const gripperPositions = useFrameField((frame) => frame.gripperPositions, numberArrayEqual)
  // U-01：栏位按操作者手，对应的硬件臂读 operator_to_hw
  const hw: HwSide = hwForOperator(nativeConfig, side)
  const hardwareSide = frameSideForOperator(nativeConfig, side)
  const isHardwareLeft = hardwareSide === 'left'
  const wristKey = wristCameraForHw(hw)
  const cameras = useTelemetryStore((state) => state.frame.cameras)
  const wristCamera = resolveCamera(cameras, wristKey)
  const label = armLabel(nativeConfig, hw)
  const axisOffset = isHardwareLeft ? 0 : 6
  const forceValues = isHardwareLeft ? forceLeft : forceRight
  const arm = armStatus(native, nativeConfig, hw)
  const following = followingStatus(native, nativeConfig, hw)
  const force = nativeForceStatus(native, nativeConfig, hw)
  const gripper = gripperStatus(native, hw)
  const hand = handStatus(native, side)
  const forceState = force.state
  const motionState: ConnectionState = arm.state
  const forceReady = live && forceSampleReady(forceStatus, hardwareSide)
  const forceNorm = forceMagnitude(forceValues)
  const levels = forceValues.map((value, axis) => forceChannelLevel(value, nativeForceLimits(nativeConfig, safety, axis)))
  const safetyState: ConnectionState = requested || forceStatus?.safety?.latched ? 'error'
    : !forceReady || voltage ? 'pending'
    : levels.includes('error') || (dangerIndex !== null && dangerIndex >= 1) ? 'error'
    : levels.includes('warn') || (dangerIndex !== null && dangerIndex > 0.7) ? 'warn' : dangerIndex === null || levels.includes('pending') ? 'pending' : 'ok'
  const gripperValue = gripper.state === 'pending' || gripper.state === 'error'
    ? formatGripperValue(gripperPositions[isHardwareLeft ? 0 : 1]) : gripper.value
  const forceModel = forceSensorModelLabel(forceSource)
  const forceUnit = voltage ? 'V' : 'mN'
 /** 描述当前方法的功能边界。 */
 const go = (hash: string) => navigate(`/settings#${hash}`)

  return (
    <section className="hardware-panel arm-hardware-panel">
      <div className="hardware-section-title">
        <span><Bot size={17} />{label}</span>
        <UiSpace size={6} wrap>
          <UiTag tone={stateTone(motionState)} title={arm.detail}>MC600 {arm.value}</UiTag>
          {/* 型号用中性色，力传感器状态由圆点和单独的状态标签表达。 */}
          <UiTag className="metric-pill" tone="muted"><span className={`status-dot status-dot-${forceState}`} />{forceModel}</UiTag>
          {forceState !== 'ok' && <UiTag tone={stateTone(forceState)}>{stateText(forceState)}</UiTag>}
          <MetricPill state={safetyState} label="安全" />
        </UiSpace>
      </div>

      <div className="device-chip-row">
        <DeviceChip label="MC600" state={motionState} value={arm.value} title={arm.detail} icon={<Cpu size={14} />} onClick={() => go('motion-left')} />
        <DeviceChip label="跟随误差" state={following.state} value={following.value} title={following.detail} icon={<RadioTower size={14} />} onClick={() => go('motion-left')} />
        <DeviceChip label={forceModel} state={forceState} value={forceUnit} title={`${force.value} ${force.detail}`} icon={<Waves size={14} />} onClick={() => go('force-left')} />
        <DeviceChip label="夹爪" state={gripper.state} value={gripperValue} title={gripper.detail} icon={<Hand size={14} />} onClick={() => go('force-grippers')} />
        <DeviceChip label="PICO 手柄" state={hand.state} value={hand.value} title={hand.detail} icon={<Gamepad2 size={14} />} onClick={() => go('teleop-pico')} />
      </div>

      <div className="arm-hardware-layout">
        <div className="arm-camera-block">
          <CameraPreview
            camera={wristCamera}
            compact
            allowFullscreen
            resolution={formatCameraResolution(nativeConfig, wristKey)}
            onClick={() => go(wristKey === 'wrist_left' ? 'camera-left' : 'camera-right')}
          />
        </div>
        <div className="arm-axis-monitor">
          <div className="axis-readout-compact">
            {axisReadoutGroups.map((group) => (
              <div className="axis-readout-row" key={group.key}>
                <small>{group.label}</small>
                {group.axes.map((axis, groupIndex) => {
                  const axisIndex = group.start + groupIndex
                  return (
                    <span key={axis}>
                      <b>{axis}</b>
                      <em>{formatAxisValue(jointPositions[axisOffset + axisIndex], axisIndex)}</em>
                    </span>
                  )
                })}
              </div>
            ))}
          </div>
          <div className="axis-chart-pair">
            <button className="axis-chart-card" type="button" onClick={() => go('motion-left')}>
              <UiText strong>平移轴位置 · µm</UiText>
              <AxisGroupChart history={history} side={hardwareSide} group="translation" height="100%" />
            </button>
            <button className="axis-chart-card" type="button" onClick={() => go('motion-left')}>
              <UiText strong>旋转轴角度 · °</UiText>
              <AxisGroupChart history={history} side={hardwareSide} group="rotation" height="100%" />
            </button>
          </div>
        </div>
      </div>

      <div className="arm-force-layout">
        <button className="force-chart-card" type="button" onClick={() => go('force-left')}>
          <UiText strong>{forceModel} {voltage ? '未标定电压' : '六维力觉'}</UiText>
          <ForceChart history={history} side={hardwareSide} height="100%" voltage={voltage} />
        </button>
        <div className="force-summary-card">
          <b>{!forceReady ? '力觉反馈不可用' : voltage ? '未标定 · V' : `|F| ${(forceNorm * 1000).toFixed(0)} mN`}</b>
          <div className="force-readout-compact force-readout-grouped">
            {forceReadoutGroups.map((group) => (
              <div className="force-readout-column" key={group.key}>
                <small>{voltage ? '电压 · V' : `${group.label} · ${group.start === 0 ? 'mN' : 'mN·m'}`}</small>
                {group.channels.map((channel, groupIndex) => {
                  const channelIndex = group.start + groupIndex
                  return (
                    <span key={channel} className={forceReady && !voltage ? `force-readout-${levels[channelIndex]}` : undefined}>
                      <b>{channel}</b>
                      <em>{forceReady ? formatForceReadout(forceValues[channelIndex], channelIndex, voltage) : '—'}</em>
                    </span>
                  )
                })}
              </div>
            ))}
          </div>
          <UiTag tone={stateTone(forceState)}>{stateText(forceState)}</UiTag>
        </div>
      </div>
    </section>
  )
}
/** 渲染当前界面单元，并连接所需数据。 */
export function DashboardView() {
  const history = useTelemetryStore((state) => state.history)
  const nativeConfig = useTelemetryStore((state) => state.nativeConfig)

  return (
    <div className="view-stack hardware-dashboard-page">
      <GlobalHardwarePanel />
      <section className="arm-hardware-grid">
        {HW_COLUMNS.map((hw) => <ArmHardwarePanel key={hw} side={operatorForHw(nativeConfig, hw)} history={history} />)}
      </section>
    </div>
  )
}
