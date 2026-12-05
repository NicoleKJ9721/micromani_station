/*
 * 阅读导航 01｜入口与界面
 * 职责：设置页壳层；硬件卡按域放在 settings/ 子模块。
 * 先看：SettingsView → settings/*Cards。
 */
import { UiSpace, UiTabs, UiTag, UiText, UiTitle } from '../components/ui'
import { useCallback, useEffect, useRef, useState } from 'react'
import { useLocation } from 'react-router-dom'
import { ActionCompareModal } from '../components/ActionCompareModal'
import {
  hardwareSideForOperatorSide,
  type RobotSide,
} from '../data'
import { numberArrayEqual, teleopHandFrameEqual, teleopHandFrameSlice, useFrameField } from '../stores/frameSelectors'
import { useTelemetryStore } from '../stores/telemetry'
import { GripperCard } from './settings/GripperCards'
import { NativeManualPanel } from './settings/native/NativeManualPanel'
import { NativeForceCard, NativeGripperCard, NativeSafetyCard } from './settings/native/NativeSafetyCards'
import { NativeMemoryCard } from './settings/native/NativeMemoryCard'
import { Mc600ParamsCard } from './settings/native/Mc600ParamsCard'
import { NativeNodesCard } from './settings/native/NativeNodesCard'
import { NativeParamsCard, NativeSnapshotsCard } from './settings/native/NativeParams'
import { TeleopHandCard } from './settings/TeleopHandCard'
import { MicroscopeCameraCard } from './settings/MicroscopeCameraCard'
import { CameraCard } from './settings/CameraCard'
import { WristCameraIdentification } from '../components/WristCameraIdentification'
import { PicoVisionCard } from './settings/PicoVisionCard'
import {
  type PendingComparison,
} from './settings/shared'
import type {
  TelemetryFrame,
} from '../types'

const sideOrder: RobotSide[] = ['left', 'right']
const cameraOrder = ['global', 'wrist_left', 'wrist_right'] as const
const emptyValues: number[] = []
const emptyCameras: TelemetryFrame['cameras'] = []

const hashLabels: Record<string, string> = {
  nodes: 'ROS 2 节点',
  snapshots: '参数快照',
  storage: '数据录制',
  'params-safety': '安全与力觉参数',
  'params-motion': '运动参数',
  safety: '安全链路',
  teleop: 'PICO-4 视觉推流',
  'motion-left': '左运动控制卡',
  'motion-right': '右运动控制卡',
  'camera-microscope': '显微成像单元',
  'camera-global': '全局相机',
  'camera-left': '左腕相机',
  'camera-right': '右腕相机',
  'force-left': '左臂六维力',
  'force-right': '右臂六维力',
  'force-grippers': '双侧夹爪力感知',
  'gripper-left': '左夹爪',
  'gripper-right': '右夹爪',
  'teleop-left': '左 Omega.7',
  'teleop-right': '右 Omega.7',
  manual: '手动控制',
}

function tabForHardwareHash(focusHash: string) {
  if (focusHash === 'manual' || focusHash === 'memory' || focusHash === 'params-motion' || focusHash.startsWith('motion-')) return 'motion'
  if (focusHash.startsWith('gripper-') || focusHash.startsWith('teleop-')) return 'teleop'
  if (focusHash === 'teleop' || focusHash.startsWith('camera-') || focusHash === 'pico' || focusHash.startsWith('pico-')) return 'vision'
  if (focusHash.startsWith('force-') || focusHash === 'safety' || focusHash === 'params-safety') return 'force'
  return 'system'
}

/** 壳层：系统连接 / 安全与力觉 / 运动控制 / 遥操作 / 视觉 */
export function SettingsView() {
  const location = useLocation()
  const focusHash = location.hash.replace('#', '')
  const [tabSelection, setTabSelection] = useState(() => ({ focusHash, tab: tabForHardwareHash(focusHash) }))
  const activeTab = tabSelection.focusHash === focusHash ? tabSelection.tab : tabForHardwareHash(focusHash)
  if (tabSelection.focusHash !== focusHash) setTabSelection({ focusHash, tab: activeTab })
  const config = useTelemetryStore((state) => state.config)
  const gripperPositions = useFrameField((frame) => activeTab === 'motion' || activeTab === 'teleop' ? frame.gripperPositions : emptyValues, numberArrayEqual)
  const cameras = useTelemetryStore((state) => activeTab === 'vision' ? state.frame.cameras : emptyCameras)
  useEffect(() => {
    if (activeTab === 'force' && focusHash.startsWith('force-gripper')) {
      document.getElementById(focusHash)?.scrollIntoView?.({ block: 'start' })
    }
  }, [activeTab, focusHash])
  const teleopFrame = useFrameField(
    (frame) => activeTab === 'teleop' ? teleopHandFrameSlice(frame) : null,
    (a, b) => a === b || (a !== null && b !== null && teleopHandFrameEqual(a, b)),
  )
  const updateConfig = useTelemetryStore((state) => state.updateConfig)
  const injectLog = useTelemetryStore((state) => state.sendBackendCommandLog)
  const issueManualGripperMove = useTelemetryStore((state) => state.issueManualGripperMove)

  const [pendingComparison, setPendingComparison] = useState<PendingComparison | null>(null)
  const [pendingReturnOriginSide, setPendingReturnOriginSide] = useState<RobotSide | null>(null)
  const returnOriginLock = useRef<RobotSide | null>(null)
  // 锁保留在壳层，避免切换 Tab 后重新挂载的主手卡再次发送回原点请求。
  const updatePendingReturnOriginSide = useCallback((side: RobotSide | null) => {
    if (side !== null && returnOriginLock.current !== null) return false
    returnOriginLock.current = side
    setPendingReturnOriginSide(side)
    return true
  }, [])

  return (
    <div className="view-stack hardware-settings-view">
      <section className="page-header">
        <div>
          <UiTitle level={2}>硬件设置</UiTitle>
          <UiText secondary>参数改动写入 overrides.yaml（出厂值在 sides.yaml），能热更新的立即生效；手动命令经 ROS 2 网关下发，门控在 safety_supervisor。</UiText>
        </div>
        <UiSpace wrap>
          {focusHash && <UiTag tone="processing">当前聚焦：{hashLabels[focusHash] ?? focusHash}</UiTag>}
        </UiSpace>
      </section>

      <div className="ui-tabs">
        <UiTabs
          activeKey={activeTab}
          onChange={(tab) => setTabSelection({ focusHash, tab })}
          items={[
            { key: 'system', label: '系统连接' },
            { key: 'force', label: '安全与力觉' },
            { key: 'motion', label: '运动控制' },
            { key: 'teleop', label: '遥操作' },
            { key: 'vision', label: '视觉' },
          ]}
        />
      </div>

      {activeTab === 'system' ? (
        <section className="hardware-settings-page">
          <div className="module-group" id="nodes">
            <div className="module-group-head">
              ROS 2 节点
              <small>Web 网关 · 驱动 · 遥操作 · 录制 · 相机</small>
            </div>
            <NativeNodesCard />
          </div>
          <div className="module-group" id="snapshots">
            <div className="module-group-head">
              参数快照
              <small>保存 / 加载 / 删除整套网页参数</small>
            </div>
            <NativeSnapshotsCard />
          </div>
          <div className="module-group" id="storage">
            <div className="module-group-head">数据录制<small>数据集目录 · 帧率 · 编码</small></div>
            <NativeParamsCard group="recording" />
          </div>
        </section>
      ) : null}

      {activeTab === 'force' ? (
        <section className="hardware-settings-page">
          <div className="module-group" id="safety">
            <div className="module-group-head">
              安全监督
              <small>急停 · 复位确认 · 使能 · 阈值</small>
            </div>
            <NativeSafetyCard />
          </div>
          <div className="module-group" id="force-left">
            <div className="module-group-head">
              六维力
              <small>HKVL-36A · 实时值 · 去皮 · 统计 · 导出</small>
            </div>
            <div className="hardware-settings-grid">
              <NativeForceCard hw="hw_left" />
              <NativeForceCard hw="hw_right" />
            </div>
          </div>
          <div className="module-group" id="force-grippers">
            <div className="module-group-head">
              夹爪
              <small>PGEA-2-10 · 状态 · 温度 · 初始化 / 使能 / 断使能 / 清错</small>
            </div>
            <div className="hardware-settings-grid">
              <NativeGripperCard hw="hw_left" />
              <NativeGripperCard hw="hw_right" />
            </div>
          </div>
          <div className="module-group" id="params-safety">
            <div className="module-group-head">
              安全与力觉参数
              <small>跟随误差 · 心跳超时 · 力警告阈值 · 滤波 · 方向</small>
            </div>
            <div className="hardware-settings-grid">
              <NativeParamsCard group="safety" />
              <NativeParamsCard group="force" />
            </div>
          </div>
        </section>
      ) : null}

      {activeTab === 'motion' ? (
        <section className="hardware-settings-page">
          <div className="module-group" id="manual">
            <div className="module-group-head">
              手动控制
              <small>点动 · 绝对定位 · 回零 · 工作原点 · 夹爪（门控在后端）</small>
            </div>
            <NativeManualPanel />
          </div>
          <div className="module-group" id="memory">
            <div className="module-group-head">
              动作记忆
              <small>记录手动动作 · 按序回放</small>
            </div>
            <NativeMemoryCard />
          </div>
          <div className="module-group" id="motion-left">
            <div className="module-group-head">
              MC600 控制器参数
              <small>读取 · 修改常用参数 · 回读校验 · 写 ROM</small>
            </div>
            <div className="hardware-settings-grid">
              <Mc600ParamsCard hw="hw_left" />
              <Mc600ParamsCard hw="hw_right" />
            </div>
          </div>
          <div className="module-group" id="params-motion">
            <div className="module-group-head">
              运动参数
              <small>轴映射 · 方向 · 软限位 · 手动步长与速度 · 驱动默认速度</small>
            </div>
            <NativeParamsCard group="motion" />
            <div className="hardware-settings-grid">
              <NativeParamsCard group="manual" />
              <NativeParamsCard group="arm" />
            </div>
          </div>
        </section>
      ) : null}

      {activeTab === 'teleop' && teleopFrame ? (
        <section className="hardware-settings-page">
          <div className="module-group">
            <div className="module-group-head">
              Omega.7 主手
              <small>SDK 连接 · 映射与力反馈</small>
            </div>
            <div className="hardware-settings-grid">
              {sideOrder.map((side) => (
                <TeleopHandCard
                  key={side}
                  side={side}
                  config={config}
                  updateConfig={updateConfig}
                  focusHash={focusHash}
                  frame={teleopFrame}
                  injectLog={injectLog}
                  pendingReturnOriginSide={pendingReturnOriginSide}
                  setPendingReturnOriginSide={updatePendingReturnOriginSide}
                />
              ))}
            </div>
          </div>
          <div className="module-group">
            <div className="module-group-head">
              夹爪
              <small>EPG006 串口 · Omega.7 夹爪映射</small>
            </div>
            <div className="hardware-settings-grid">
              {sideOrder.map((side) => (
                <GripperCard
                  key={side}
                  side={side}
                  config={config}
                  updateConfig={updateConfig}
                  focusHash={focusHash}
                  currentMm={gripperPositions[hardwareSideForOperatorSide(side) === 'left' ? 0 : 1] ?? -1}
                  issueManualGripperMove={issueManualGripperMove}
                  injectLog={injectLog}
                  requestComparison={setPendingComparison}
                />
              ))}
            </div>
          </div>
        </section>
      ) : null}

      {activeTab === 'vision' ? (
        <section className="hardware-settings-page">
          <div className="module-group">
            <div className="module-group-head">
              PICO-4 视觉推流
              <small>ADB · 网口 · 推流</small>
            </div>
            <PicoVisionCard
              config={config}
              updateConfig={updateConfig}
              focusHash={focusHash}
              injectLog={injectLog}
            />
          </div>
          <div className="module-group">
            <div className="module-group-head">
              相机
              <small>预览 · 调参 · 重连</small>
            </div>
            <WristCameraIdentification onSaved={(savedCameras) => useTelemetryStore.setState((state) => ({
              config: { ...state.config, cameras: savedCameras },
            }))} />
            <div className="hardware-settings-grid">
              <MicroscopeCameraCard config={config} camera={cameras.find((item) => item.key === 'microscope')}
                updateConfig={updateConfig} focusHash={focusHash} />
              {cameraOrder.map((key) => (
                <CameraCard
                  key={key}
                  cameraKey={key}
                  camera={cameras.find((camera) => camera.key === key)}
                  config={config}
                  updateConfig={updateConfig}
                  focusHash={focusHash}
                  injectLog={injectLog}
                  requestComparison={setPendingComparison}
                />
              ))}
            </div>
          </div>
        </section>
      ) : null}

      {pendingComparison && (
        <ActionCompareModal
          open
          title={pendingComparison.title}
          tone={pendingComparison.tone}
          impact={pendingComparison.impact}
          expected={pendingComparison.expected}
          current={pendingComparison.current}
          proposed={pendingComparison.proposed}
          confirmText={pendingComparison.confirmText}
          onConfirm={() => {
            void pendingComparison.onConfirm()
            setPendingComparison(null)
          }}
          onCancel={() => setPendingComparison(null)}
        />
      )}

    </div>
  )
}
