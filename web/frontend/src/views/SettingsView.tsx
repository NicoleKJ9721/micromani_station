/*
 * 阅读导航 01｜入口与界面
 * 职责：设置页壳层；硬件卡按域放在 settings/ 子模块。
 * 先看：SettingsView → settings/*Cards。
 */
import { UiSpace, UiTabs, UiTag, UiText, UiTitle } from '../components/ui'
import { useEffect, useState } from 'react'
import { useLocation } from 'react-router-dom'
import { useTelemetryStore } from '../stores/telemetry'
import { NativeManualPanel } from './settings/native/NativeManualPanel'
import { NativeForceCard, NativeGripperCard, NativeSafetyCard } from './settings/native/NativeSafetyCards'
import { NativeMemoryCard } from './settings/native/NativeMemoryCard'
import { Mc600ParamsCard } from './settings/native/Mc600ParamsCard'
import { NativeNodesCard } from './settings/native/NativeNodesCard'
import { NativeTeleopCard } from './settings/native/NativeTeleopCard'
import { NativeCameraCard } from './settings/native/NativeCameraCard'
import { NativeParamsCard, NativeSnapshotsCard } from './settings/native/NativeParams'

const emptyKeys: string[] = []

const hashLabels: Record<string, string> = {
  nodes: 'ROS 2 节点',
  snapshots: '参数快照',
  storage: '数据录制',
  safety: '安全监督',
  'force-left': '六维力',
  'force-grippers': '夹爪',
  'params-safety': '安全与力觉参数',
  manual: '手动控制',
  memory: '动作记忆',
  'motion-left': 'MC600 控制器参数',
  'params-motion': '运动参数',
  'teleop-pico': 'PICO 4 遥操作',
  'params-teleop': '遥操作映射参数',
  'params-gripper': '夹爪驱动参数',
  cameras: '相机',
  'camera-microscope': '显微相机',
  'camera-global': '全局相机',
  'camera-left': '左腕相机',
  'camera-right': '右腕相机',
}

const TAB_OF: Record<string, string> = {
  manual: 'motion', memory: 'motion', 'motion-left': 'motion', 'params-motion': 'motion',
  'teleop-pico': 'teleop', 'params-teleop': 'teleop', 'params-gripper': 'teleop',
  cameras: 'vision',
  safety: 'force', 'force-left': 'force', 'force-grippers': 'force', 'params-safety': 'force',
}

function tabForHardwareHash(focusHash: string) {
  if (TAB_OF[focusHash]) return TAB_OF[focusHash]
  if (focusHash.startsWith('camera-')) return 'vision'
  return 'system'
}

/** 壳层：系统连接 / 安全与力觉 / 运动控制 / 遥操作 / 视觉 */
export function SettingsView() {
  const location = useLocation()
  const focusHash = location.hash.replace('#', '')
  const [tabSelection, setTabSelection] = useState(() => ({ focusHash, tab: tabForHardwareHash(focusHash) }))
  const activeTab = tabSelection.focusHash === focusHash ? tabSelection.tab : tabForHardwareHash(focusHash)
  if (tabSelection.focusHash !== focusHash) setTabSelection({ focusHash, tab: activeTab })
  const cameraKeys = useTelemetryStore((state) => state.nativeConfig?.cameras ?? emptyKeys)
  useEffect(() => {
    if (focusHash) document.getElementById(focusHash)?.scrollIntoView?.({ block: 'start' })
  }, [activeTab, focusHash])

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
        <section className="hardware-settings-page settings-system-layout">
          <div className="module-group" id="nodes">
            <div className="module-group-head">
              ROS 2 节点
              <small>Web 网关 · 驱动 · 遥操作 · 录制 · 相机</small>
            </div>
            <NativeNodesCard />
          </div>
          <div className="settings-system-side">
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
          <div className="settings-motion-top">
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

      {activeTab === 'teleop' ? (
        <section className="hardware-settings-page">
          <div className="module-group" id="teleop-pico">
            <div className="module-group-head">
              PICO 4 遥操作
              <small>手柄状态 · 离合 · 档位 · 开始 / 停止</small>
            </div>
            <NativeTeleopCard />
          </div>
          <div className="settings-teleop-params-grid">
            <div className="module-group" id="params-teleop">
              <div className="module-group-head">
                映射参数
                <small>档位增益 · 死区 · 限速 · 滤波 · 夹爪开合映射</small>
              </div>
              <NativeParamsCard group="teleop" />
            </div>
            <div className="module-group" id="params-gripper">
              <div className="module-group-head">
                夹爪驱动参数
                <small>PGEA 温度降额 · 看门狗</small>
              </div>
              <NativeParamsCard group="gripper" />
            </div>
          </div>
        </section>
      ) : null}

      {activeTab === 'vision' ? (
        <section className="hardware-settings-page">
          <div className="module-group" id="cameras">
            <div className="module-group-head">
              相机
              <small>camera_node 状态 · 预览 · UVC 控件（曝光 / 增益 / 白平衡…）</small>
            </div>
            {cameraKeys.length === 0 && <UiText secondary>sides.yaml 里没有接入的相机。</UiText>}
            <div className="hardware-settings-grid settings-vision-grid">
              {cameraKeys.map((key) => (
                <div key={key} id={`camera-${key === 'wrist_left' ? 'left' : key === 'wrist_right' ? 'right' : key}`}>
                  <NativeCameraCard camKey={key} />
                </div>
              ))}
            </div>
          </div>
        </section>
      ) : null}

    </div>
  )
}
