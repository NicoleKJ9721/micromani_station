/*
 * 阅读导航 01｜入口与界面
 * 职责：组织录制页面的全局与双腕相机区域，复用相机预览组件。
 * 先看：CameraSlotProps → CameraSlot → CameraPanel。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import { useEffect, useRef, useState } from 'react'
import { Maximize2, Microscope } from 'lucide-react'
import { Link } from 'react-router-dom'
import { useLiveCameraSnapshot } from '../../hooks/useLiveCameraSnapshot'
import { LiveStreamImage } from '../LiveStreamImage'
import { useTelemetryStore } from '../../stores/telemetry'
import type { NativeConfig } from '../../api/nativeWire'
import type { CameraTelemetry } from '../../types'
import { UiCard, UiTag } from '../ui'

const cameraSpecs = {
  global: { label: '全局', title: '全局相机', model: '全局相机' },
  wrist_left: { label: '左腕', title: '左腕相机', model: '腕部相机' },
  wrist_right: { label: '右腕', title: '右腕相机', model: '腕部相机' },
  microscope: { label: '显微', title: '显微相机', model: 'TD-D 4K' },
} as const
/** 分辨率 / 帧率取自 sides.yaml 的 cameras 段（/api/config 的 camera_info，B-35 第 5 步）。 */
const cameraInfo = (cfg: NativeConfig | null, kind: keyof typeof cameraSpecs) => cfg?.camera_info?.[kind]
const cameraResolution = (cfg: NativeConfig | null, kind: keyof typeof cameraSpecs) => {
  const info = cameraInfo(cfg, kind)
  return info ? `${info.width}×${info.height}` : '—'
}
/** 计算对应的业务值或展示值。 */
const getFpsColor = (hz: number) => {
  if (hz >= 25) return 'var(--color-success)'
  if (hz >= 20) return 'var(--color-warning)'
  return 'var(--color-danger)'
}

interface CameraSlotProps {
  kind: keyof typeof cameraSpecs
  camera: CameraTelemetry | undefined
  resolution: string
}
/** 渲染当前界面单元，并连接所需数据。 */
function CameraSlot({ kind, camera, resolution }: CameraSlotProps) {
  const slot = useRef<HTMLDivElement>(null)
  const spec = cameraSpecs[kind]
  const fps = camera?.fps ?? 0
  // U-04：显微全屏时拉 1920 宽，平时 960；其余三路是小窗，用 480
  const [fullscreen, setFullscreen] = useState(false)
  useEffect(() => {
    const onChange = () => setFullscreen(document.fullscreenElement !== null && document.fullscreenElement === slot.current)
    document.addEventListener('fullscreenchange', onChange)
    return () => document.removeEventListener('fullscreenchange', onChange)
  }, [])
  const width = kind === 'microscope' ? (fullscreen ? 1920 : 960) : 480
  const { liveImageEnabled, previewHealth, snapshotUrl, handleLoad, handleError } = useLiveCameraSnapshot(kind, camera?.health, width)

  return (
    <div ref={slot} className={`record-camera-slot record-camera-${kind}`}>
      {liveImageEnabled && snapshotUrl && previewHealth !== 'warn' ? (
        <LiveStreamImage
          className="record-camera-image"
          data-testid={`record-camera-image-${kind}`}
          src={snapshotUrl}
          alt={`${spec.title} live frame`}
          onLoad={handleLoad}
          onError={handleError}
        />
      ) : (
        <div className={`record-camera-placeholder record-camera-placeholder-${kind}`}>
          <div className="record-camera-placeholder-copy">
            <div>{spec.model}</div>
            <small>{camera ? '等待画面' : '无信号'}</small>
          </div>
        </div>
      )}

      {kind === 'microscope' && liveImageEnabled && snapshotUrl && previewHealth === 'ok' && document.fullscreenEnabled && (
        <button className="microscope-fullscreen" aria-label="切换显微画面全屏"
          onClick={() => void (document.fullscreenElement ? document.exitFullscreen() : slot.current?.requestFullscreen())?.catch(() => {})}>
          <Maximize2 size={15} />
        </button>
      )}
      <div className="record-camera-label">{spec.label}</div>
      <div className="record-camera-fps" style={{ color: getFpsColor(fps) }}>
        {fps.toFixed(1)} Hz
      </div>
      <div className="record-camera-resolution">{resolution}</div>
    </div>
  )
}
const spec = (kind: keyof typeof cameraSpecs) => cameraSpecs[kind]

/** 渲染当前界面单元，并连接所需数据。 */
export default function CameraPanel() {
  const cameras = useTelemetryStore((s) => s.frame.cameras)
  const nativeConfig = useTelemetryStore((s) => s.nativeConfig)
  const roles = Object.keys(cameraSpecs) as (keyof typeof cameraSpecs)[]

  return (
    <UiCard title="相机预览" bodyStyle={{ padding: 6 }} style={{ flexShrink: 0 }}>
      <div className="record-camera-layout">
        {roles.map((kind) => {
          const microscope = kind === 'microscope'
          const resolution = cameraResolution(nativeConfig, kind)
          const info = cameraInfo(nativeConfig, kind)
          const camera = cameras.find((item) => item.key === kind)
          return (
            <div className="record-camera-panel" key={kind}>
              <div className="record-camera-meta-row">
                <span>{cameraSpecs[kind].title}</span>
                <UiTag>{info ? `${resolution} · ${info.fps} fps${info.record ? '' : ' · 不录制'}` : resolution}</UiTag>
              </div>
              {nativeConfig && (!info || !info.connected) ? (
                <div className={`record-camera-slot record-camera-${kind} record-microscope-reserved`}>
                  {microscope && <Microscope size={24} aria-hidden="true" />}
                  <strong>{spec(kind).title}未接入</strong>
                  <span>sides.yaml 的 cameras 段未配置或未连接</span>
                  <Link to="/settings#cameras">查看相机</Link>
                </div>
              ) : <CameraSlot kind={kind} camera={camera} resolution={resolution} />}
            </div>
          )
        })}
      </div>
    </UiCard>
  )
}
