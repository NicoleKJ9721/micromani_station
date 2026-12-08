/*
 * 阅读导航 01｜入口与界面
 * 职责：显示 MJPEG 相机流，处理加载、错误占位和手动刷新。
 * 先看：CameraPreviewProps → CameraPreview。
 * 全局阅读顺序与关联文件：docs/CODE_READING_GUIDE.md；逐文件目录：docs/SOURCE_INDEX.md。
 */
import { useEffect, useRef, useState } from 'react'
import { Camera, Clock3, Maximize2, Minimize2 } from 'lucide-react'
import { useLiveCameraSnapshot } from '../hooks/useLiveCameraSnapshot'
import type { CameraTelemetry } from '../types'
import { LiveStreamImage } from './LiveStreamImage'
import { MetricPill } from './MetricPill'
import { UiTag, UiText } from './ui'

interface CameraPreviewProps {
  camera: CameraTelemetry
  compact?: boolean
  showGrid?: boolean
  showReticle?: boolean
  resolution?: string
  streamWidth?: number
  allowFullscreen?: boolean
  onClick?: () => void
  onPreviewHealthChange?: (health: CameraTelemetry['health']) => void
}

const cameraResolution: Record<CameraTelemetry['key'], string> = {
  global: '640x480',
  wrist_left: '640x480',
  wrist_right: '640x480',
  microscope: '3840x2160',
}
/** 渲染当前界面单元，并连接所需数据。 */
export function CameraPreview({
  camera,
  compact,
  showGrid,
  showReticle,
  resolution,
  streamWidth,
  allowFullscreen,
  onClick,
  onPreviewHealthChange,
}: CameraPreviewProps) {
  const frameRef = useRef<HTMLDivElement>(null)
  const [fullscreen, setFullscreen] = useState(false)
  useEffect(() => {
    if (!allowFullscreen) return
    const onChange = () => setFullscreen(document.fullscreenElement !== null && document.fullscreenElement === frameRef.current)
    document.addEventListener('fullscreenchange', onChange)
    return () => document.removeEventListener('fullscreenchange', onChange)
  }, [allowFullscreen])

  const skewState = Math.abs(camera.timestampSkewMs) > 16 ? 'warn' : 'ok'
  const requestedWidth = fullscreen
    ? (camera.key === 'microscope' ? 1920 : 960)
    : (streamWidth ?? (compact ? 480 : 960))
  const { liveImageEnabled, previewHealth, snapshotUrl, handleLoad, handleError } = useLiveCameraSnapshot(
    camera.key,
    camera.health,
    requestedWidth,
  )
  const gridVisible = showGrid ?? camera.key === 'global'
  const reticleVisible = showReticle ?? camera.key === 'global'
  const displayResolution = resolution ?? cameraResolution[camera.key]

  useEffect(() => {
    onPreviewHealthChange?.(previewHealth)
  }, [onPreviewHealthChange, previewHealth])

  return (
    <section
      className={`camera-preview camera-preview-${camera.key} ${compact ? 'camera-preview-compact' : ''} ${onClick ? 'camera-preview-clickable' : ''}`}
      onClick={onClick}
      onKeyDown={(event) => {
        if (!onClick || (event.key !== 'Enter' && event.key !== ' ')) return
        event.preventDefault()
        onClick()
      }}
      role={onClick ? 'button' : undefined}
      tabIndex={onClick ? 0 : undefined}
    >
      <div
        ref={frameRef}
        className={`camera-frame camera-frame-${camera.key} ${liveImageEnabled && snapshotUrl ? 'camera-frame-live' : ''}`}
      >
        {liveImageEnabled && snapshotUrl && (
          <LiveStreamImage
            className="camera-image"
            data-testid={`camera-image-${camera.key}`}
            src={snapshotUrl}
            alt={`${camera.label} live frame`}
            onLoad={handleLoad}
            onError={handleError}
          />
        )}
        {(!liveImageEnabled || !snapshotUrl) && (
          <div className="camera-placeholder">
            <Camera size={24} />
            <span>No signal</span>
          </div>
        )}
        {gridVisible && <div className="camera-grid" />}
        {reticleVisible && <div className="camera-reticle" />}
        <div className="camera-label">
          <Camera size={16} />
          {camera.label}
        </div>
        {allowFullscreen && document.fullscreenEnabled && (
          <button
            type="button"
            className="camera-fullscreen-btn"
            aria-label={fullscreen ? `退出${camera.label}全屏` : `全屏查看${camera.label}`}
            title={fullscreen ? '退出全屏' : '全屏预览'}
            onClick={(event) => {
              event.stopPropagation()
              void (document.fullscreenElement ? document.exitFullscreen() : frameRef.current?.requestFullscreen())?.catch(() => {})
            }}
          >
            {fullscreen ? <Minimize2 size={16} /> : <Maximize2 size={16} />}
          </button>
        )}
      </div>
      <div className="camera-meta">
        <div className="camera-meta-grid">
          <MetricPill state={previewHealth} label={`${camera.fps.toFixed(1)} FPS`} />
          <MetricPill state={skewState} label={`${camera.timestampSkewMs.toFixed(1)} ms`} tip="Clock skew" />
          <UiTag className="camera-resolution-tag">{displayResolution}</UiTag>
          <UiTag className="compact-tag camera-age-tag">
            <Clock3 size={13} />
            age {Math.max(0, camera.frameAgeMs).toFixed(0)} ms
          </UiTag>
        </div>
        {!compact && <UiText secondary>Preview frames keep the original aspect ratio.</UiText>}
      </div>
    </section>
  )
}
