/*
 * 阅读导航 01｜入口与界面
 * 职责：装配录制页面：相机、遥测曲线、录制控制、设备节点与录制历史。
 * 先看：RecordPage → NativeRecordPanel。
 * 新平台（B-35 第 4b 步）：录制流程跟随 safety_supervisor 与录制节点，旧平台的会话 / 复位倒计时 / 预检 / 质检弹窗 /
 * Kalman 参数卡下线；档位、离合在 PICO 手柄上操作。
 */
import { useEffect, useRef } from 'react'
import CameraPanel from '../components/record/CameraPanel'
import EpisodeHistoryCard from '../components/record/EpisodeHistoryCard'
import NativeRecordPanel from '../components/record/NativeRecordPanel'
import RecordNodesCard from '../components/record/RecordNodesCard'
import RecordTelemetryPanel from '../components/record/RecordTelemetryPanel'
import SafetyMonitorCard from '../components/record/SafetyMonitorCard'

const recordActionKeys: Readonly<Record<string, string | undefined>> = {
  ' ': 'advance', ArrowRight: 'advance', ArrowLeft: 'discard', Escape: 'finish',
}

/** 渲染当前界面单元，并连接所需数据。 */
export default function RecordPage() {
  const pageRef = useRef<HTMLDivElement>(null)

  useEffect(() => {
    const acceptsShortcut = (e: KeyboardEvent) => {
      if (e.defaultPrevented || e.isComposing || pageRef.current?.querySelector('[aria-modal="true"]')) return false
      if (!(e.target instanceof Element)) return true
      if (e.target instanceof HTMLElement && e.target.isContentEditable) return false
      return !e.target.closest('button, a, input, textarea, select, [role="button"], [role="dialog"], [role="separator"]')
    }
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.repeat || !acceptsShortcut(e) || e.metaKey || e.altKey || e.ctrlKey || e.shiftKey) return
      // 快捷键点当前可用的按钮，沿用按钮自身的门控与确认。
      const action = recordActionKeys[e.key]
      if (!action) return
      const button = pageRef.current?.querySelector<HTMLButtonElement>(`button[data-record-action="${action}"]`)
      if (button && !button.disabled) {
        e.preventDefault()
        button.click()
      }
    }
    window.addEventListener('keydown', handleKeyDown)
    return () => window.removeEventListener('keydown', handleKeyDown)
  }, [])

  return (
    <div className="record-page" ref={pageRef}>
      <div className="record-page-layout">
        <div className="record-page-main">
          <CameraPanel />
          <RecordTelemetryPanel />
          <NativeRecordPanel />
        </div>

        <div className="record-page-side">
          <SafetyMonitorCard />
          <RecordNodesCard />
          <EpisodeHistoryCard />
        </div>
      </div>
    </div>
  )
}
