/**
 * 视觉 Tab（新平台，B-35 五-E 第 3e 步）：每路相机一张卡——camera_node 状态、MJPEG 预览、UVC 控件（v4l2-ctl）。
 * 设备路径、分辨率、帧率在 sides.yaml 的 cameras 段（启动时生效）；曝光 / 增益 / 白平衡等在这里改，
 * 勾“保存”后写 camera_controls.json，相机重开时自动重新下发。
 */
import { useState } from 'react'
import { fresh, nativeBase, nativePost } from '../../../api/nativeWire'
import { LiveStreamImage } from '../../../components/LiveStreamImage'
import { UiButton, UiCard, UiSpace, UiSwitch, UiTag, UiText } from '../../../components/ui'
import { useDocumentVisible } from '../../../hooks/useDocumentVisible'
import { useTelemetryStore } from '../../../stores/telemetry'
import { useNativeAction } from './useNativeAction'

type Rec = Record<string, unknown>
const CAM_CN: Record<string, string> = { microscope: '显微相机', global: '全局相机', wrist_left: '左腕相机', wrist_right: '右腕相机' }
const CTL_CN: Record<string, string> = {
  brightness: '亮度', contrast: '对比度', saturation: '饱和度', hue: '色调', gamma: 'Gamma', gain: '增益', sharpness: '锐度',
  backlight_compensation: '背光补偿', power_line_frequency: '工频', auto_exposure: '自动曝光', exposure_time_absolute: '曝光时间',
  exposure_dynamic_framerate: '动态帧率', white_balance_automatic: '自动白平衡', white_balance_temperature: '色温',
  focus_automatic_continuous: '连续自动对焦', focus_absolute: '对焦', zoom_absolute: '变焦',
}

interface Control { name: string; type: string; min: number | null; max: number | null; step: number | null; default: number | null
  value: number | null; inactive: boolean; read_only?: boolean; menu: Array<{ value: number; label: string }> }
interface Controls { device: string; controls: Control[]; saved?: Record<string, number> | null }

export function NativeCameraCard({ camKey }: { camKey: string }) {
  const native = useTelemetryStore((state) => state.native)
  const info = useTelemetryStore((state) => state.nativeConfig?.camera_info?.[camKey])
  const c = native?.cameras?.[camKey] as Rec | null | undefined
  const live = fresh(c) && Boolean(c.online)
  const [preview, setPreview] = useState(camKey === 'microscope')
  const visible = useDocumentVisible()                 // T-02：后台标签页不拉流
  const [ctl, setCtl] = useState<Controls | null>(null)
  const [ctlMsg, setCtlMsg] = useState('')
  const [edits, setEdits] = useState<Record<string, number>>({})
  const [save, setSave] = useState(true)
  const { busy, last, run } = useNativeAction()

  const load = async () => {
    try {
      const r = await fetch(`${nativeBase}/api/camera/${camKey}/controls`)
      const b = await r.json().catch(() => ({})) as Controls & { success?: boolean; message?: string; detail?: string }
      if (!r.ok || b.success === false) { setCtl(null); setCtlMsg(b.detail ?? b.message ?? `HTTP ${r.status}`); return }
      setCtl(b); setCtlMsg(''); setEdits({})
    } catch (e) { setCtlMsg((e as Error).message) }
  }
  const after = (r: { success: boolean; message: string } & Partial<Controls>) => {
    if (Array.isArray(r.controls)) { setCtl({ device: r.device ?? ctl?.device ?? '', controls: r.controls, saved: r.saved }); setEdits({}) }
    return r
  }
  const apply = () => run('apply', `相机 ${camKey} 控件`, async () =>
    after(await nativePost(`/api/camera/${camKey}/controls`, { values: edits, save }) as { success: boolean; message: string } & Partial<Controls>))
  const reset = () => run('reset', `相机 ${camKey} 恢复默认`, async () =>
    after(await nativePost(`/api/camera/${camKey}/controls/reset`) as { success: boolean; message: string } & Partial<Controls>))

  const status = !c ? '无数据' : !fresh(c) ? '数据过期' : c.online ? '在线' : '离线'
  const fps = typeof c?.fps === 'number' ? `${c.fps.toFixed(1)} / ${Number(c.fps_target ?? info?.fps ?? 0).toFixed(0)} fps` : '—'
  return (
    <UiCard title={`${CAM_CN[camKey] ?? camKey} · ${camKey}`} extra={
      <UiSpace size={4}>
        {info && <UiTag tone={info.record ? 'processing' : 'muted'}>{info.record ? '录入数据集' : '不录制'}</UiTag>}
        <UiTag tone={live ? 'success' : c ? 'error' : 'muted'}>{status}</UiTag>
      </UiSpace>
    }>
      <div className="native-manual">
        <table className="native-axis-table">
          <tbody>
            <tr><td>设备</td><td>{String(c?.device ?? info?.device ?? '—')}{(c?.device ?? info?.device) === 'sim' ? '（合成画面）' : ''}</td>
              <td>分辨率</td><td>{c?.width ? `${String(c.width)}×${String(c.height)}` : info ? `${info.width}×${info.height}` : '—'}</td></tr>
            <tr><td>帧率（实测 / 目标）</td><td>{fps}</td>
              <td>帧数 · 重连</td><td>{typeof c?.frames === 'number' ? `${c.frames} · ${String(c.reconnects ?? 0)}` : '—'}</td></tr>
            {c?.error ? <tr><td>错误</td><td colSpan={3}>{String(c.error)}</td></tr> : null}
          </tbody>
        </table>
        <UiSpace size={6} wrap>
          <UiButton onClick={() => setPreview(!preview)}>{preview ? '关闭预览' : '打开预览'}</UiButton>
          <UiButton onClick={() => void load()}>{ctl ? '重新读取控件' : '读取相机控件'}</UiButton>
        </UiSpace>
        {preview && (live
          ? (visible
            ? <LiveStreamImage className="native-camera-preview" src={`${nativeBase}/api/camera/${camKey}/mjpeg?w=960`} alt={`${camKey} 预览`} />
            : <UiText secondary>页面在后台，预览已暂停。</UiText>)
          : <UiText secondary>相机不在线，暂无画面。</UiText>)}
        {ctlMsg && <UiText secondary>{ctlMsg}</UiText>}
        {ctl && (
          <>
            <table className="native-axis-table native-param-table">
              <thead><tr><th>控件</th><th>当前</th><th>新值</th><th>范围 / 默认</th></tr></thead>
              <tbody>
                {ctl.controls.map((k) => { const locked = k.inactive || Boolean(k.read_only); return (
                  <tr key={k.name} className={locked ? 'native-axis-disabled' : ''}
                    title={k.read_only ? '只读控件（相机不允许修改）' : k.inactive ? '受其他控件约束（如自动曝光开着时曝光时间不可改）' : k.name}>
                    <td>{CTL_CN[k.name] ?? k.name}{ctl.saved && k.name in ctl.saved ? <small className="native-overridden">（已保存）</small> : null}</td>
                    <td><small>{k.menu.length ? k.menu.find((m) => m.value === k.value)?.label ?? k.value : String(k.value ?? '—')}</small></td>
                    <td>
                      {k.menu.length ? (
                        <select className="native-param-input wide" aria-label={k.name} disabled={locked}
                          value={edits[k.name] ?? k.value ?? ''} onChange={(e) => setEdits({ ...edits, [k.name]: Number(e.target.value) })}>
                          {k.menu.map((m) => <option key={m.value} value={m.value}>{m.label}</option>)}
                        </select>
                      ) : k.type === 'bool' ? (
                        <UiSwitch checked={Boolean(edits[k.name] ?? k.value)} disabled={locked} aria-label={k.name}
                          onChange={(on) => setEdits({ ...edits, [k.name]: on ? 1 : 0 })} />
                      ) : (
                        <input className="native-param-input" type="number" aria-label={k.name} disabled={locked}
                          min={k.min ?? undefined} max={k.max ?? undefined} step={k.step ?? undefined}
                          value={edits[k.name] ?? k.value ?? ''} onChange={(e) => setEdits({ ...edits, [k.name]: Number(e.target.value) })} />
                      )}
                    </td>
                    <td><small>{k.min !== null && k.type !== 'bool' && !k.menu.length ? `${k.min} ~ ${k.max}` : ''}{k.default !== null ? ` · 默认 ${k.default}` : ''}</small></td>
                  </tr>
                )})}
              </tbody>
            </table>
            <UiSpace size={6} wrap>
              <UiButton variant="primary" disabled={Object.keys(edits).length === 0} loading={busy === 'apply'} onClick={() => void apply()}>
                下发 {Object.keys(edits).length || ''} 项
              </UiButton>
              <UiSwitch checked={save} onChange={setSave} aria-label="保存到 camera_controls.json" />
              <UiText secondary>保存（相机重开后自动重新下发）</UiText>
              <UiButton loading={busy === 'reset'} onClick={() => { if (window.confirm(`把 ${camKey} 的控件恢复为相机默认值并清除保存？`)) void reset() }}>恢复默认</UiButton>
            </UiSpace>
          </>
        )}
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
