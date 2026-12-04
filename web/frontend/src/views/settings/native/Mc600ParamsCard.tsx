/**
 * MC600 控制器参数（新平台，B-31 后端；B-35 五-E 第 3 步）：读全部轴参数；常用参数（速度、加速度、反向间隙、
 * 补偿、软限位、手动距离）可改，写入后逐项回读校验，全部一致才可选写 ROM。当量 / 信号电平等专家参数这里只读。
 * 参数按控制器物理轴（X Y Z U V W）显示，与语义轴的对应见 sides.yaml axis_map。
 */
import { useState } from 'react'
import { nativePost, type HwSide } from '../../../api/nativeWire'
import { UiButton, UiCard, UiSpace, UiSwitch, UiText } from '../../../components/ui'
import { useTelemetryStore } from '../../../stores/telemetry'
import { useNativeAction } from './useNativeAction'

export const SAFE_PARAS = ['HIGH_SPD', 'LOW_SPD', 'HOME_SPD', 'ACC', 'MAN_DIST', 'BACKLASH', 'COMP_SPEED', 'COMP_ZERO',
  'SOFT_NEG_LIMIT', 'SOFT_POS_LIMIT']
const READONLY_SHOWN = ['PULSE_EQUIV', 'ENCODER_EQUIV', 'SIGNAL_LEVEL']
const LABEL: Record<string, string> = {
  HIGH_SPD: '高速', LOW_SPD: '低速', HOME_SPD: '回零速度', ACC: '加速度', MAN_DIST: '手动距离', BACKLASH: '反向间隙',
  COMP_SPEED: '补偿速度', COMP_ZERO: '补偿零点', SOFT_NEG_LIMIT: '软限位 −', SOFT_POS_LIMIT: '软限位 +',
  PULSE_EQUIV: '脉冲当量', ENCODER_EQUIV: '编码器当量', SIGNAL_LEVEL: '信号电平',
}

type Axes = Record<string, Record<string, number | string>>

export function Mc600ParamsCard({ hw }: { hw: HwSide }) {
  const port = useTelemetryStore((state) => state.nativeConfig?.arms[hw]?.mc600_port ?? '')
  const [axes, setAxes] = useState<Axes | null>(null)
  const [edits, setEdits] = useState<Record<string, string>>({})
  const [saveRom, setSaveRom] = useState(false)
  const { busy, last, run, post } = useNativeAction()
  const names = axes ? Object.keys(axes) : []

  const read = () => run('probe', `${hw === 'hw_left' ? '左' : '右'}臂读取 MC600 参数`, async () => {
    const r = await nativePost(`/api/arm/${hw}/probe`)
    const data = r.data as { axes?: Axes } | null | undefined
    if (r.success && data?.axes) { setAxes(data.axes); setEdits({}) }
    return r
  })
  const pending = Object.entries(edits).filter(([, v]) => v.trim() !== '')
  const write = async () => {
    const writes = pending.map(([key, v]) => {
      const [axis, param] = key.split('|')
      return { axis: names.indexOf(axis), param, value: Number(v) }
    })
    if (writes.some((w) => !Number.isFinite(w.value) || w.axis < 0)) return
    const r = await post('write', `${hw === 'hw_left' ? '左' : '右'}臂写 MC600 参数`, `/api/arm/${hw}/params`, { writes, save_rom: saveRom })
    if (r.success) await read()
  }

  return (
    <UiCard title={`MC600 · ${hw === 'hw_left' ? '硬件左臂' : '硬件右臂'}`} extra={<UiText secondary>{port}</UiText>}>
      <div className="native-manual">
        <UiSpace size={6} wrap>
          <UiButton loading={busy === 'probe'} onClick={() => void read()}>读取参数</UiButton>
          <UiButton variant="primary" disabled={pending.length === 0} loading={busy === 'write'} onClick={() => void write()}>
            写入 {pending.length || ''} 项
          </UiButton>
          <UiSwitch checked={saveRom} onChange={setSaveRom} checkedChildren="写 ROM" unCheckedChildren="不写 ROM" />
          <UiText secondary>遥操作 / 录制中、急停锁存时后端拒绝读写；写入后逐项回读校验。</UiText>
        </UiSpace>
        {axes && (
          <table className="native-axis-table native-param-table">
            <thead><tr><th>参数</th>{names.map((a) => <th key={a}>{a}</th>)}</tr></thead>
            <tbody>
              {[...SAFE_PARAS, ...READONLY_SHOWN].map((param) => (
                <tr key={param} className={SAFE_PARAS.includes(param) ? '' : 'native-axis-disabled'}>
                  <td title={param}>{LABEL[param] ?? param}</td>
                  {names.map((a) => {
                    const v = axes[a]?.[param]
                    const key = `${a}|${param}`
                    return (
                      <td key={a}>
                        {SAFE_PARAS.includes(param) && typeof v === 'number' ? (
                          <input className="native-param-input" aria-label={`${a} ${param}`} placeholder={String(v)}
                            value={edits[key] ?? ''} onChange={(e) => setEdits({ ...edits, [key]: e.target.value })} />
                        ) : <small>{String(v ?? '—')}</small>}
                      </td>
                    )
                  })}
                </tr>
              ))}
            </tbody>
          </table>
        )}
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
