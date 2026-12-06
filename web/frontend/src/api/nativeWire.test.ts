/** R-08：原生快照翻译——事件按服务端 seq 去重（不依赖浏览器时钟）、离线保持末值、未启用轴恒 false。 */
import { describe, expect, it } from 'vitest'
import { NativeWireTranslator, type NativeConfig, type NativeSnapshot } from './nativeWire'

const arm = { axis_map: [0, 1, 2, 3, 4, 5], axis_sign: [1, 1, 1, 1, 1, 1], soft_min: Array(6).fill(-5), soft_max: Array(6).fill(5),
  has_gripper: true }
const cfg: NativeConfig = {
  contract: 't', operator_to_hw: { left: 'hw_right', right: 'hw_left' }, axis_names: [], axis_units: [],
  arms: { hw_left: { ...arm, enabled_axes: [true, true, true, true, true, false] }, hw_right: { ...arm, enabled_axes: Array(6).fill(true) } },
  gripper_max_mm: 10, following_error_limit: null, force_warn: [], cameras: [], camera_info: {}, recording_available: true, manual: null,
} as unknown as NativeConfig

function snap(patch: Partial<NativeSnapshot> = {}): NativeSnapshot {
  return {
    safety: { state: 2, age_s: 0.01 },
    arms: { hw_left: { online: true, age_s: 0.01, cmd_pos: [1, 2, 3, 4, 5, 6] }, hw_right: { online: true, age_s: 0.01, cmd_pos: [0, 0, 0, 0, 0, 0] } },
    grippers: { hw_left: { online: true, age_s: 0.01, opening_mm: 3 }, hw_right: { online: true, age_s: 0.01, opening_mm: 4 } },
    ...patch,
  } as NativeSnapshot
}
const logs = (out: Array<Record<string, unknown>>) => out.filter((m) => m.type === 'log').map((m) => (m.data as { msg: string }).msg)

describe('NativeWireTranslator（R-08）', () => {
  it('事件按 seq 去重：首份快照不回放历史，之后只发新 seq；与浏览器时钟无关；网关重启后 seq 从头也能收到', () => {
    const tr = new NativeWireTranslator(() => cfg)
    // 服务端时钟比浏览器慢一小时也不影响
    const t = Date.now() / 1000 - 3600
    expect(logs(tr.translate(snap({ events: [{ seq: 1, t, level: 'info', text: '旧事件' }] })))).toEqual([])
    expect(logs(tr.translate(snap({ events: [{ seq: 1, t, text: '旧事件' }, { seq: 2, t: t + 1, text: '新事件' }] })))).toEqual(['新事件'])
    expect(logs(tr.translate(snap({ events: [{ seq: 1, t, text: '旧事件' }, { seq: 2, t: t + 1, text: '新事件' }] })))).toEqual([])
    expect(logs(tr.translate(snap({ events: [{ seq: 1, t: t + 9, text: '重启后' }] })))).toEqual(['重启后'])
  })

  it('首份快照没有事件时，后续第一条事件照常显示', () => {
    const tr = new NativeWireTranslator(() => cfg)
    expect(logs(tr.translate(snap({ events: [] })))).toEqual([])
    expect(logs(tr.translate(snap({ events: [{ seq: 7, t: 1, text: '急停' }] })))).toEqual(['急停'])
  })

  it('旧网关（无 seq）按 t+文本去重', () => {
    const tr = new NativeWireTranslator(() => cfg)
    expect(logs(tr.translate(snap({ events: [{ t: 5, text: 'a' }] })))).toEqual([])
    expect(logs(tr.translate(snap({ events: [{ t: 5, text: 'a' }, { t: 4, text: 'b' }] })))).toEqual(['b'])
  })

  it('臂 / 夹爪离线时保持末次读数，不回到 0；未启用的轴恒为 false', () => {
    const tr = new NativeWireTranslator(() => cfg)
    tr.translate(snap())
    const f = tr.frame(snap({ arms: { hw_left: { online: false, age_s: 9 }, hw_right: { online: true, age_s: 0.01, cmd_pos: [0, 0, 0, 0, 0, 0] } },
      grippers: { hw_left: { online: false, age_s: 9 }, hw_right: { online: true, age_s: 0.01, opening_mm: 4 } } }))
    expect((f.jointPositions as number[]).slice(0, 6)).toEqual([1000, 2000, 3000, 4, 5, 6])
    expect(f.gripperPositions).toEqual([3, 4])
    expect((f.motionEnabled as Record<string, unknown>).left).toBeNull()
    const on = tr.frame(snap()).motionAxisEnabled as Record<string, unknown[]>
    expect(on.left).toEqual([true, true, true, true, true, false])
    expect(on.right).toEqual(Array(6).fill(true))
  })
})
