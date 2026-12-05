/**
 * 遥操作 Tab（新平台，B-35 五-E 第 3d 步）：PICO 4 手柄状态 + teleop_mapper 跟随状态 + 开始 / 停止遥操作。
 * 替换旧平台的 Omega.7 主手卡与 EPG006 夹爪卡；映射参数（增益、死区、限速、滤波、夹爪开合）用同 Tab 的在线参数卡改。
 */
import { fresh, safetyState, type HwSide } from '../../../api/nativeWire'
import { UiButton, UiCard, UiSpace, UiTag, UiText } from '../../../components/ui'
import { GEAR_CN } from '../../../nativeStatus'
import { useTelemetryStore } from '../../../stores/telemetry'
import { useNativeAction } from './useNativeAction'

type Rec = Record<string, unknown>
const HW_CN: Record<HwSide, string> = { hw_left: '硬件左臂', hw_right: '硬件右臂' }
const OP = [{ side: 'left', label: '左手' }, { side: 'right', label: '右手' }] as const
const arr = (v: unknown) => (Array.isArray(v) ? v : [])
const pct = (v: unknown) => (typeof v === 'number' ? `${Math.round(v * 100)}%` : '—')

export function NativeTeleopCard() {
  const native = useTelemetryStore((state) => state.native)
  const cfg = useTelemetryStore((state) => state.nativeConfig)
  const { busy, last, post } = useNativeAction()
  const xr = fresh(native?.xr) ? native!.xr as Rec : null
  const tp = fresh(native?.teleop) ? native!.teleop as Rec : null
  const state = native ? safetyState(native) : 0
  const connected = Boolean(xr?.connected)
  const battery = typeof xr?.battery_percent === 'number' && xr.battery_percent >= 0 ? `${xr.battery_percent}%` : null
  const gear = typeof tp?.gear === 'number' ? GEAR_CN[tp.gear] ?? String(tp.gear) : '—'
  const rate = typeof tp?.rate_hz === 'number' ? `${tp.rate_hz.toFixed(0)} Hz` : '—'
  return (
    <UiCard title="PICO 4 遥操作" extra={
      <UiSpace size={4}>
        <UiTag tone={connected ? 'success' : 'muted'}>{connected ? `已连接${battery ? ` · 电量 ${battery}` : ''}` : '未连接'}</UiTag>
        <UiTag tone={state === 3 || state === 4 ? 'processing' : 'muted'}>{state === 3 || state === 4 ? '遥操作中' : '未开始'}</UiTag>
      </UiSpace>
    }>
      <div className="native-manual">
        <UiText secondary>握持键 = 离合（捏住才跟随）· 扳机 = 夹爪开合 · A / X = 切档位 · 按住 B / Y = 旋转生效 · 摇杆 = 微动。离合重新捏住时以当前位姿为参考，不会跳。</UiText>
        <UiSpace size={6} wrap>
          <UiButton variant="primary" disabled={state !== 2} loading={busy === 'start'}
            onClick={() => post('start', '开始遥操作', '/api/safety/start_teleop')}>开始遥操作</UiButton>
          <UiButton disabled={state !== 3} loading={busy === 'stop'}
            onClick={() => post('stop', '停止遥操作', '/api/safety/stop_teleop')}>停止遥操作</UiButton>
          <UiText secondary>档位 {gear} · 映射 {rate}{state < 2 ? ' · 先在“安全与力觉”Tab 使能两臂' : ''}</UiText>
        </UiSpace>
        <table className="native-axis-table">
          <thead><tr><th>手柄</th><th>控制</th><th>跟踪</th><th>握持 / 扳机</th><th>离合</th><th>旋转</th><th>夹爪对位</th><th>不跟随原因</th></tr></thead>
          <tbody>
            {OP.map(({ side, label }, i) => {
              const h = (xr?.[side] ?? null) as Rec | null
              const hw = cfg?.operator_to_hw?.[side] as HwSide | undefined
              const blocker = String(arr(tp?.blocker)[i] ?? '')
              const clutch = Boolean(arr(tp?.clutch_engaged)[i])
              return (
                <tr key={side}>
                  <td>{label}</td>
                  <td><small>{hw ? HW_CN[hw] : '—'}</small></td>
                  <td><UiTag tone={!xr ? 'muted' : h?.tracked ? 'success' : 'warning'}>{!xr ? '无数据' : h?.tracked ? '跟踪中' : '丢失'}</UiTag></td>
                  <td><small>{pct(h?.grip)} / {pct(h?.trigger)}</small></td>
                  <td>{tp ? (clutch ? <UiTag tone="processing">捏住</UiTag> : '松开') : '—'}</td>
                  <td>{tp ? (arr(tp.rotation_enabled)[i] ? '生效' : '锁定') : '—'}</td>
                  <td>{tp ? (arr(tp.gripper_synced)[i] ? '已接管' : '未对位') : '—'}</td>
                  <td><small>{tp ? (blocker || (clutch ? '正在跟随' : '—')) : '—'}</small></td>
                </tr>
              )
            })}
          </tbody>
        </table>
        {last && <div className={`native-result ${last.success ? 'ok' : 'fail'}`} role="status">{last.success ? '✓' : '✗'} {last.message}</div>}
      </div>
    </UiCard>
  )
}
