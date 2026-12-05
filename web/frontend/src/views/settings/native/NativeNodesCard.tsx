/** ROS 2 节点状态（新平台，B-35 五-E 第 3c 步）：替换旧平台的 HAL 通信卡。按驱动列出在线、轮询频率、数据年龄。 */
import { fresh, type NativeSnapshot } from '../../../api/nativeWire'
import { UiCard, UiTag, UiText } from '../../../components/ui'
import { useTelemetryStore } from '../../../stores/telemetry'

type Rec = Record<string, unknown>
const HW_CN: Record<string, string> = { hw_left: '左', hw_right: '右' }

interface Row { name: string; node: string; ok: boolean | null; detail: string }

function nodeRows(snap: NativeSnapshot | null): Row[] {
  const rows: Row[] = []
  const age = (r: Rec | null | undefined) => (r && typeof r.age_s === 'number' ? `${(r.age_s * 1000).toFixed(0)} ms 前` : '—')
  const hz = (r: Rec | null | undefined) => (r && typeof r.loop_rate_hz === 'number' ? `${r.loop_rate_hz.toFixed(0)} Hz · ` : '')
  const add = (name: string, node: string, r: Rec | null | undefined, onlineKey = 'online') =>
    rows.push({ name, node, ok: r ? fresh(r) && r[onlineKey] !== false : null, detail: `${hz(r)}${age(r)}` })
  add('安全监督', 'safety_supervisor', snap?.safety as Rec | undefined, '_')
  for (const hw of ['hw_left', 'hw_right']) add(`${HW_CN[hw]}臂 MC600`, `mc600_${hw}`, snap?.arms?.[hw as 'hw_left'] as Rec | undefined)
  for (const hw of ['hw_left', 'hw_right']) add(`${HW_CN[hw]}夹爪 PGEA`, `pgea_${hw}`, snap?.grippers?.[hw as 'hw_left'] as Rec | undefined)
  for (const hw of ['hw_left', 'hw_right']) add(`${HW_CN[hw]}六维力 HKVL`, `hkvl_${hw}`, snap?.force_status?.[hw as 'hw_left'] as Rec | undefined, 'connected')
  add('PICO 桥', 'pico_bridge', snap?.xr as Rec | undefined, '_')
  add('遥操作映射', 'teleop_mapper', snap?.teleop as Rec | undefined, '_')
  add('录制', 'recorder', snap?.recorder as Rec | undefined, '_')
  for (const [key, c] of Object.entries(snap?.cameras ?? {})) add(`相机 ${key}`, `camera_${key}`, c as Rec | null)
  return rows
}

export function NativeNodesCard() {
  const native = useTelemetryStore((state) => state.native)
  const live = useTelemetryStore((state) => state.telemetryLink.state === 'live')
  const rows = nodeRows(live ? native : null)
  const bad = rows.filter((r) => r.ok === false).length
  return (
    <UiCard title="ROS 2 节点" extra={<UiTag tone={!live ? 'muted' : bad ? 'warning' : 'success'}>{!live ? '网关未连接' : bad ? `${bad} 个异常` : '全部在线'}</UiTag>}>
      <div className="native-manual">
        <UiText secondary>界面经 Web 网关（8080）读取各节点状态；节点由 ros2 launch 管理，网页关闭不影响运行。</UiText>
        <table className="native-axis-table">
          <thead><tr><th>功能</th><th>节点</th><th>状态</th><th>频率 / 数据</th></tr></thead>
          <tbody>
            {rows.map((r) => (
              <tr key={r.node}>
                <td>{r.name}</td><td><small>{r.node}</small></td>
                <td><UiTag tone={r.ok === null ? 'muted' : r.ok ? 'success' : 'error'}>{r.ok === null ? '无数据' : r.ok ? '在线' : '离线'}</UiTag></td>
                <td><small>{r.detail}</small></td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </UiCard>
  )
}
