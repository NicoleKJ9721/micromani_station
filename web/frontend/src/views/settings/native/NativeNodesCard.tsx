/** ROS 2 节点状态（新平台，B-35 五-E 第 3c 步）：替换旧平台的 HAL 通信卡。按驱动列出在线、轮询频率、数据年龄。 */
import { UiCard, UiTag, UiText } from '../../../components/ui'
import { nodeRows } from '../../../nativeStatus'
import { useTelemetryStore } from '../../../stores/telemetry'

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
