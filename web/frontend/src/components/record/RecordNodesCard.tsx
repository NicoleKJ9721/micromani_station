/** 录制页侧栏：各 ROS 2 节点是否在线（紧凑版，详情见设置 → 系统连接）。 */
import { useNavigate } from 'react-router-dom'
import { nodeRows } from '../../nativeStatus'
import { useTelemetryStore } from '../../stores/telemetry'
import { UiButton, UiCard, UiTag } from '../ui'

export default function RecordNodesCard() {
  const native = useTelemetryStore((s) => s.native)
  const live = useTelemetryStore((s) => s.telemetryLink.state === 'live')
  const navigate = useNavigate()
  const rows = nodeRows(live ? native : null)
  const bad = rows.filter((r) => r.ok !== true)
  return (
    <UiCard title="设备节点" extra={<UiButton variant="text" onClick={() => void navigate('/settings#nodes')}>详情 -&gt;</UiButton>}>
      <div className="record-nodes">
        <UiTag tone={!live ? 'muted' : bad.length ? 'warning' : 'success'}>
          {!live ? '网关未连接' : bad.length ? `${rows.length - bad.length} / ${rows.length} 在线` : `全部 ${rows.length} 个在线`}
        </UiTag>
        {live && bad.map((r) => (
          <div key={r.node} className="record-nodes-row">
            <span>{r.name}</span>
            <UiTag tone={r.ok === null ? 'muted' : 'error'}>{r.ok === null ? '无数据' : '离线'}</UiTag>
          </div>
        ))}
      </div>
    </UiCard>
  )
}
