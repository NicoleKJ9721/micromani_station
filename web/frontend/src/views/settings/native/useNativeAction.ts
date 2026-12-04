/** 设置页原生操作的共用钩子：执行中禁用按钮、显示结果、写日志面板（B-35 五-E 第 3 步）。 */
import { useCallback, useState } from 'react'
import { nativePost, type NativeResult } from '../../../api/nativeWire'
import { useTelemetryStore } from '../../../stores/telemetry'

export function useNativeAction() {
  const injectLog = useTelemetryStore((state) => state.injectLog)
  const [busy, setBusy] = useState<string | null>(null)
  const [last, setLast] = useState<NativeResult | null>(null)
  const run = useCallback(async (key: string, label: string, call: () => Promise<NativeResult>) => {
    setBusy(key)
    try {
      const r = await call()
      setLast(r)
      injectLog(r.success ? 'INFO' : 'WARNING', `${label}：${r.message || (r.success ? '完成' : '失败')}`, '[BACKEND]')
      return r
    } finally {
      setBusy(null)
    }
  }, [injectLog])
  const post = useCallback((key: string, label: string, path: string, body?: unknown) =>
    run(key, label, () => nativePost(path, body)), [run])
  return { busy, last, run, post }
}
