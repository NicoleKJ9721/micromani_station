/** T-02：页面是否在前台。后台标签页不拉相机流，免得占住浏览器对同一主机的 6 条连接，挤掉急停 / 点动请求。 */
import { useSyncExternalStore } from 'react'

function subscribe(onChange: () => void) {
  document.addEventListener('visibilitychange', onChange)
  return () => document.removeEventListener('visibilitychange', onChange)
}

export function useDocumentVisible(): boolean {
  return useSyncExternalStore(subscribe, () => !document.hidden, () => true)
}
