/**
 * 新平台（ROS 2 + MC600 / PGEA / HKVL / PICO 4）暂不提供的页面（B-35 五-E，用户决定）：
 * 导航与旧平台一致保留，但置灰、不可选中；直接输入地址也回到主页。后端接上对应功能后从这里删掉即可。
 */
export const unavailableRoutes: Record<string, string> = {
  '/model': '新平台后端暂未提供策略模型管理',
  '/fine-tune': '新平台后端暂未提供微调任务',
  '/auto': '新平台后端暂未提供自动执行',
}

export function routeUnavailable(path: string): string | null {
  return unavailableRoutes[path] ?? null
}
