/** R-10：相机帧率低于设定 90% 标注意色；安全文案不再声称监视软限位 / 力觉。 */
import { describe, expect, it } from 'vitest'
import type { NativeConfig, NativeSnapshot } from './api/nativeWire'
import { cameraStatus, safetyStatus } from './nativeStatus'

const cfg = { camera_info: { global: { connected: true, device: '/dev/video0', width: 1920, height: 1080, fps: 30, record: true } } } as unknown as NativeConfig
const snap = (fps: number) => ({ safety: { state: 1, age_s: 0.01 },
  cameras: { global: { online: true, age_s: 0.01, width: 1920, height: 1080, fps, device: '/dev/video0', record: true } } }) as unknown as NativeSnapshot

describe('nativeStatus', () => {
  it('相机帧率 < 90% 设定值为 warn', () => {
    expect(cameraStatus(snap(29), cfg, 'global').state).toBe('ok')
    const slow = cameraStatus(snap(20), cfg, 'global')
    expect(slow.state).toBe('warn')
    expect(slow.detail).toContain('低于设定 30 fps')
  })
  it('安全文案与 safety_supervisor 实际监视项一致', () => {
    const d = safetyStatus(snap(30)).detail
    expect(d).toContain('跟随误差')
    expect(d).toContain('软限位由驱动拒单')
    expect(d).not.toMatch(/软限位、力觉/)
  })
})
