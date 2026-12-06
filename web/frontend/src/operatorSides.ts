/**
 * U-01：全站左右栏统一为“左栏 = 硬件左臂，右栏 = 硬件右臂”（与总览页、录制页现有布局一致），
 * 每栏同时标出对应的操作者手（默认：硬件左臂 ← 操作者右手）。对应关系一律读 nativeConfig.operator_to_hw，
 * 不再各页面写死。数据集里的侧序是操作者侧（数据契约 operator_left 在前），显示时按这里换算到硬件栏位。
 */
import { SIDE_OF, type HwSide, type NativeConfig } from './api/nativeWire'

export type OperatorSide = 'left' | 'right'
export const HW_COLUMNS: readonly HwSide[] = ['hw_left', 'hw_right']

/** 操作者手 → 硬件臂（缺配置时用数据契约的默认对应：左手 → 硬件右臂）。 */
export function hwForOperator(cfg: NativeConfig | null | undefined, op: OperatorSide): HwSide {
  return cfg?.operator_to_hw?.[op] ?? (op === 'left' ? 'hw_right' : 'hw_left')
}

/** 硬件臂 → 操作者手。 */
export function operatorForHw(cfg: NativeConfig | null | undefined, hw: HwSide): OperatorSide {
  return hwForOperator(cfg, 'left') === hw ? 'left' : 'right'
}

/** 操作者手 → 遥测帧里的硬件侧（'left' = 硬件左臂）。 */
export function frameSideForOperator(cfg: NativeConfig | null | undefined, op: OperatorSide): 'left' | 'right' {
  return SIDE_OF[hwForOperator(cfg, op)]
}

/** “硬件左臂 · 操作者右手”。 */
export function armLabel(cfg: NativeConfig | null | undefined, hw: HwSide): string {
  return `${hw === 'hw_left' ? '硬件左臂' : '硬件右臂'} · ${operatorForHw(cfg, hw) === 'left' ? '操作者左手' : '操作者右手'}`
}

/** 硬件臂对应的腕部相机（wrist_left 装在硬件左臂上）。 */
export function wristCameraForHw(hw: HwSide): 'wrist_left' | 'wrist_right' {
  return hw === 'hw_left' ? 'wrist_left' : 'wrist_right'
}
