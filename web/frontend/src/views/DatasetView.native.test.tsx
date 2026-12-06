/** B-35 第 4a 步：数据集页走 8080 原生接口；新后端没有的新建 / Hub 上传 / 真机回放置灰。 */
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import * as api from '../api'
import { nativeBase } from '../api/nativeWire'
import type { DatasetApi } from '../types'
import { DatasetView } from './DatasetView'

vi.mock('../api', async (importOriginal) => ({ ...await importOriginal<typeof import('../api')>(), mockMode: false }))

const episode = { id: 'episode_000001', name: 'Episode 1', task: 't', status: 'review', quality: 90, frames: 12, fps: 30, durationS: 0.4,
  createdAt: 0, warnings: ['右腕相机丢帧 3%', '硬件左臂 起始夹爪反馈仅 1.20 mm'], samples: [],
  qualityAssessment: { recommendation: 'rerecord', reasons: [
    { severity: 'rerecord', code: 'start_gripper_state', message: '硬件左臂 起始夹爪反馈仅 1.20 mm' },
    { severity: 'review', code: 'camera_drop', message: '全局相机丢帧 2%' }] } }

beforeEach(() => {
  vi.spyOn(api, 'fetchDatasets').mockResolvedValue([{ id: 'demo_cam', name: 'demo_cam', status: 'local', root: '/d', fps: 30,
    format: 'lerobot-v3-native', episodes: [episode] }] as unknown as DatasetApi[])
  vi.stubGlobal('fetch', vi.fn(async () => new Response('{}', { status: 503 })))
})
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals() })

describe('数据集页（新平台）', () => {
  it('数据集接口指向 8080 原生网关', () => {
    expect(api.datasetBase).toBe(nativeBase)
    expect(api.datasetBase).toMatch(/:8080$/)
  })

  it('新建 / Hub 上传不可点；真机回放显示不支持说明', async () => {
    render(<DatasetView />)
    await waitFor(() => expect(document.querySelectorAll('.dataset-row-button')).toHaveLength(1))
    expect(screen.getByRole('button', { name: /新建数据集/ })).toBeDisabled()
    expect(screen.getByRole('button', { name: /Hub 上传/ })).toBeDisabled()
    expect(await screen.findByText(/新平台后端暂不支持按 episode 回放/)).toBeInTheDocument()
  })

  it('U-06：质检区显示真实结论、全部原因与告警（去重）；删数据集确认框写明名称与条数', async () => {
    render(<DatasetView />)
    const checks = await screen.findByLabelText('质检结果')
    const items = [...checks.querySelectorAll('.check-item')].map((el) => [el.className, el.textContent])
    expect(items).toEqual([
      ['check-item check-item-error', '质检结论：建议重录'],
      ['check-item check-item-error', '硬件左臂 起始夹爪反馈仅 1.20 mm'],
      ['check-item check-item-warn', '全局相机丢帧 2%'],
      ['check-item check-item-warn', '右腕相机丢帧 3%'],
    ])
    const confirm = vi.spyOn(window, 'confirm').mockReturnValue(false)
    fireEvent.click(within(document.querySelector('.dataset-edit-actions') as HTMLElement).getByRole('button', { name: /删除/ }))
    expect(confirm).toHaveBeenCalledWith(expect.stringContaining('删除数据集“demo_cam”（1 条片段）'))
  })
})
