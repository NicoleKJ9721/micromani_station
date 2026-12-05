/** B-35 第 4a 步：数据集页走 8080 原生接口；新后端没有的新建 / Hub 上传 / 真机回放置灰。 */
import { cleanup, render, screen, waitFor } from '@testing-library/react'
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import * as api from '../api'
import { nativeBase } from '../api/nativeWire'
import type { DatasetApi } from '../types'
import { DatasetView } from './DatasetView'

vi.mock('../api', async (importOriginal) => ({ ...await importOriginal<typeof import('../api')>(), mockMode: false }))

const episode = { id: 'episode_000001', name: 'Episode 1', task: 't', status: 'review', quality: 90, frames: 12, fps: 30, durationS: 0.4,
  createdAt: 0, warnings: [], samples: [] }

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
})
