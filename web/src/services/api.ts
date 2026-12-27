export interface MeshAxisFix {
  heading_offset_deg: number
  pitch_offset_deg: number
  roll_offset_deg: number
  scale: number
  min_pixel_size: number
}

export interface CatalogItem {
  id: string
  category: 'uav' | 'sensor' | 'weapon' | 'platform'
  model_type: string
  name: string
  is_builtin: boolean
  glb_asset: string
  mesh_axis_fix: Partial<MeshAxisFix>
  params: Record<string, any>
  updated_at?: string
}

export interface GlbAssetInfo {
  filename: string
  url: string
  size_bytes: number
}

export interface MapMeta {
  id: string
  name: string
  origin_lla: { lat_deg: number; lon_deg: number; alt_m: number }
  base_alt_m: number
  terrain_glb?: string
  ortho_png?: string
  buildings?: Array<{
    id: string
    name?: string
    polygon_enu: number[][]
    base_z: number
    roof_z: number
  }>
}

export interface ScenarioRecord {
  id: string
  name: string
  scene_type: string
  is_template: boolean
  description: string
  config: Record<string, any>
  created_at?: string
  updated_at?: string
}

export interface EntityPoseSample {
  id: number
  name: string
  role: string
  faction: string
  model_id: string
  lat_deg: number
  lon_deg: number
  alt_m: number
  enu: [number, number, number]
  vel_mps: [number, number, number]
  speed_mps: number
  heading_deg: number
  pitch_deg: number
  roll_deg: number
  damage_level: string
  state_tag: string
  alive: boolean
  glb_asset?: string
  mesh_axis_fix?: MeshAxisFix
  components_health?: Record<string, any>
}

export interface VisualPrimitive {
  kind: string
  source_id: number
  target_id: number
  origin_enu: [number, number, number]
  target_enu: [number, number, number]
  radius_m: number
  azimuth_deg: number
  half_angle_deg: number
  color_hex: string
  label: string
}

export interface SimEvent {
  sim_time_us: number
  sim_time_s: number
  category: string
  actor_id: number
  target_id: number
  message: string
  data: Record<string, any>
}

export interface TelemetryFrame {
  scenario_epoch_utc: string
  timestamp_utc: string
  sim_time_us: number
  sim_time_s: number
  time_scale: number
  detail_level: 'FULL' | 'FAST' | 'HEADLESS'
  finished: boolean
  finish_reason: string
  entities: EntityPoseSample[]
  visuals: VisualPrimitive[]
  events: SimEvent[]
  hud_stats: Record<string, any>
}

async function reqJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(url, {
    ...init,
    headers: {
      ...(init?.body && !(init.body instanceof ArrayBuffer) ? { 'Content-Type': 'application/json' } : {}),
      ...(init?.headers || {}),
    },
  })
  if (!res.ok) {
    const txt = await res.text()
    throw new Error(`${res.status}: ${txt}`)
  }
  return res.json()
}

export const api = {
  health: () => reqJson<any>('/api/v1/health'),
  listMaps: () => reqJson<MapMeta[]>('/api/v1/maps'),
  listGlbAssets: () => reqJson<{ model_lib_dir: string; models: GlbAssetInfo[] }>('/api/v1/assets/models'),
  uploadGlbAsset: async (filename: string, buffer: ArrayBuffer) => {
    return reqJson<GlbAssetInfo>('/api/v1/assets/models', {
      method: 'POST',
      headers: { 'X-Filename': filename, 'Content-Type': 'application/octet-stream' },
      body: buffer,
    })
  },

  listCatalog: (category?: string) =>
    reqJson<CatalogItem[]>(category ? `/api/v1/catalog?category=${category}` : '/api/v1/catalog'),
  createCatalog: (item: CatalogItem) =>
    reqJson<CatalogItem>('/api/v1/catalog', { method: 'POST', body: JSON.stringify(item) }),
  updateCatalog: (id: string, item: CatalogItem) =>
    reqJson<CatalogItem>(`/api/v1/catalog/${encodeURIComponent(id)}`, { method: 'PUT', body: JSON.stringify(item) }),
  cloneCatalog: (id: string, new_id: string, new_name: string) =>
    reqJson<CatalogItem>(`/api/v1/catalog/${encodeURIComponent(id)}/clone`, {
      method: 'POST',
      body: JSON.stringify({ new_id, new_name }),
    }),
  deleteCatalog: (id: string) =>
    reqJson<any>(`/api/v1/catalog/${encodeURIComponent(id)}`, { method: 'DELETE' }),

  listScenarios: () => reqJson<ScenarioRecord[]>('/api/v1/scenarios'),
  createScenario: (sc: Partial<ScenarioRecord>) =>
    reqJson<ScenarioRecord>('/api/v1/scenarios', { method: 'POST', body: JSON.stringify(sc) }),
  updateScenario: (id: string, sc: Partial<ScenarioRecord>) =>
    reqJson<ScenarioRecord>(`/api/v1/scenarios/${encodeURIComponent(id)}`, { method: 'PUT', body: JSON.stringify(sc) }),
  deleteScenario: (id: string) =>
    reqJson<any>(`/api/v1/scenarios/${encodeURIComponent(id)}`, { method: 'DELETE' }),

  createSession: (payload: {
    scenario_id?: string
    scenario_config?: Record<string, any>
    seed?: number
    time_scale?: number
    detail_level?: 'FULL' | 'FAST'
    auto_start?: boolean
  }) => reqJson<any>('/api/v1/sessions', { method: 'POST', body: JSON.stringify(payload) }),

  controlSession: (
    sessionId: string,
    payload: { command: string; time_scale?: number; detail_level?: 'FULL' | 'FAST' }
  ) =>
    reqJson<any>(`/api/v1/sessions/${encodeURIComponent(sessionId)}/control`, {
      method: 'POST',
      body: JSON.stringify(payload),
    }),

  startMonteCarlo: (payload: Record<string, any>) =>
    reqJson<any>('/api/v1/headless/monte-carlo', { method: 'POST', body: JSON.stringify(payload) }),
  listRuns: () => reqJson<any[]>('/api/v1/runs'),
  getRun: (runId: string) => reqJson<any>(`/api/v1/runs/${encodeURIComponent(runId)}`),
  getRunTrials: (runId: string, limit = 200, offset = 0) =>
    reqJson<any[]>(`/api/v1/runs/${encodeURIComponent(runId)}/trials?limit=${limit}&offset=${offset}`),
  getTrialCzml: (runId: string, idx: number) =>
    reqJson<any[]>(`/api/v1/runs/${encodeURIComponent(runId)}/trials/${idx}/czml`),
}
