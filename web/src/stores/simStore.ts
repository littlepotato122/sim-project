import { defineStore } from 'pinia'
import { api, type CatalogItem, type GlbAssetInfo, type MapMeta, type ScenarioRecord, type SimEvent, type TelemetryFrame } from '../services/api'

export const useSimStore = defineStore('sim', {
  state: () => ({
    maps: [] as MapMeta[],
    catalog: [] as CatalogItem[],
    glbAssets: [] as GlbAssetInfo[],
    modelLibDir: '',
    scenarios: [] as ScenarioRecord[],
    selectedScenarioId: '',
    activeScenarioConfig: null as Record<string, any> | null,

    sessionId: '',
    wsConnected: false,
    running: false,
    timeScale: 1,
    detailLevel: 'FULL' as 'FULL' | 'FAST',
    onlineImagery: false,
    cameraMode: 'GLOBAL' as 'GLOBAL' | 'FOLLOW_DEFENDER' | 'FOLLOW_UAV' | 'FOLLOW_MISSILE',
    replayMode: false,
    replayTitle: '',
    mapPickMode: 'NONE' as 'NONE' | 'DEFENDER_POS' | 'UAV_WP',

    latestFrame: null as TelemetryFrame | null,
    eventLog: [] as SimEvent[],
    statusBanner: '正在初始化仿真平台...',
  }),
  getters: {
    currentMap(state): MapMeta | undefined {
      const mid = state.activeScenarioConfig?.map_id || 'mountain_valley'
      return state.maps.find((m) => m.id === mid) || state.maps[0]
    },
    currentScenario(state): ScenarioRecord | undefined {
      return state.scenarios.find((s) => s.id === state.selectedScenarioId)
    },
  },
  actions: {
    async bootstrap() {
      const [maps, catalog, assets, scenarios] = await Promise.all([
        api.listMaps(),
        api.listCatalog(),
        api.listGlbAssets(),
        api.listScenarios(),
      ])
      this.maps = maps
      this.catalog = catalog
      this.glbAssets = assets.models
      this.modelLibDir = assets.model_lib_dir
      this.scenarios = scenarios
      if (scenarios.length > 0 && !this.selectedScenarioId) {
        this.selectedScenarioId = scenarios[0].id
        this.activeScenarioConfig = JSON.parse(JSON.stringify(scenarios[0].config))
      }
      this.statusBanner = '已连接 C++20 仿真引擎'
    },
    async refreshCatalogAndAssets() {
      const [catalog, assets] = await Promise.all([api.listCatalog(), api.listGlbAssets()])
      this.catalog = catalog
      this.glbAssets = assets.models
      this.modelLibDir = assets.model_lib_dir
    },
    async refreshScenarios() {
      this.scenarios = await api.listScenarios()
    },
    selectScenario(id: string) {
      const sc = this.scenarios.find((s) => s.id === id)
      if (!sc) return
      this.selectedScenarioId = sc.id
      this.activeScenarioConfig = JSON.parse(JSON.stringify(sc.config))
      this.replayMode = false
      this.replayTitle = ''
      this.eventLog = []
    },
    pushFrame(frame: TelemetryFrame) {
      this.latestFrame = frame
      if (frame.finished) {
        this.running = false
        this.statusBanner = `推演完成：${frame.finish_reason || 'DONE'} (${frame.sim_time_s.toFixed(2)}s)`
      }
      if (frame.events && frame.events.length > 0) {
        const meaningful = frame.events.filter((e) => e.category !== 'EO_BG_SAMPLE' && e.message)
        if (meaningful.length > 0) {
          this.eventLog = [...meaningful.reverse(), ...this.eventLog].slice(0, 60)
        }
      }
    },
  },
})
