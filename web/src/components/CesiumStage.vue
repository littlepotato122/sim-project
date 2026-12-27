<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { CesiumStageController } from '../cesium/CesiumStageController'
import { useSimStore } from '../stores/simStore'
import { api } from '../services/api'

const emit = defineEmits<{
  (e: 'open-model-editor'): void
  (e: 'open-scenario-editor'): void
  (e: 'open-eval-dashboard'): void
}>()

const store = useSimStore()
const containerRef = ref<HTMLElement | null>(null)

// Strictly non-reactive Cesium controller handle
let controller: CesiumStageController | null = null
let ws: WebSocket | null = null

const speedOptions = [1, 5, 20, 50]

const targetEntity = computed(() =>
  store.latestFrame?.entities.find((e) => e.role === 'uav' && e.faction === 'red')
)
const activeMissiles = computed(() =>
  (store.latestFrame?.entities || []).filter((e) => e.role === 'missile' && e.alive).length
)

const damageColorClass = (lvl: string) => lvl || 'L0_NONE'

function closeWs() {
  if (ws) {
    ws.onclose = null
    ws.close()
    ws = null
  }
  store.wsConnected = false
}

function connectWs(sessionId: string) {
  closeWs()
  const proto = location.protocol === 'https:' ? 'wss' : 'ws'
  const url = `${proto}://${location.host}/ws/sim/${sessionId}`
  ws = new WebSocket(url)
  ws.onopen = () => {
    store.wsConnected = true
  }
  ws.onmessage = (ev) => {
    try {
      const frame = JSON.parse(ev.data)
      store.pushFrame(frame)
      controller?.applyTelemetryFrame(frame)
    } catch (err) {
      console.error('WS frame parse error:', err)
    }
  }
  ws.onclose = () => {
    store.wsConnected = false
  }
}

async function initSession(autoStart = false) {
  if (!store.activeScenarioConfig) return
  store.replayMode = false
  store.replayTitle = ''
  store.eventLog = []
  controller?.exitReplay()
  controller?.clearLiveEntities()

  const mapMeta = store.currentMap
  if (mapMeta && controller) {
    await controller.loadMap(mapMeta)
  }

  const res = await api.createSession({
    scenario_id: store.selectedScenarioId,
    scenario_config: store.activeScenarioConfig,
    seed: 42,
    time_scale: store.timeScale,
    detail_level: store.detailLevel,
    auto_start: autoStart,
  })
  store.sessionId = res.session_id
  store.running = autoStart
  store.statusBanner = autoStart ? '实时推演运行中' : '就绪 — 点击“开始推演”启动'
  if (res.initial_frame) {
    store.pushFrame(res.initial_frame)
    controller?.applyTelemetryFrame(res.initial_frame)
  }
  connectWs(res.session_id)
}

async function toggleRun() {
  if (store.replayMode) {
    await initSession(true)
    return
  }
  if (!store.sessionId) {
    await initSession(true)
    return
  }
  if (store.running) {
    await api.controlSession(store.sessionId, { command: 'pause' })
    store.running = false
    store.statusBanner = '已暂停'
  } else {
    if (store.latestFrame?.finished) {
      await initSession(true)
      return
    }
    await api.controlSession(store.sessionId, { command: 'resume' })
    store.running = true
    store.statusBanner = `推演运行中 (${store.timeScale}x · ${store.detailLevel})`
  }
}

async function resetSim() {
  if (!store.sessionId || store.replayMode) {
    await initSession(false)
    return
  }
  controller?.clearLiveEntities()
  store.eventLog = []
  await api.controlSession(store.sessionId, { command: 'reset' })
  store.running = false
  store.statusBanner = '已重置到初始状态'
}

async function setSpeed(spd: number) {
  store.timeScale = spd
  if (spd >= 20 && store.detailLevel !== 'FAST') {
    store.detailLevel = 'FAST'
    controller?.setDetailLevel('FAST')
    if (store.sessionId) {
      await api.controlSession(store.sessionId, { command: 'set_detail', detail_level: 'FAST' })
    }
  }
  if (store.sessionId) {
    await api.controlSession(store.sessionId, { command: 'set_speed', time_scale: spd })
  }
  store.statusBanner = `推演倍速已切换为 ${spd}x（${store.detailLevel === 'FAST' ? '自动快速降级' : '精细'}；物理步长恒定 10 ms，末端 1 ms RK4 子步不变）`
}

async function setDetail(lvl: 'FULL' | 'FAST') {
  store.detailLevel = lvl
  controller?.setDetailLevel(lvl)
  if (store.sessionId) {
    await api.controlSession(store.sessionId, { command: 'set_detail', detail_level: lvl })
  }
  store.statusBanner =
    lvl === 'FULL' ? '已切换至精细模式：显示视锥、光束与全细节轨迹' : '已切换至快速模式：忽略特效细节，流畅展示核心位姿'
}

function setCamera(mode: 'GLOBAL' | 'FOLLOW_DEFENDER' | 'FOLLOW_UAV' | 'FOLLOW_MISSILE') {
  store.cameraMode = mode
  controller?.setCameraMode(mode)
}

function toggleOnlineImagery() {
  store.onlineImagery = !store.onlineImagery
  controller?.setOnlineImagery(store.onlineImagery)
}

async function handleScenarioChange(ev: Event) {
  const id = (ev.target as HTMLSelectElement).value
  store.selectScenario(id)
  await initSession(false)
}

async function loadCzmlReplay(czml: any[], title: string) {
  closeWs()
  store.running = false
  store.replayMode = true
  store.replayTitle = title
  store.statusBanner = `正在三维复盘：${title}`
  const mapMeta = store.currentMap
  if (mapMeta && controller) {
    await controller.loadMap(mapMeta)
  }
  await controller?.loadCzmlReplay(czml)
}

async function exitReplay() {
  await initSession(false)
}

watch(
  () => store.mapPickMode,
  (mode) => {
    if (!controller) return
    if (mode === 'NONE') {
      controller.setOnMapPick(null)
    } else {
      controller.setOnMapPick((enu) => {
        if (!store.activeScenarioConfig) return
        if (mode === 'DEFENDER_POS') {
          const def = store.activeScenarioConfig.defenders?.[0]
          if (def) {
            if (def.mover_type === 'ground_route') {
              def.waypoints_enu = [[enu[0], enu[1]], ...(def.waypoints_enu || []).slice(1)]
            } else {
              def.pos_enu = [enu[0], enu[1], 2.0]
            }
          }
          store.statusBanner = `已通过地图选点更新防御阵地 ENU (${enu[0]}, ${enu[1]})`
        } else if (mode === 'UAV_WP') {
          const tgt = store.activeScenarioConfig.targets?.[0]
          if (tgt) {
            const wps = tgt.waypoints_enu || []
            wps.unshift([enu[0], enu[1], 50.0])
            tgt.waypoints_enu = wps
          }
          store.statusBanner = `已插入无人机来袭航路点 ENU (${enu[0]}, ${enu[1]})`
        }
        store.mapPickMode = 'NONE'
      })
    }
  }
)

defineExpose({ initSession, loadCzmlReplay })

onMounted(async () => {
  if (!containerRef.value) return
  controller = new CesiumStageController(containerRef.value)
  await store.bootstrap()
  await initSession(false)
})

onBeforeUnmount(() => {
  closeWs()
  controller?.destroy()
  controller = null
})
</script>

<template>
  <div class="stage-root">
    <div ref="containerRef" class="cesium-container"></div>

    <!-- Top Tactical Command Bar -->
    <header class="top-bar">
      <div class="brand">
        <span class="dot"></span>
        <span>C-UAS 交战级仿真评估平台</span>
      </div>

      <select class="sc-select" :value="store.selectedScenarioId" @change="handleScenarioChange">
        <option v-for="sc in store.scenarios" :key="sc.id" :value="sc.id">
          {{ sc.name }}
        </option>
      </select>

      <div class="btn-group">
        <button class="primary" @click="toggleRun">
          {{ store.running ? '暂停' : store.latestFrame?.finished ? '重新推演' : '开始推演' }}
        </button>
        <button @click="resetSim">重置</button>
      </div>

      <div class="btn-group" title="物理步长恒定 10 ms，高倍速仅提升墙钟推进速率">
        <span class="grp-label">倍速</span>
        <button
          v-for="s in speedOptions"
          :key="s"
          :class="{ active: store.timeScale === s }"
          @click="setSpeed(s)"
        >
          {{ s }}x
        </button>
      </div>

      <div class="btn-group">
        <button :class="{ active: store.detailLevel === 'FULL' }" @click="setDetail('FULL')">精细</button>
        <button :class="{ active: store.detailLevel === 'FAST' }" @click="setDetail('FAST')">快速</button>
      </div>

      <div class="btn-group">
        <button :class="{ active: store.onlineImagery }" @click="toggleOnlineImagery">
          {{ store.onlineImagery ? '在线影像' : '离线本地图' }}
        </button>
      </div>

      <div class="spacer"></div>

      <div class="btn-group">
        <button @click="emit('open-model-editor')">模型编辑</button>
        <button @click="emit('open-scenario-editor')">想定编辑</button>
        <button class="primary" @click="emit('open-eval-dashboard')">蒙特卡洛评估</button>
      </div>
    </header>

    <!-- Map Picking Banner -->
    <div v-if="store.mapPickMode !== 'NONE'" class="pick-banner">
      请在三维场景中点击位置以设置：{{ store.mapPickMode === 'DEFENDER_POS' ? '防御阵地位置' : '无人机来袭起点' }}
      <button @click="store.mapPickMode = 'NONE'">取消</button>
    </div>

    <!-- CZML Replay Banner -->
    <div v-if="store.replayMode" class="replay-banner">
      <span>CZML 确定性单局复盘中：{{ store.replayTitle }}</span>
      <button @click="exitReplay">退出复盘</button>
    </div>

    <!-- Left Telemetry & Target Component Vulnerability HUD -->
    <aside class="hud-left">
      <div class="hud-card">
        <div class="hud-title">
          <span>实时态势指标</span>
          <span class="ws-pill" :class="{ on: store.wsConnected }">
            {{ store.wsConnected ? 'WS 在线' : store.replayMode ? 'CZML 回放' : '离线' }}
          </span>
        </div>
        <div class="kv-grid">
          <div class="kv">
            <label>仿真时钟</label>
            <strong>{{ (store.latestFrame?.sim_time_s ?? 0).toFixed(2) }} s</strong>
          </div>
          <div class="kv">
            <label>观测 BDA</label>
            <strong>{{ store.latestFrame?.hud_stats?.bda_state ?? 'ALIVE' }}</strong>
          </div>
          <div class="kv">
            <label>光电背景</label>
            <strong>{{ store.latestFrame?.hud_stats?.background_medium ?? 'SKY' }}</strong>
          </div>
          <div class="kv">
            <label>跟瞄抖动</label>
            <strong>{{ Number(store.latestFrame?.hud_stats?.eo_jitter_mrad ?? 0).toFixed(2) }} mrad</strong>
          </div>
          <div class="kv">
            <label>已发导弹</label>
            <strong>{{ store.latestFrame?.hud_stats?.missiles_fired ?? 0 }} / 在空 {{ activeMissiles }}</strong>
          </div>
          <div class="kv">
            <label>最佳脱靶量</label>
            <strong>
              {{
                (store.latestFrame?.hud_stats?.best_miss_m ?? -1) >= 0
                  ? Number(store.latestFrame?.hud_stats?.best_miss_m).toFixed(2) + ' m'
                  : '--'
              }}
            </strong>
          </div>
        </div>
      </div>

      <div v-if="targetEntity && store.detailLevel === 'FULL'" class="hud-card">
        <div class="hud-title">
          <span>{{ targetEntity.name }} 部件易损性</span>
          <span class="badge" :class="damageColorClass(targetEntity.damage_level)">
            {{ targetEntity.damage_level }}
          </span>
        </div>
        <div class="comp-list">
          <div
            v-for="(val, key) in targetEntity.components_health || {}"
            :key="String(key)"
            v-show="typeof val === 'object' && val !== null"
            class="comp-row"
          >
            <span class="comp-name">{{ key }}</span>
            <div class="bar-bg">
              <div
                class="bar-fill"
                :style="{
                  width: Math.max(0, Math.min(100, (val.health ?? 1) * 100)) + '%',
                  background: val.failed ? '#f43f5e' : (val.health ?? 1) < 0.6 ? '#f59e0b' : '#10b981',
                }"
              ></div>
            </div>
            <span class="comp-val">{{ ((val.health ?? 1) * 100).toFixed(0) }}%</span>
          </div>
        </div>
      </div>

      <div class="hud-card camera-card">
        <div class="hud-title"><span>观察视角</span></div>
        <div class="cam-grid">
          <button :class="{ active: store.cameraMode === 'GLOBAL' }" @click="setCamera('GLOBAL')">全局俯瞰</button>
          <button :class="{ active: store.cameraMode === 'FOLLOW_DEFENDER' }" @click="setCamera('FOLLOW_DEFENDER')">防御平台</button>
          <button :class="{ active: store.cameraMode === 'FOLLOW_UAV' }" @click="setCamera('FOLLOW_UAV')">锁定无人机</button>
          <button :class="{ active: store.cameraMode === 'FOLLOW_MISSILE' }" @click="setCamera('FOLLOW_MISSILE')">追踪导弹</button>
        </div>
      </div>
    </aside>

    <!-- Right Compact Event Log -->
    <aside class="hud-right">
      <div class="hud-card event-card">
        <div class="hud-title"><span>交战事件流</span></div>
        <div class="event-list">
          <div v-if="store.eventLog.length === 0" class="empty-hint">等待仿真事件...</div>
          <div v-for="(ev, idx) in store.eventLog" :key="idx" class="ev-row" :class="ev.category">
            <span class="ev-t">[{{ ev.sim_time_s.toFixed(2) }}s]</span>
            <span class="ev-msg">{{ ev.message }}</span>
          </div>
        </div>
      </div>
    </aside>

    <footer class="status-strip">{{ store.statusBanner }}</footer>
  </div>
</template>

<style scoped>
.stage-root {
  position: relative;
  width: 100%;
  height: 100%;
}
.cesium-container {
  position: absolute;
  inset: 0;
}
.top-bar {
  position: absolute;
  top: 10px;
  left: 10px;
  right: 10px;
  height: 46px;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 0 12px;
  background: var(--bg-panel);
  border: 1px solid var(--border);
  border-radius: 8px;
  backdrop-filter: blur(8px);
  z-index: 40;
}
.brand {
  display: flex;
  align-items: center;
  gap: 7px;
  font-weight: 700;
  font-size: 13px;
  white-space: nowrap;
  margin-right: 4px;
}
.dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: var(--accent);
  box-shadow: 0 0 10px var(--accent);
}
.sc-select {
  max-width: 260px;
}
.btn-group {
  display: flex;
  align-items: center;
  gap: 4px;
}
.grp-label {
  color: var(--text-muted);
  font-size: 11px;
  padding: 0 2px;
}
.spacer {
  flex: 1;
}
.pick-banner,
.replay-banner {
  position: absolute;
  top: 64px;
  left: 50%;
  transform: translateX(-50%);
  background: rgba(14, 165, 233, 0.9);
  color: #fff;
  padding: 6px 14px;
  border-radius: 6px;
  display: flex;
  align-items: center;
  gap: 10px;
  z-index: 45;
  font-weight: 600;
}
.replay-banner {
  background: rgba(168, 85, 247, 0.92);
}
.hud-left {
  position: absolute;
  top: 66px;
  left: 10px;
  width: 270px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  z-index: 30;
}
.hud-right {
  position: absolute;
  top: 66px;
  right: 10px;
  width: 280px;
  z-index: 30;
}
.hud-card {
  background: var(--bg-panel);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 10px;
  backdrop-filter: blur(8px);
}
.hud-title {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-weight: 600;
  font-size: 12px;
  margin-bottom: 8px;
  color: #bae6fd;
}
.ws-pill {
  font-size: 10px;
  padding: 1px 6px;
  border-radius: 99px;
  background: rgba(100, 116, 139, 0.4);
  color: #cbd5e1;
}
.ws-pill.on {
  background: rgba(16, 185, 129, 0.25);
  color: #34d399;
}
.kv-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}
.kv {
  background: rgba(15, 23, 42, 0.65);
  border-radius: 5px;
  padding: 5px 7px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.kv label {
  font-size: 10px;
  color: var(--text-muted);
}
.kv strong {
  font-size: 12px;
  color: #f8fafc;
}
.comp-list {
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.comp-row {
  display: grid;
  grid-template-columns: 100px 1fr 34px;
  align-items: center;
  gap: 6px;
  font-size: 11px;
}
.comp-name {
  color: #cbd5e1;
  overflow: hidden;
  text-overflow: ellipsis;
}
.bar-bg {
  height: 7px;
  background: rgba(30, 41, 59, 0.9);
  border-radius: 4px;
  overflow: hidden;
}
.bar-fill {
  height: 100%;
  transition: width 0.15s ease;
}
.comp-val {
  text-align: right;
  font-variant-numeric: tabular-nums;
}
.cam-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 5px;
}
.event-card {
  max-height: 290px;
  display: flex;
  flex-direction: column;
}
.event-list {
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 235px;
}
.ev-row {
  font-size: 11px;
  padding: 4px 6px;
  border-radius: 4px;
  background: rgba(15, 23, 42, 0.65);
  border-left: 3px solid #38bdf8;
  line-height: 1.35;
}
.ev-row.KILL, .ev-row.DETONATION { border-left-color: #f43f5e; }
.ev-row.LAUNCH, .ev-row.ENGAGE { border-left-color: #f59e0b; }
.ev-row.BDA_UPDATE, .ev-row.BDA_CEASEFIRE { border-left-color: #a855f7; }
.ev-t {
  color: #7dd3fc;
  margin-right: 4px;
  font-variant-numeric: tabular-nums;
}
.empty-hint {
  color: var(--text-muted);
  font-size: 11px;
  padding: 6px;
}
.status-strip {
  position: absolute;
  bottom: 8px;
  left: 10px;
  padding: 4px 10px;
  background: rgba(9, 17, 31, 0.78);
  border: 1px solid rgba(56, 189, 248, 0.2);
  border-radius: 5px;
  font-size: 11px;
  color: #cbd5e1;
  z-index: 25;
}
</style>
