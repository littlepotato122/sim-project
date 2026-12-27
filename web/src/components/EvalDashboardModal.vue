<script setup lang="ts">
import * as echarts from 'echarts'
import { nextTick, onBeforeUnmount, onMounted, ref } from 'vue'
import { api } from '../services/api'
import { useSimStore } from '../stores/simStore'

const emit = defineEmits<{
  (e: 'close'): void
  (e: 'replay-czml', czml: any[], title: string): void
}>()

const store = useSimStore()

const numTrials = ref(100)
const numThreads = ref(4)
const masterSeed = ref(2026)
const azimuthSpreadDeg = ref(35)
const altitudeSpreadM = ref(20)
const windMaxMps = ref(6)

const running = ref(false)
const progress = ref(0)
const summary = ref<any>(null)
const trials = ref<any[]>([])
const statusMsg = ref('点击“启动无头蒙特卡洛评估”直接采集数据（关闭三维渲染，纯 C++ 多线程高速计算）')

const barEl = ref<HTMLElement | null>(null)
const timeEl = ref<HTMLElement | null>(null)
const pieEl = ref<HTMLElement | null>(null)
const polarEl = ref<HTMLElement | null>(null)
const charts: echarts.ECharts[] = []

let pollTimer: number | null = null
let activeRunId = ''

function disposeCharts() {
  while (charts.length) charts.pop()?.dispose()
}

function renderCharts() {
  if (!summary.value) return
  disposeCharts()
  const s = summary.value

  if (barEl.value) {
    const c = echarts.init(barEl.value)
    c.setOption({
      backgroundColor: 'transparent',
      title: { text: '全链路杀伤链概率', textStyle: { color: '#bae6fd', fontSize: 12 } },
      tooltip: { trigger: 'axis', valueFormatter: (v: number) => `${(v * 100).toFixed(1)}%` },
      grid: { left: 42, right: 16, top: 36, bottom: 28 },
      xAxis: { type: 'category', data: ['发现Pd', '跟踪Ptrack', '交战Peng', '任务失效L2+', '硬摧毁L3'], axisLabel: { color: '#cbd5e1', fontSize: 10 } },
      yAxis: { type: 'value', max: 1, axisLabel: { color: '#94a3b8', formatter: (v: number) => `${Math.round(v * 100)}%` }, splitLine: { lineStyle: { color: '#1e293b' } } },
      series: [{ type: 'bar', data: [s.pd, s.p_track, s.p_engage, s.pk_mission, s.pk_hard], itemStyle: { color: '#38bdf8', borderRadius: [4, 4, 0, 0] } }],
    })
    charts.push(c)
  }

  if (timeEl.value) {
    const c = echarts.init(timeEl.value)
    c.setOption({
      backgroundColor: 'transparent',
      title: { text: '平均杀伤链耗时 (s)', textStyle: { color: '#bae6fd', fontSize: 12 } },
      tooltip: { trigger: 'axis' },
      grid: { left: 42, right: 16, top: 36, bottom: 28 },
      xAxis: { type: 'category', data: ['发现耗时', '首次交战', '毁伤生效'], axisLabel: { color: '#cbd5e1', fontSize: 10 } },
      yAxis: { type: 'value', axisLabel: { color: '#94a3b8' }, splitLine: { lineStyle: { color: '#1e293b' } } },
      series: [{
        type: 'bar',
        data: [
          Math.max(0, s.mean_detect_time_s || 0),
          Math.max(0, s.mean_engage_time_s || 0),
          Math.max(0, s.mean_kill_time_s || 0),
        ],
        itemStyle: { color: '#f59e0b', borderRadius: [4, 4, 0, 0] },
      }],
    })
    charts.push(c)
  }

  if (pieEl.value) {
    const c = echarts.init(pieEl.value)
    const compData = Object.entries(s.component_kills || {}).map(([name, value]) => ({ name, value }))
    c.setOption({
      backgroundColor: 'transparent',
      title: { text: '毁伤部件归因分布', textStyle: { color: '#bae6fd', fontSize: 12 } },
      tooltip: { trigger: 'item' },
      series: [{
        type: 'pie',
        radius: ['36%', '68%'],
        center: ['50%', '56%'],
        label: { color: '#e2e8f0', fontSize: 10 },
        data: compData.length ? compData : [{ name: '无击毁', value: 1 }],
      }],
    })
    charts.push(c)
  }

  if (polarEl.value) {
    const c = echarts.init(polarEl.value)
    const bins: any[] = s.azimuth_bins || []
    c.setOption({
      backgroundColor: 'transparent',
      title: { text: '来袭方位角拦截率', textStyle: { color: '#bae6fd', fontSize: 12 } },
      polar: { radius: '65%', center: ['50%', '56%'] },
      angleAxis: { type: 'category', data: bins.map((b) => b.sector), startAngle: 90, axisLabel: { color: '#94a3b8', fontSize: 9 } },
      radiusAxis: { max: 1, axisLabel: { show: false }, splitLine: { lineStyle: { color: '#1e293b' } } },
      tooltip: {},
      series: [{ type: 'bar', coordinateSystem: 'polar', data: bins.map((b) => Number((b.pk || 0).toFixed(2))), itemStyle: { color: '#10b981' } }],
    })
    charts.push(c)
  }
}

async function launchMc() {
  if (!store.activeScenarioConfig || running.value) return
  running.value = true
  progress.value = 0
  summary.value = null
  trials.value = []
  statusMsg.value = `正在执行 ${numTrials.value} 局 C++ 无头蒙特卡洛评估...`

  try {
    const res = await api.startMonteCarlo({
      scenario_id: store.selectedScenarioId,
      scenario_config: store.activeScenarioConfig,
      num_trials: numTrials.value,
      num_threads: numThreads.value,
      master_seed: masterSeed.value,
      perturbations: {
        azimuth_spread_deg: azimuthSpreadDeg.value,
        altitude_spread_m: altitudeSpreadM.value,
        wind_speed_max_mps: windMaxMps.value,
      },
      async: true,
    })
    activeRunId = res.run_id
    pollTimer = window.setInterval(async () => {
      const r = await api.getRun(activeRunId)
      progress.value = Math.round(((r.completed_trials || 0) / Math.max(1, r.total_trials)) * 100)
      if (r.status === 'COMPLETED') {
        if (pollTimer) clearInterval(pollTimer)
        pollTimer = null
        running.value = false
        summary.value = r.summary_metrics
        trials.value = await api.getRunTrials(activeRunId, 200, 0)
        statusMsg.value = `完成 ${r.total_trials} 局无头评估，耗时 ${Number(summary.value.elapsed_ms).toFixed(1)} ms，点击下方任意试验可一键三维复盘`
        await nextTick()
        renderCharts()
      }
    }, 180)
  } catch (e: any) {
    running.value = false
    statusMsg.value = `评估启动失败：${e.message}`
  }
}

async function replayTrial(t: any) {
  try {
    const czml = await api.getTrialCzml(activeRunId, t.trial_index)
    emit('replay-czml', czml, `批次 ${activeRunId.slice(-6)} 第 #${t.trial_index} 局 (${t.damage_level})`)
    emit('close')
  } catch (e: any) {
    statusMsg.value = `复盘加载失败：${e.message}`
  }
}

onMounted(async () => {
  // Preload most recent completed run if present
  try {
    const runs = await api.listRuns()
    const done = runs.find((r) => r.status === 'COMPLETED' && r.run_mode === 'MONTE_CARLO')
    if (done) {
      activeRunId = done.id
      summary.value = done.summary_metrics
      trials.value = await api.getRunTrials(done.id, 100, 0)
      statusMsg.value = `已加载最近批次 (${done.total_trials} 局)`
      await nextTick()
      renderCharts()
    }
  } catch {}
})

onBeforeUnmount(() => {
  if (pollTimer) clearInterval(pollTimer)
  disposeCharts()
})
</script>

<template>
  <div class="modal-backdrop" @click.self="emit('close')">
    <div class="modal-panel eval-modal">
      <div class="modal-header">
        <h2>快速无头蒙特卡洛效能评估与复盘</h2>
        <button @click="emit('close')">关闭</button>
      </div>

      <div class="eval-body">
        <div class="ctrl-bar">
          <label>试验次数 N <input type="number" min="10" max="2000" v-model.number="numTrials" /></label>
          <label>线程数 <input type="number" min="1" max="8" v-model.number="numThreads" /></label>
          <label>随机种子 <input type="number" v-model.number="masterSeed" /></label>
          <label>方位角扰动(±°) <input type="number" v-model.number="azimuthSpreadDeg" /></label>
          <label>高度扰动(±m) <input type="number" v-model.number="altitudeSpreadM" /></label>
          <label>最大风速(m/s) <input type="number" v-model.number="windMaxMps" /></label>
          <button class="primary" :disabled="running" @click="launchMc">
            {{ running ? `计算中 ${progress}%` : '启动无头蒙特卡洛评估' }}
          </button>
        </div>

        <div class="progress-wrap">
          <div class="progress-bar" :style="{ width: (running ? progress : summary ? 100 : 0) + '%' }"></div>
        </div>
        <div class="status-line">{{ statusMsg }}</div>

        <div v-if="summary" class="kpi-strip">
          <div class="kpi"><label>发现率 Pd</label><strong>{{ (summary.pd * 100).toFixed(1) }}%</strong></div>
          <div class="kpi"><label>跟踪率 Ptrack</label><strong>{{ (summary.p_track * 100).toFixed(1) }}%</strong></div>
          <div class="kpi"><label>任务失效率 L2+</label><strong>{{ (summary.pk_mission * 100).toFixed(1) }}%</strong></div>
          <div class="kpi"><label>硬摧毁率 L3</label><strong>{{ (summary.pk_hard * 100).toFixed(1) }}%</strong></div>
          <div class="kpi"><label>平均脱靶量</label><strong>{{ summary.mean_miss_distance_m >= 0 ? summary.mean_miss_distance_m.toFixed(2) + ' m' : '--' }}</strong></div>
          <div class="kpi"><label>计算耗时</label><strong>{{ Number(summary.elapsed_ms).toFixed(0) }} ms</strong></div>
        </div>

        <div class="charts-grid">
          <div ref="barEl" class="chart-box"></div>
          <div ref="timeEl" class="chart-box"></div>
          <div ref="pieEl" class="chart-box"></div>
          <div ref="polarEl" class="chart-box"></div>
        </div>

        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>#</th><th>种子</th><th>来袭方位</th><th>发现距离</th><th>毁伤等级</th><th>失效部件</th><th>脱靶量</th><th>操作</th>
              </tr>
            </thead>
            <tbody>
              <tr v-for="t in trials.slice(0, 60)" :key="t.trial_index">
                <td>{{ t.trial_index }}</td>
                <td>{{ String(t.trial_seed).slice(-6) }}</td>
                <td>{{ Number(t.attack_azimuth_deg).toFixed(1) }}°</td>
                <td>{{ t.detect_range_m >= 0 ? Number(t.detect_range_m).toFixed(0) + ' m' : '--' }}</td>
                <td><span class="badge" :class="t.damage_level">{{ t.damage_level }}</span></td>
                <td>{{ t.killed_component || '--' }}</td>
                <td>{{ t.miss_distance_m >= 0 ? Number(t.miss_distance_m).toFixed(2) + ' m' : '--' }}</td>
                <td><button @click="replayTrial(t)">一键三维复盘</button></td>
              </tr>
            </tbody>
          </table>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.eval-modal {
  width: 1080px;
  max-width: 96vw;
  height: 760px;
  max-height: 92vh;
}
.eval-body {
  padding: 12px 14px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  overflow-y: auto;
  flex: 1;
}
.ctrl-bar {
  display: grid;
  grid-template-columns: repeat(6, 1fr) auto;
  gap: 8px;
  align-items: end;
}
.ctrl-bar label { display: flex; flex-direction: column; gap: 3px; font-size: 11px; color: var(--text-muted); }
.progress-wrap { height: 6px; background: #1e293b; border-radius: 3px; overflow: hidden; }
.progress-bar { height: 100%; background: linear-gradient(90deg, #0ea5e9, #10b981); transition: width 0.15s ease; }
.status-line { font-size: 11px; color: #7dd3fc; }
.kpi-strip { display: grid; grid-template-columns: repeat(6, 1fr); gap: 8px; }
.kpi { background: rgba(15, 28, 49, 0.85); border: 1px solid var(--border); border-radius: 6px; padding: 7px 10px; }
.kpi label { font-size: 10px; color: var(--text-muted); display: block; }
.kpi strong { font-size: 15px; color: #f8fafc; }
.charts-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
.chart-box { height: 210px; background: rgba(15, 28, 49, 0.72); border: 1px solid var(--border); border-radius: 6px; }
.table-wrap { flex: 1; min-height: 160px; overflow-y: auto; border: 1px solid var(--border); border-radius: 6px; }
table { width: 100%; border-collapse: collapse; font-size: 11px; }
th, td { padding: 6px 8px; text-align: left; border-bottom: 1px solid rgba(51, 65, 85, 0.6); }
th { background: rgba(15, 28, 49, 0.95); position: sticky; top: 0; color: #bae6fd; }
</style>
