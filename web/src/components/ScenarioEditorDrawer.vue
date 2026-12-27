<script setup lang="ts">
import { computed, ref } from 'vue'
import { api } from '../services/api'
import { useSimStore } from '../stores/simStore'

const emit = defineEmits<{
  (e: 'close'): void
  (e: 'apply-and-run'): void
}>()

const store = useSimStore()
const newName = ref('')
const feedback = ref('')

const cfg = computed(() => store.activeScenarioConfig)
const defender = computed(() => cfg.value?.defenders?.[0])
const targets = computed(() => cfg.value?.targets || [])
const weaponModels = computed(() => store.catalog.filter((c) => c.category === 'weapon'))
const sensorModels = computed(() => store.catalog.filter((c) => c.category === 'sensor'))
const uavModels = computed(() => store.catalog.filter((c) => c.category === 'uav'))

function toggleWeapon(wid: string) {
  if (!defender.value) return
  const list: string[] = defender.value.weapons || []
  const idx = list.indexOf(wid)
  if (idx >= 0) list.splice(idx, 1)
  else list.push(wid)
  defender.value.weapons = [...list]
}

function toggleSensor(sid: string) {
  if (!defender.value) return
  const list: string[] = defender.value.sensors || []
  const idx = list.indexOf(sid)
  if (idx >= 0) list.splice(idx, 1)
  else list.push(sid)
  defender.value.sensors = [...list]
}

function addTarget() {
  if (!cfg.value) return
  const idx = (cfg.value.targets?.length || 0) + 1
  cfg.value.targets.push({
    name: `红方无人机-0${idx}`,
    model_id: 'uav_quad_small',
    speed_mps: 16.0,
    waypoints_agl: true,
    waypoints_enu: [
      [480 - idx * 40, 260 + idx * 30, 50],
      [0, 0, 25],
    ],
  })
}

function removeTarget(idx: number) {
  if (!cfg.value || cfg.value.targets.length <= 1) return
  cfg.value.targets.splice(idx, 1)
}

function pickOnMap(mode: 'DEFENDER_POS' | 'UAV_WP') {
  store.mapPickMode = mode
  emit('close')
}

async function saveAsNewScenario() {
  if (!cfg.value) return
  const title = newName.value.trim() || `${cfg.value.name} (自定义)`
  try {
    const saved = await api.createScenario({
      name: title,
      scene_type: cfg.value.map_id === 'urban_campus' ? 'urban' : 'mountain',
      description: '用户在想定编辑器中微调保存',
      config: { ...cfg.value, name: title },
    })
    await store.refreshScenarios()
    store.selectedScenarioId = saved.id
    feedback.value = `已保存新想定：${saved.name}`
    newName.value = ''
  } catch (e: any) {
    feedback.value = `保存失败：${e.message}`
  }
}

function applyRun() {
  emit('apply-and-run')
  emit('close')
}
</script>

<template>
  <div class="drawer-backdrop" @click.self="emit('close')">
    <div v-if="cfg && defender" class="drawer-panel">
      <div class="modal-header">
        <h2>想定参数编辑器（多目标 + ROE 规则）</h2>
        <button @click="emit('close')">关闭</button>
      </div>

      <div class="drawer-body">
        <section class="sec">
          <h3>1. 地图与环境参数</h3>
          <div class="grid2">
            <label>微场景地图
              <select v-model="cfg.map_id">
                <option v-for="m in store.maps" :key="m.id" :value="m.id">{{ m.name }}</option>
              </select>
            </label>
            <label>最大时长 (s) <input type="number" v-model.number="cfg.max_duration_s" /></label>
            <label>能见度 (km) <input type="number" step="0.5" v-model.number="cfg.environment.visibility_km" /></label>
            <label>昼夜光照
              <select v-model="cfg.environment.is_daytime">
                <option :value="true">白天</option>
                <option :value="false">夜间</option>
              </select>
            </label>
            <label>东向风速 (m/s) <input type="number" step="0.5" v-model.number="cfg.environment.wind_enu_mps[0]" /></label>
            <label>北向风速 (m/s) <input type="number" step="0.5" v-model.number="cfg.environment.wind_enu_mps[1]" /></label>
          </div>
        </section>

        <section class="sec">
          <div class="sec-head">
            <h3>2. 防御节点与装备配置</h3>
            <button @click="pickOnMap('DEFENDER_POS')">地图选点定位阵地</button>
          </div>
          <label>节点名称 <input v-model="defender.name" /></label>
          <div class="sub-label">挂载传感器：</div>
          <div class="chip-group">
            <button
              v-for="s in sensorModels"
              :key="s.id"
              :class="{ active: (defender.sensors || []).includes(s.id) }"
              @click="toggleSensor(s.id)"
            >
              {{ s.name }}
            </button>
          </div>
          <div class="sub-label">挂载反无武器（从数据库模型库实时读取）：</div>
          <div class="chip-group">
            <button
              v-for="w in weaponModels"
              :key="w.id"
              :class="{ active: (defender.weapons || []).includes(w.id) }"
              @click="toggleWeapon(w.id)"
            >
              {{ w.name }}
            </button>
          </div>
        </section>

        <section class="sec">
          <h3>3. 交战规则 (ROE) 与传感器观测停火 (BDA)</h3>
          <div class="grid2">
            <label class="inline-chk">
              <input type="checkbox" v-model="defender.roe.use_observed_bda" />
              依据传感器观测判毁停火
            </label>
            <label class="inline-chk">
              <input type="checkbox" v-model="defender.roe.hold_fire" />
              暂禁开火 (Hold Fire)
            </label>
            <label>单目标最大连发 <input type="number" v-model.number="defender.roe.max_salvo_per_target" /></label>
            <label>失联确认停火超时 (s) <input type="number" step="0.2" v-model.number="defender.roe.bda_loss_confirm_s" /></label>
          </div>
        </section>

        <section class="sec">
          <div class="sec-head">
            <h3>4. 来袭无人机目标（支持多目标 1:N）</h3>
            <div class="btn-row">
              <button @click="pickOnMap('UAV_WP')">地图选起点</button>
              <button @click="addTarget">+ 添加目标</button>
            </div>
          </div>
          <div v-for="(tgt, idx) in targets" :key="idx" class="tgt-box">
            <div class="tgt-head">
              <input v-model="tgt.name" />
              <select v-model="tgt.model_id">
                <option v-for="u in uavModels" :key="u.id" :value="u.id">{{ u.name }}</option>
              </select>
              <button class="danger" @click="removeTarget(Number(idx))" :disabled="targets.length <= 1">移除</button>
            </div>
            <div class="grid2">
              <label>突防速度 (m/s) <input type="number" v-model.number="tgt.speed_mps" /></label>
              <label>起点 AGL 高度 (m) <input type="number" v-model.number="tgt.waypoints_enu[0][2]" /></label>
            </div>
          </div>
        </section>

        <section class="sec">
          <h3>5. 另存为新想定模板</h3>
          <div class="save-row">
            <input v-model="newName" placeholder="输入新想定名称..." />
            <button @click="saveAsNewScenario">另存为新想定</button>
          </div>
          <div v-if="feedback" class="fb">{{ feedback }}</div>
        </section>
      </div>

      <div class="drawer-foot">
        <button @click="emit('close')">取消</button>
        <button class="primary" @click="applyRun">应用并加载推演</button>
      </div>
    </div>
  </div>
</template>

<style scoped>
.drawer-backdrop {
  position: fixed;
  inset: 0;
  background: rgba(2, 6, 23, 0.55);
  z-index: 180;
  display: flex;
  justify-content: flex-end;
}
.drawer-panel {
  width: 470px;
  max-width: 95vw;
  height: 100%;
  background: #0d192d;
  border-left: 1px solid var(--border-strong);
  display: flex;
  flex-direction: column;
}
.drawer-body {
  flex: 1;
  overflow-y: auto;
  padding: 12px;
  display: flex;
  flex-direction: column;
  gap: 12px;
}
.sec {
  background: rgba(15, 28, 49, 0.72);
  border: 1px solid var(--border);
  border-radius: 7px;
  padding: 10px;
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.sec h3 { font-size: 13px; color: #bae6fd; }
.sec-head { display: flex; justify-content: space-between; align-items: center; }
.btn-row { display: flex; gap: 5px; }
.grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 7px; }
label { display: flex; flex-direction: column; gap: 3px; font-size: 11px; color: var(--text-muted); }
.inline-chk { flex-direction: row; align-items: center; gap: 6px; color: var(--text-main); }
.sub-label { font-size: 11px; color: var(--text-muted); margin-top: 2px; }
.chip-group { display: flex; flex-wrap: wrap; gap: 5px; }
.tgt-box {
  background: rgba(9, 17, 31, 0.7);
  border: 1px solid rgba(244, 63, 94, 0.3);
  border-radius: 6px;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.tgt-head { display: flex; gap: 5px; }
.tgt-head input { flex: 1; }
.save-row { display: flex; gap: 6px; }
.save-row input { flex: 1; }
.fb { font-size: 11px; color: #34d399; }
.drawer-foot {
  border-top: 1px solid var(--border);
  padding: 10px 14px;
  display: flex;
  justify-content: flex-end;
  gap: 8px;
}
</style>
