<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import { api, type CatalogItem } from '../services/api'
import { useSimStore } from '../stores/simStore'

const emit = defineEmits<{ (e: 'close'): void }>()
const store = useSimStore()

const category = ref<'uav' | 'sensor' | 'weapon' | 'platform'>('weapon')
const selectedId = ref('')
const editTab = ref<'form' | 'json'>('form')
const draft = ref<CatalogItem | null>(null)
const rawJson = ref('')
const feedback = ref('')
const fileInput = ref<HTMLInputElement | null>(null)

const modelTypeChoices: Record<string, string[]> = {
  uav: ['uav_multirotor'],
  sensor: ['radar_eq', 'eoir_tracker'],
  weapon: ['micro_missile', 'laser_hel', 'rf_jammer'],
  platform: ['static_platform', 'ground_route', 'maritime_vessel'],
}

const filteredItems = computed(() =>
  store.catalog.filter((c) => c.category === category.value)
)

watch(
  [filteredItems, category],
  () => {
    if (!filteredItems.value.some((i) => i.id === selectedId.value)) {
      if (filteredItems.value.length > 0) selectItem(filteredItems.value[0])
      else draft.value = null
    }
  },
  { immediate: true }
)

function selectItem(item: CatalogItem) {
  selectedId.value = item.id
  draft.value = JSON.parse(JSON.stringify(item))
  if (!draft.value!.mesh_axis_fix) {
    draft.value!.mesh_axis_fix = { heading_offset_deg: 0, pitch_offset_deg: 0, roll_offset_deg: 0, scale: 2.0, min_pixel_size: 48 }
  }
  rawJson.value = JSON.stringify(draft.value!.params, null, 2)
  feedback.value = ''
}

function createNew() {
  const newId = `custom_${category.value}_${Date.now().toString().slice(-4)}`
  draft.value = {
    id: newId,
    category: category.value,
    model_type: modelTypeChoices[category.value][0],
    name: `新建${category.value}模型`,
    is_builtin: false,
    glb_asset: store.glbAssets[0]?.filename || '',
    mesh_axis_fix: { heading_offset_deg: 0, pitch_offset_deg: 0, roll_offset_deg: 0, scale: 2.5, min_pixel_size: 48 },
    params: {},
  }
  selectedId.value = newId
  rawJson.value = '{}'
  feedback.value = '已创建草稿，请修改参数后点击“保存模型”'
}

async function cloneSelected() {
  if (!draft.value) return
  try {
    const newId = `${draft.value.id}_copy_${Date.now().toString().slice(-3)}`
    const cloned = await api.cloneCatalog(draft.value.id, newId, `${draft.value.name} (副本)`)
    await store.refreshCatalogAndAssets()
    selectItem(cloned)
    feedback.value = `已克隆为新模型：${cloned.id}`
  } catch (e: any) {
    feedback.value = `克隆失败：${e.message}`
  }
}

async function saveDraft() {
  if (!draft.value) return
  try {
    if (editTab.value === 'json') {
      draft.value.params = JSON.parse(rawJson.value)
    } else {
      rawJson.value = JSON.stringify(draft.value.params, null, 2)
    }
    const exists = store.catalog.some((c) => c.id === draft.value!.id)
    const saved = exists
      ? await api.updateCatalog(draft.value.id, draft.value)
      : await api.createCatalog(draft.value)
    await store.refreshCatalogAndAssets()
    selectItem(saved)
    feedback.value = `已保存到数据库：${saved.name}（想定编辑与无前端 API 即时生效）`
  } catch (e: any) {
    feedback.value = `保存失败：${e.message}`
  }
}

async function deleteSelected() {
  if (!draft.value || draft.value.is_builtin) return
  try {
    await api.deleteCatalog(draft.value.id)
    await store.refreshCatalogAndAssets()
    selectedId.value = ''
    feedback.value = '已删除自定义模型'
  } catch (e: any) {
    feedback.value = `删除失败：${e.message}`
  }
}

async function handleUploadGlb(ev: Event) {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  if (!file) return
  try {
    const buf = await file.arrayBuffer()
    const saved = await api.uploadGlbAsset(file.name, buf)
    await store.refreshCatalogAndAssets()
    if (draft.value) draft.value.glb_asset = saved.filename
    feedback.value = `已上传 .glb 模型：${saved.filename}`
  } catch (e: any) {
    feedback.value = `上传失败：${e.message}`
  } finally {
    input.value = ''
  }
}

function setParamNumber(key: string, val: string) {
  if (!draft.value) return
  const num = Number(val)
  if (!Number.isNaN(num)) {
    draft.value.params[key] = num
    rawJson.value = JSON.stringify(draft.value.params, null, 2)
  }
}
</script>

<template>
  <div class="modal-backdrop" @click.self="emit('close')">
    <div class="modal-panel model-modal">
      <div class="modal-header">
        <h2>模型库管理与编辑窗口（已挂载外部 .glb 库：{{ store.modelLibDir }}）</h2>
        <button @click="emit('close')">关闭</button>
      </div>

      <div class="modal-body">
        <div class="left-col">
          <div class="cat-tabs">
            <button :class="{ active: category === 'weapon' }" @click="category = 'weapon'">武器</button>
            <button :class="{ active: category === 'sensor' }" @click="category = 'sensor'">传感器</button>
            <button :class="{ active: category === 'uav' }" @click="category = 'uav'">无人机</button>
            <button :class="{ active: category === 'platform' }" @click="category = 'platform'">平台</button>
          </div>
          <div class="item-list">
            <div
              v-for="item in filteredItems"
              :key="item.id"
              class="item-row"
              :class="{ selected: item.id === selectedId }"
              @click="selectItem(item)"
            >
              <div class="item-name">{{ item.name }}</div>
              <div class="item-sub">{{ item.id }} · {{ item.model_type }}</div>
            </div>
          </div>
          <button class="primary full-btn" @click="createNew">+ 新建模型</button>
        </div>

        <div v-if="draft" class="right-col">
          <div class="form-grid">
            <label>模型 ID <input v-model="draft.id" :disabled="draft.is_builtin" /></label>
            <label>显示名称 <input v-model="draft.name" /></label>
            <label>底层插件类型
              <select v-model="draft.model_type">
                <option v-for="t in modelTypeChoices[draft.category]" :key="t" :value="t">{{ t }}</option>
              </select>
            </label>
            <label>绑定 .glb 资产
              <div class="glb-row">
                <select v-model="draft.glb_asset">
                  <option value="">（无模型）</option>
                  <option v-for="g in store.glbAssets" :key="g.filename" :value="g.filename">
                    {{ g.filename }} ({{ (g.size_bytes / 1024).toFixed(1) }} KB)
                  </option>
                </select>
                <button @click="fileInput?.click()">上传</button>
                <input ref="fileInput" type="file" accept=".glb" style="display: none" @change="handleUploadGlb" />
              </div>
            </label>
          </div>

          <div class="axis-box">
            <div class="sub-title">.glb 三维姿态校准（仅作用于 Cesium 渲染层，不污染物理系）</div>
            <div class="axis-grid">
              <label>航向偏置(°) <input type="number" v-model.number="draft.mesh_axis_fix.heading_offset_deg" /></label>
              <label>俯仰偏置(°) <input type="number" v-model.number="draft.mesh_axis_fix.pitch_offset_deg" /></label>
              <label>横滚偏置(°) <input type="number" v-model.number="draft.mesh_axis_fix.roll_offset_deg" /></label>
              <label>缩放倍率 <input type="number" step="0.2" v-model.number="draft.mesh_axis_fix.scale" /></label>
              <label>最小像素 <input type="number" v-model.number="draft.mesh_axis_fix.min_pixel_size" /></label>
            </div>
          </div>

          <div class="tab-bar">
            <button :class="{ active: editTab === 'form' }" @click="editTab = 'form'">物理参数表单</button>
            <button :class="{ active: editTab === 'json' }" @click="editTab = 'json'">高级 JSON</button>
          </div>

          <div v-if="editTab === 'form'" class="params-grid">
            <label v-for="(val, key) in draft.params" :key="String(key)">
              {{ key }}
              <input
                v-if="typeof val === 'number'"
                type="number"
                step="any"
                :value="val"
                @input="setParamNumber(String(key), ($event.target as HTMLInputElement).value)"
              />
              <input
                v-else-if="typeof val === 'string'"
                type="text"
                v-model="draft.params[String(key)]"
              />
              <input
                v-else-if="typeof val === 'boolean'"
                type="checkbox"
                v-model="draft.params[String(key)]"
              />
            </label>
          </div>
          <textarea v-else v-model="rawJson" class="json-editor"></textarea>

          <div class="action-bar">
            <span class="fb">{{ feedback }}</span>
            <div class="btn-group">
              <button @click="cloneSelected">克隆派生</button>
              <button class="danger" :disabled="draft.is_builtin" @click="deleteSelected">删除</button>
              <button class="primary" @click="saveDraft">保存模型</button>
            </div>
          </div>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.model-modal {
  width: 960px;
  max-width: 94vw;
  height: 660px;
  max-height: 90vh;
}
.modal-body {
  display: grid;
  grid-template-columns: 270px 1fr;
  flex: 1;
  overflow: hidden;
}
.left-col {
  border-right: 1px solid var(--border);
  padding: 12px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  overflow: hidden;
}
.cat-tabs {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 4px;
}
.item-list {
  flex: 1;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.item-row {
  padding: 8px;
  border-radius: 6px;
  background: rgba(15, 28, 49, 0.75);
  border: 1px solid transparent;
  cursor: pointer;
}
.item-row.selected {
  border-color: var(--accent);
  background: rgba(14, 165, 233, 0.2);
}
.item-name { font-weight: 600; font-size: 12px; }
.item-sub { font-size: 10px; color: var(--text-muted); margin-top: 2px; }
.full-btn { width: 100%; }
.right-col {
  padding: 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
  overflow-y: auto;
}
.form-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}
.form-grid label, .axis-grid label, .params-grid label {
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-size: 11px;
  color: var(--text-muted);
}
.glb-row {
  display: flex;
  gap: 6px;
}
.glb-row select { flex: 1; }
.axis-box {
  background: rgba(15, 28, 49, 0.65);
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 8px 10px;
}
.sub-title { font-size: 11px; color: #7dd3fc; margin-bottom: 6px; font-weight: 600; }
.axis-grid {
  display: grid;
  grid-template-columns: repeat(5, 1fr);
  gap: 6px;
}
.tab-bar { display: flex; gap: 6px; }
.params-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 8px;
  flex: 1;
  overflow-y: auto;
  align-content: start;
}
.json-editor {
  flex: 1;
  min-height: 180px;
  font-family: ui-monospace, SFMono-Regular, monospace;
  font-size: 12px;
}
.action-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  border-top: 1px solid var(--border);
  padding-top: 10px;
}
.fb { font-size: 11px; color: #34d399; }
.btn-group { display: flex; gap: 6px; }
</style>
