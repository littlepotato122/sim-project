<script setup lang="ts">
import { ref } from 'vue'
import CesiumStage from './components/CesiumStage.vue'
import ModelEditorModal from './components/ModelEditorModal.vue'
import ScenarioEditorDrawer from './components/ScenarioEditorDrawer.vue'
import EvalDashboardModal from './components/EvalDashboardModal.vue'

const stageRef = ref<InstanceType<typeof CesiumStage> | null>(null)
const showModelEditor = ref(false)
const showScenarioEditor = ref(false)
const showEvalDashboard = ref(false)

async function handleApplyScenario() {
  await stageRef.value?.initSession(false)
}

async function handleReplayCzml(czml: any[], title: string) {
  await stageRef.value?.loadCzmlReplay(czml, title)
}
</script>

<template>
  <CesiumStage
    ref="stageRef"
    @open-model-editor="showModelEditor = true"
    @open-scenario-editor="showScenarioEditor = true"
    @open-eval-dashboard="showEvalDashboard = true"
  />
  <ModelEditorModal v-if="showModelEditor" @close="showModelEditor = false" />
  <ScenarioEditorDrawer
    v-if="showScenarioEditor"
    @close="showScenarioEditor = false"
    @apply-and-run="handleApplyScenario"
  />
  <EvalDashboardModal
    v-if="showEvalDashboard"
    @close="showEvalDashboard = false"
    @replay-czml="handleReplayCzml"
  />
</template>
