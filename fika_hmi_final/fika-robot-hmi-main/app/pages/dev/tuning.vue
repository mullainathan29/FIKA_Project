<script setup lang="ts">
definePageMeta({ layout: 'dev' })

import { ROBOT_IDS, type RobotId } from '~/types'

const system = useSystemStore()
const draft = ref(structuredClone(system.params))
const saved = ref(false)
const isBusy = computed(() => system.anyBusy)

watch(
  () => system.params,
  (p) => {
    draft.value = structuredClone(p)
  },
  { deep: true }
)

function save() {
  if (isBusy.value) return
  system.updateParams(draft.value)
  saved.value = true
  setTimeout(() => {
    saved.value = false
  }, 2000)
}

function reset() {
  if (isBusy.value) return
  system.resetParams()
  draft.value = structuredClone(system.params)
}

const robotLabels: Record<RobotId, string> = {
  robotA: 'UR10e (Kettle & Pouring)',
  robotB: 'UR10 (Cup Handling & Serving)'
}
</script>

<template>
  <div class="flex flex-col gap-6">
    <div class="flex flex-wrap items-center justify-between gap-3">
      <div>
        <h1 class="text-2xl font-bold text-slate-100">Motion & Sequence Parameters</h1>
        <p class="text-sm text-slate-400">
          Persisted to <code class="text-slate-300">params.yaml</code>. Collision checking and execution verification cannot be disabled.
        </p>
      </div>
      <div class="flex items-center gap-2">
        <span v-if="saved" class="text-sm font-medium text-emerald-400">Saved to backend</span>
        <button
          type="button"
          :disabled="isBusy"
          class="rounded-xl border border-slate-700 bg-slate-800 px-4 py-2 text-sm font-medium text-slate-200 hover:bg-slate-700 disabled:opacity-40"
          @click="reset"
        >
          Reset Defaults
        </button>
        <button
          type="button"
          :disabled="isBusy"
          class="rounded-xl bg-accent-500 px-5 py-2 text-sm font-semibold text-white hover:bg-accent-600 disabled:opacity-40"
          @click="save"
        >
          Save & Apply
        </button>
      </div>
    </div>

    <div class="grid gap-6 lg:grid-cols-2">
      <section v-for="rid in ROBOT_IDS" :key="rid" class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <h2 class="mb-4 text-base font-semibold text-slate-100">{{ robotLabels[rid] }}</h2>
        <div class="flex flex-col gap-4">
          <label class="flex flex-col gap-1 text-sm">
            <span class="flex justify-between text-slate-300">
              <span>Speed Scaling (10–100%)</span>
              <span class="font-semibold text-amber-300">{{ draft.robots[rid].speedPct }}%</span>
            </span>
            <input v-model.number="draft.robots[rid].speedPct" type="range" min="10" max="100" step="5" />
          </label>
          <label class="flex flex-col gap-1 text-sm">
            <span class="flex justify-between text-slate-300">
              <span>Acceleration Scaling (10–100%)</span>
              <span class="font-semibold text-amber-300">{{ draft.robots[rid].accelerationPct }}%</span>
            </span>
            <input v-model.number="draft.robots[rid].accelerationPct" type="range" min="10" max="100" step="5" />
          </label>
        </div>
      </section>
    </div>

    <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
      <h2 class="mb-4 text-base font-semibold text-slate-100">Pouring & Simulation Timing</h2>
      <div class="grid gap-4 sm:grid-cols-2">
        <label class="flex flex-col gap-1 text-sm">
          <span class="flex justify-between text-slate-300">
            <span>Pour Hold Duration (s)</span>
            <span class="font-semibold text-amber-300">{{ draft.sequence.pourCoffeeDurationS }} s</span>
          </span>
          <input v-model.number="draft.sequence.pourCoffeeDurationS" type="range" min="2" max="15" step="0.5" />
        </label>
        <label class="flex flex-col gap-1 text-sm">
          <span class="flex justify-between text-slate-300">
            <span>Simulation Speed Multiplier</span>
            <span class="font-semibold text-amber-300">{{ draft.simulation.speedMultiplier }}x</span>
          </span>
          <input v-model.number="draft.simulation.speedMultiplier" type="range" min="0.5" max="4" step="0.5" />
        </label>
      </div>
    </section>
  </div>
</template>
