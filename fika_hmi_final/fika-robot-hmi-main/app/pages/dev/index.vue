<script setup lang="ts">
definePageMeta({ layout: 'dev' })

import { COMMANDS, ROBOT_IDS, type Command, type RobotId } from '~/types'

const system = useSystemStore()
const order = useOrderStore()
const config = useRuntimeConfig()

const selectedRobot = ref<RobotId>('robotA')
const calibWeightG = ref(500)
const showRawCamera = ref(false)

const t = computed(() => system.telemetry)
const isBusy = computed(() => system.anyBusy)

const cameraBaseHost = computed(() => {
  if (typeof window !== 'undefined') {
    const proto = window.location.protocol === 'https:' ? 'https:' : 'http:'
    return `${proto}//${window.location.hostname}:8766`
  }
  return 'http://localhost:8766'
})

const cameraSrc = computed(() =>
  showRawCamera.value ? `${cameraBaseHost.value}/camera_raw.mjpg` : `${cameraBaseHost.value}/camera.mjpg`
)

const deviceEntries = computed(() => {
  const devs = t.value?.devices || {}
  return Object.entries(devs)
})

const profileEntries = computed(() => {
  const profs = t.value?.available_profiles || {}
  return Object.entries(profs)
})

function statusBadgeClass(status: string) {
  const s = status.toLowerCase()
  if (s.includes('ready') || s.includes('connected') || s.includes('active')) return 'bg-emerald-500/15 text-emerald-300 border-emerald-500/30'
  if (s.includes('busy')) return 'bg-amber-500/15 text-amber-300 border-amber-500/30'
  if (s.includes('fault') || s.includes('disconnect') || s.includes('error')) return 'bg-red-500/15 text-red-300 border-red-500/30'
  return 'bg-sky-500/15 text-sky-300 border-sky-500/30'
}

function toggleLargeCoffee() {
  system.setOrderConfig({ enableLargeCoffee180ml: !system.enableLargeCoffee180ml })
}

function toggleAcceptingOrders() {
  system.setOrderConfig({ acceptingOrders: !system.acceptingOrders })
}

function selectProfile(name: string) {
  if (isBusy.value) return
  system.setTrajectoryProfile(name)
}

function sendManual(cmd: Command) {
  if (isBusy.value) return
  system.sendCommand(selectedRobot.value, cmd)
}

function confirmCalibrate() {
  if (isBusy.value) return
  if (window.confirm(`Send ESP32 scale calibration with known weight ${calibWeightG.value} g?`)) {
    system.calibrateScale(calibWeightG.value)
  }
}

function confirmTare() {
  if (isBusy.value) return
  if (window.confirm('Tare ESP32 scale to 0.0 g now?')) {
    system.tareScale()
  }
}
</script>

<template>
  <div class="flex flex-col gap-6">
    <!-- Header + Last Command Ack -->
    <div class="flex flex-wrap items-center justify-between gap-3">
      <div>
        <h1 class="text-2xl font-bold text-slate-100">FIKA Admin & Commissioning Dashboard</h1>
        <p class="text-sm text-slate-400">
          Mode:
          <span class="font-semibold text-slate-200">{{ t?.execution_mode === 'physical' ? 'PHYSICAL HARDWARE' : 'SIMULATION' }}</span>
          · Profile:
          <span class="font-semibold text-amber-300">{{ t?.trajectory_profile || 'balanced' }}</span>
          · Phase:
          <span class="font-semibold text-slate-200">{{ t?.current_phase || 'Idle' }}</span>
        </p>
      </div>
      <div v-if="system.lastAck" class="rounded-lg border px-3 py-1.5 text-xs" :class="system.lastAck.ok ? 'border-emerald-500/30 bg-emerald-500/10 text-emerald-300' : 'border-amber-500/30 bg-amber-500/10 text-amber-300'">
        [{{ system.lastAck.command }}] {{ system.lastAck.message }}
      </div>
    </div>

    <!-- A. System & Device Status -->
    <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
      <h2 class="mb-3 text-sm font-semibold uppercase tracking-wider text-slate-400">System & Device Readiness</h2>
      <div class="grid gap-3 sm:grid-cols-2 lg:grid-cols-4">
        <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-3">
          <div class="text-xs text-slate-400">WebSocket / HMI</div>
          <div class="mt-1 flex items-center justify-between">
            <span class="font-semibold text-slate-100">{{ system.connected ? 'Connected' : 'Disconnected' }}</span>
            <span class="rounded border px-2 py-0.5 text-xs" :class="system.connected ? 'border-emerald-500/30 bg-emerald-500/15 text-emerald-300' : 'border-red-500/30 bg-red-500/15 text-red-300'">
              {{ system.connected ? 'LIVE' : 'OFFLINE' }}
            </span>
          </div>
        </div>
        <div v-for="[key, dev] in deviceEntries" :key="key" class="rounded-xl border border-slate-800 bg-slate-950/60 p-3">
          <div class="text-xs uppercase text-slate-400">{{ key.replaceAll('_', ' ') }}</div>
          <div class="mt-1 flex items-center justify-between gap-2">
            <span class="truncate text-sm font-medium text-slate-100">{{ dev.detail }}</span>
            <span class="shrink-0 rounded border px-2 py-0.5 text-xs uppercase" :class="statusBadgeClass(dev.status)">
              {{ dev.status }}
            </span>
          </div>
        </div>
      </div>
    </section>

    <!-- B. Order Configuration & C. Trajectory Profiles -->
    <div class="grid gap-6 lg:grid-cols-2">
      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <h2 class="mb-3 text-sm font-semibold uppercase tracking-wider text-slate-400">Order Configuration</h2>
        <div class="flex flex-col gap-3">
          <div class="flex items-center justify-between rounded-xl border border-slate-800 bg-slate-950/60 p-3">
            <div>
              <div class="font-medium text-slate-100">Enable Large Coffee – 180 ml</div>
              <div class="text-xs text-slate-400">Hidden on customer HMI and rejected by backend when disabled.</div>
            </div>
            <button
              type="button"
              class="rounded-lg px-4 py-2 text-sm font-semibold transition"
              :class="system.enableLargeCoffee180ml ? 'bg-emerald-600 text-white hover:bg-emerald-500' : 'bg-slate-700 text-slate-200 hover:bg-slate-600'"
              @click="toggleLargeCoffee"
            >
              {{ system.enableLargeCoffee180ml ? 'ENABLED' : 'DISABLED' }}
            </button>
          </div>

          <div class="flex items-center justify-between rounded-xl border border-slate-800 bg-slate-950/60 p-3">
            <div>
              <div class="font-medium text-slate-100">Accepting New Orders</div>
              <div class="text-xs text-slate-400">Pause or resume customer ordering without stopping active cycle.</div>
            </div>
            <button
              type="button"
              class="rounded-lg px-4 py-2 text-sm font-semibold transition"
              :class="system.acceptingOrders ? 'bg-emerald-600 text-white hover:bg-emerald-500' : 'bg-amber-600 text-white hover:bg-amber-500'"
              @click="toggleAcceptingOrders"
            >
              {{ system.acceptingOrders ? 'ACCEPTING' : 'PAUSED' }}
            </button>
          </div>

          <div class="grid grid-cols-3 gap-2 text-center text-xs">
            <div class="rounded-lg border border-slate-800 bg-slate-950/60 p-2">
              <div class="text-slate-400">Cup Mode</div>
              <div class="mt-0.5 font-semibold text-slate-100">{{ t?.single_cup_mode ? 'Single Cup (Cup 1)' : 'Multi-Cup (1–3)' }}</div>
            </div>
            <div class="rounded-lg border border-slate-800 bg-slate-950/60 p-2">
              <div class="text-slate-400">Queue Limit</div>
              <div class="mt-0.5 font-semibold text-slate-100">{{ t?.order_config?.maxQueueSize ?? 1 }} (No Dupes)</div>
            </div>
            <div class="rounded-lg border border-slate-800 bg-slate-950/60 p-2">
              <div class="text-slate-400">Min Coffee</div>
              <div class="mt-0.5 font-semibold text-slate-100">{{ t?.order_config?.minRequiredCoffeeG ?? 50 }} g</div>
            </div>
          </div>
        </div>
      </section>

      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <div class="mb-3 flex items-center justify-between">
          <h2 class="text-sm font-semibold uppercase tracking-wider text-slate-400">Trajectory Profiles (Idle-Only)</h2>
          <span v-if="t?.metrics?.last_cycle_time_s != null" class="text-xs text-emerald-300">
            Last Measured Cycle: <strong>{{ t.metrics.last_cycle_time_s }} s</strong>
          </span>
        </div>
        <div class="flex flex-col gap-2">
          <button
            v-for="[key, prof] in profileEntries"
            :key="key"
            type="button"
            :disabled="isBusy"
            class="flex items-center justify-between rounded-xl border px-3 py-2.5 text-left transition disabled:cursor-not-allowed disabled:opacity-50"
            :class="t?.trajectory_profile === key ? 'border-accent-500 bg-accent-500/15 text-slate-100' : 'border-slate-800 bg-slate-950/60 text-slate-300 hover:border-slate-700'"
            @click="selectProfile(key)"
          >
            <div>
              <span class="font-semibold">{{ prof.label }}</span>
              <span class="ml-2 text-xs text-slate-400">Benchmark: {{ prof.reported_cycle_s }} s</span>
            </div>
            <span
              class="rounded px-2 py-0.5 text-xs"
              :class="prof.physical_validated ? 'bg-emerald-500/15 text-emerald-300' : 'bg-amber-500/15 text-amber-300'"
            >
              {{ prof.physical_validated ? 'Validated' : 'Pending Physical Validation' }}
            </span>
          </button>
        </div>
      </section>
    </div>

    <!-- D. Execution Controls & F. Scale / Pouring Telemetry -->
    <div class="grid gap-6 lg:grid-cols-2">
      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <h2 class="mb-3 text-sm font-semibold uppercase tracking-wider text-slate-400">Robot Execution & Commissioning Controls</h2>
        <div class="grid grid-cols-2 gap-2.5">
          <button
            type="button"
            class="rounded-xl bg-amber-600/90 px-3 py-2.5 text-sm font-semibold text-white transition hover:bg-amber-500 disabled:opacity-40"
            :disabled="!isBusy"
            @click="system.cancelOrder()"
          >
            Controlled Cancel
          </button>
          <button
            type="button"
            class="rounded-xl bg-emerald-600/90 px-3 py-2.5 text-sm font-semibold text-white transition hover:bg-emerald-500 disabled:opacity-40"
            :disabled="isBusy || !system.anyFaulted"
            @click="system.clearFault()"
          >
            Clear Software Fault
          </button>
          <button
            type="button"
            class="rounded-xl border px-3 py-2.5 text-sm font-semibold transition"
            :class="system.stepMode ? 'border-sky-400 bg-sky-500/20 text-sky-200' : 'border-slate-700 bg-slate-800 text-slate-200'"
            @click="system.setStepMode(!system.stepMode)"
          >
            Step Mode: {{ system.stepMode ? 'ON' : 'OFF' }}
          </button>
          <button
            type="button"
            class="rounded-xl bg-sky-600 px-3 py-2.5 text-sm font-semibold text-white transition hover:bg-sky-500 disabled:opacity-40"
            :disabled="!system.stepMode"
            @click="system.stepProceed()"
          >
            Proceed Next Step
          </button>
          <button
            v-if="t?.execution_mode !== 'physical'"
            type="button"
            class="col-span-2 rounded-xl border border-slate-700 bg-slate-800 px-3 py-2 text-sm font-medium text-slate-200 hover:bg-slate-700"
            @click="system.resetSimulation()"
          >
            Reset Simulation Workcell
          </button>
        </div>
        <p class="mt-3 text-xs text-slate-400">
          Note: Software cancellation is not a safety-rated physical E-Stop. Use the physical E-Stop button for emergency hardware stops.
        </p>

        <!-- Manual Robot Commands -->
        <div class="mt-4 border-t border-slate-800 pt-3">
          <div class="mb-2 flex items-center justify-between">
            <span class="text-xs font-semibold uppercase text-slate-400">Manual Joint/Task Commands (Idle-Only)</span>
            <div class="flex gap-1">
              <button
                v-for="rid in ROBOT_IDS"
                :key="rid"
                type="button"
                class="rounded px-2.5 py-1 text-xs font-semibold"
                :class="selectedRobot === rid ? 'bg-accent-500 text-white' : 'bg-slate-800 text-slate-300'"
                @click="selectedRobot = rid"
              >
                {{ rid === 'robotA' ? 'UR10e' : 'UR10' }}
              </button>
            </div>
          </div>
          <div class="grid grid-cols-3 gap-1.5 sm:grid-cols-4">
            <button
              v-for="cmd in COMMANDS"
              :key="cmd"
              type="button"
              :disabled="isBusy"
              class="rounded-lg border border-slate-800 bg-slate-950/70 px-2 py-2 text-xs font-medium text-slate-200 hover:border-slate-600 disabled:opacity-40"
              @click="sendManual(cmd)"
            >
              {{ cmd }}
            </button>
          </div>
        </div>
      </section>

      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <h2 class="mb-3 text-sm font-semibold uppercase tracking-wider text-slate-400">ESP32 Scale & Pouring Telemetry</h2>
        <div class="grid grid-cols-2 gap-2.5 text-sm sm:grid-cols-3">
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Gross Kettle</div>
            <div class="font-semibold text-slate-100">{{ t?.scale?.gross_g ?? '--' }} g</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Remaining Coffee</div>
            <div class="font-semibold text-emerald-300">{{ t?.scale?.remaining_coffee_g ?? '--' }} g</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Empty Kettle</div>
            <div class="font-semibold text-slate-100">{{ t?.scale?.empty_kettle_g ?? 1262 }} g</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Pour Angle</div>
            <div class="font-semibold text-amber-300">{{ t?.scale?.pour_angle_deg != null ? `${t.scale.pour_angle_deg}°` : '--' }}</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Dispensed Mass</div>
            <div class="font-semibold text-slate-100">{{ t?.scale?.actual_dispensed_g != null ? `${t.scale.actual_dispensed_g} g` : '--' }}</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Pouring Error</div>
            <div class="font-semibold text-slate-100">{{ t?.scale?.pouring_error_g != null ? `${t.scale.pouring_error_g} g` : '--' }}</div>
          </div>
        </div>
        <div class="mt-3 flex flex-wrap items-center gap-2 border-t border-slate-800 pt-3">
          <button
            type="button"
            :disabled="isBusy"
            class="rounded-lg bg-slate-800 px-3 py-2 text-xs font-semibold text-slate-200 hover:bg-slate-700 disabled:opacity-40"
            @click="confirmTare"
          >
            Tare Scale (0 g)
          </button>
          <input
            v-model.number="calibWeightG"
            type="number"
            min="10"
            max="5000"
            class="w-24 rounded-lg border border-slate-700 bg-slate-950 px-2.5 py-1.5 text-xs text-slate-100"
          />
          <button
            type="button"
            :disabled="isBusy"
            class="rounded-lg bg-sky-700 px-3 py-2 text-xs font-semibold text-white hover:bg-sky-600 disabled:opacity-40"
            @click="confirmCalibrate"
          >
            Calibrate Scale (g)
          </button>
        </div>
      </section>
    </div>

    <!-- G. Vision Feed & H. Performance Metrics -->
    <div class="grid gap-6 lg:grid-cols-2">
      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <div class="mb-3 flex flex-wrap items-center justify-between gap-2">
          <h2 class="text-sm font-semibold uppercase tracking-wider text-slate-400">Vision Live Preview ({{ t?.vision?.mode || 'mode_a' }})</h2>
          <div class="flex gap-2">
            <button type="button" class="rounded bg-slate-800 px-2.5 py-1 text-xs text-slate-200" @click="showRawCamera = !showRawCamera">
              {{ showRawCamera ? 'Show Annotated' : 'Show Raw' }}
            </button>
            <button type="button" class="rounded bg-slate-800 px-2.5 py-1 text-xs text-slate-200" @click="system.visionCheck()">
              Check Now
            </button>
            <button type="button" class="rounded bg-slate-800 px-2.5 py-1 text-xs text-slate-200" @click="system.refreshCamera()">
              Refresh Cam
            </button>
          </div>
        </div>
        <div class="overflow-hidden rounded-xl border border-slate-800 bg-slate-950">
          <img :src="cameraSrc" alt="Live FIKA Vision Stream" class="aspect-video w-full object-contain" />
        </div>
        <div class="mt-3 grid grid-cols-2 gap-2.5 text-sm">
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Kettle Orientation Error (Target -12°)</div>
            <div
              class="font-semibold"
              :class="t?.vision?.kettle_orient_error_deg != null && Math.abs(Number(t.vision.kettle_orient_error_deg)) > 15 ? 'text-red-400' : 'text-emerald-300'"
            >
              {{ t?.vision?.kettle_orient_error_deg != null ? `${Number(t.vision.kettle_orient_error_deg) >= 0 ? '+' : ''}${t.vision.kettle_orient_error_deg}°` : '--' }}
            </div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Cup 1 Position Error</div>
            <div
              class="font-semibold"
              :class="t?.vision?.cup_pos_error_mm?.norm != null && Number(t.vision.cup_pos_error_mm.norm) > 25 ? 'text-red-400' : 'text-emerald-300'"
            >
              {{ t?.vision?.cup_pos_error_mm ? `${t.vision.cup_pos_error_mm.norm} mm (dx ${t.vision.cup_pos_error_mm.dx}, dy ${t.vision.cup_pos_error_mm.dy})` : '--' }}
            </div>
          </div>
        </div>
      </section>

      <section class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <h2 class="mb-3 text-sm font-semibold uppercase tracking-wider text-slate-400">Safety, Energy & Recent Orders</h2>
        <div class="grid grid-cols-2 gap-2.5 text-sm sm:grid-cols-3">
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Min Clearance</div>
            <div class="font-semibold text-emerald-300">{{ t?.metrics?.last_min_clearance_mm ?? '--' }} mm</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Live Power</div>
            <div class="font-semibold text-slate-100">{{ t?.metrics?.live_power_watts ?? 0 }} W</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Cycle Energy</div>
            <div class="font-semibold text-slate-100">{{ t?.metrics?.live_energy_joules ?? 0 }} J</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Total Orders</div>
            <div class="font-semibold text-slate-100">{{ t?.metrics?.total_orders ?? 0 }}</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Completed</div>
            <div class="font-semibold text-emerald-300">{{ t?.metrics?.successful_orders ?? 0 }}</div>
          </div>
          <div class="rounded-xl border border-slate-800 bg-slate-950/60 p-2.5">
            <div class="text-xs text-slate-400">Failed</div>
            <div class="font-semibold text-red-300">{{ t?.metrics?.failed_orders ?? 0 }}</div>
          </div>
        </div>

        <div class="mt-4 max-h-52 overflow-y-auto rounded-xl border border-slate-800 bg-slate-950/60 p-3">
          <div class="mb-2 text-xs font-semibold uppercase text-slate-400">Live Logs</div>
          <div v-for="log in system.logs.slice(0, 25)" :key="log.id" class="border-b border-slate-800/60 py-1 text-xs">
            <span class="text-slate-500">[{{ log.source }}]</span>
            <span :class="log.level === 'error' ? 'text-red-400' : log.level === 'warn' ? 'text-amber-300' : 'text-slate-300'">
              {{ log.message }}
            </span>
          </div>
        </div>
      </section>
    </div>
  </div>
</template>
