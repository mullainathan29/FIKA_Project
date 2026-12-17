<script setup lang="ts">
definePageMeta({ layout: false })

const system = useSystemStore()
const order = useOrderStore()
const config = useRuntimeConfig()

const showRawCamera = ref(false)
const isFullscreen = ref(false)

const t = computed(() => system.telemetry)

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

const stageLabels: Array<{ key: string; label: string }> = [
  { key: 'queued', label: 'Order Check' },
  { key: 'weigh_pot', label: 'Weigh Kettle' },
  { key: 'kettle_to_pour', label: 'Position Kettle' },
  { key: 'pick_mug', label: 'Pick Cup' },
  { key: 'place_glass', label: 'Align Cup' },
  { key: 'pour_coffee', label: 'Pour Coffee' },
  { key: 'return_kettle', label: 'Return Kettle' },
  { key: 'deliver', label: 'Serve Coffee' },
  { key: 'completed', label: 'Ready' }
]

const robots = computed(() => (t.value as any)?.robots || null)

// Map workcell XY mm (-900..+700 X, -800..+500 Y) into SVG (0..520, 0..320)
function mapX(xMm: number) {
  return Math.max(20, Math.min(500, ((xMm + 900) / 1600) * 480 + 20))
}
function mapY(yMm: number) {
  return Math.max(20, Math.min(300, 300 - ((yMm + 800) / 1300) * 260 - 20))
}

const ur10eSvg = computed(() => {
  const r = robots.value?.ur10e
  const bx = mapX(r?.base_xy_mm?.[0] ?? -400)
  const by = mapY(r?.base_xy_mm?.[1] ?? -350)
  const tx = mapX(r?.tcp_xyz_mm?.[0] ?? -400)
  const ty = mapY(r?.tcp_xyz_mm?.[1] ?? -100)
  return { bx, by, tx, ty }
})

const ur10Svg = computed(() => {
  const r = robots.value?.ur10
  const bx = mapX(r?.base_xy_mm?.[0] ?? 400)
  const by = mapY(r?.base_xy_mm?.[1] ?? -350)
  const tx = mapX(r?.tcp_xyz_mm?.[0] ?? 400)
  const ty = mapY(r?.tcp_xyz_mm?.[1] ?? -100)
  return { bx, by, tx, ty }
})

const currentStageIdx = computed(() => {
  const s = order.current?.stage
  if (!s) return -1
  if (s === 'ready' || s === 'completed') return stageLabels.length - 1
  return stageLabels.findIndex((x) => x.key === s)
})

function toggleFullscreen() {
  if (!document.fullscreenElement) {
    document.documentElement.requestFullscreen?.()
    isFullscreen.value = true
  } else {
    document.exitFullscreen?.()
    isFullscreen.value = false
  }
}
</script>

<template>
  <div class="min-h-screen w-full bg-slate-950 text-slate-100 flex flex-col justify-between p-6 select-none">
    <!-- Top Header -->
    <header class="flex flex-wrap items-center justify-between gap-4 border-b border-slate-800 pb-4">
      <div class="flex items-center gap-4">
        <div class="flex h-12 w-12 items-center justify-center rounded-2xl bg-amber-500/20 text-2xl">☕</div>
        <div>
          <h1 class="text-2xl font-bold tracking-tight text-white">FIKA Autonomous Dual-Arm Digital Twin</h1>
          <p class="text-sm text-slate-400">
            UR10e (Kettle &amp; Spout-TCP Pouring) + UR10 (Cup Handling) · Collision-Aware MoveIt &amp; Live Vision
          </p>
        </div>
      </div>

      <div class="flex items-center gap-3">
        <span
          class="rounded-full border px-3 py-1 text-xs font-semibold uppercase"
          :class="t?.execution_mode === 'physical' ? 'border-emerald-500/40 bg-emerald-500/15 text-emerald-300' : 'border-sky-500/40 bg-sky-500/15 text-sky-300'"
        >
          {{ t?.execution_mode === 'physical' ? 'Physical Hardware' : 'Simulation Twin' }}
        </span>
        <span class="rounded-full border border-amber-500/40 bg-amber-500/15 px-3 py-1 text-xs font-semibold uppercase text-amber-300">
          Profile: {{ t?.trajectory_profile || 'balanced' }}
        </span>
        <span
          class="rounded-full border px-3 py-1 text-xs font-semibold uppercase"
          :class="t?.faulted ? 'border-red-500/40 bg-red-500/20 text-red-300' : t?.is_busy ? 'border-amber-500/40 bg-amber-500/20 text-amber-200' : 'border-emerald-500/40 bg-emerald-500/20 text-emerald-300'"
        >
          {{ t?.faulted ? 'FAULT' : t?.is_busy ? 'EXECUTING' : 'READY' }}
        </span>
        <button
          type="button"
          class="rounded-xl border border-slate-700 bg-slate-900 px-3 py-1.5 text-xs font-medium text-slate-200 hover:bg-slate-800"
          @click="toggleFullscreen"
        >
          {{ isFullscreen ? 'Exit Fullscreen' : 'Fullscreen' }}
        </button>
      </div>
    </header>

    <!-- Main 16:9 Split Grid -->
    <main class="my-5 grid flex-1 gap-5 lg:grid-cols-12">
      <!-- Left: Live Camera / Vision Stream -->
      <section class="lg:col-span-7 flex flex-col rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
        <div class="mb-3 flex items-center justify-between">
          <div>
            <h2 class="text-sm font-semibold uppercase tracking-wider text-slate-300">Live Workcell Vision &amp; YOLO Detection</h2>
            <p class="text-xs text-slate-400">Mode: {{ t?.vision?.mode || 'mode_a_simulated' }}</p>
          </div>
          <button
            type="button"
            class="rounded-lg border border-slate-700 bg-slate-800 px-3 py-1 text-xs text-slate-200 hover:bg-slate-700"
            @click="showRawCamera = !showRawCamera"
          >
            {{ showRawCamera ? 'Annotated View' : 'Raw Camera' }}
          </button>
        </div>
        <div class="flex-1 overflow-hidden rounded-xl border border-slate-800 bg-black flex items-center justify-center">
          <img :src="cameraSrc" alt="Live Digital Twin Vision Feed" class="h-full max-h-[540px] w-full object-contain" />
        </div>
        <div class="mt-3 grid grid-cols-2 gap-3 text-sm">
          <div class="rounded-xl bg-slate-950/70 p-2.5">
            <div class="text-xs text-slate-400">Kettle Orientation Error</div>
            <div
              class="font-bold"
              :class="t?.vision?.kettle_orient_error_deg != null && Math.abs(Number(t.vision.kettle_orient_error_deg)) > 15 ? 'text-red-400' : 'text-emerald-300'"
            >
              {{ t?.vision?.kettle_orient_error_deg != null ? `${Number(t.vision.kettle_orient_error_deg) >= 0 ? '+' : ''}${t.vision.kettle_orient_error_deg}°` : '--' }}
            </div>
          </div>
          <div class="rounded-xl bg-slate-950/70 p-2.5">
            <div class="text-xs text-slate-400">Cup 1 Position Error</div>
            <div
              class="font-bold"
              :class="t?.vision?.cup_pos_error_mm?.norm != null && Number(t.vision.cup_pos_error_mm.norm) > 25 ? 'text-red-400' : 'text-emerald-300'"
            >
              {{ t?.vision?.cup_pos_error_mm ? `${t.vision.cup_pos_error_mm.norm} mm (dx ${t.vision.cup_pos_error_mm.dx}, dy ${t.vision.cup_pos_error_mm.dy})` : '--' }}
            </div>
          </div>
        </div>
      </section>

      <!-- Right: Live Dual-Robot Twin, Scale & KPIs -->
      <section class="lg:col-span-5 flex flex-col gap-4">
        <!-- Live Dual-Robot Digital Twin Card -->
        <div class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
          <div class="mb-2 flex items-center justify-between">
            <h3 class="text-xs font-semibold uppercase tracking-wider text-slate-400">Live Dual-Robot Digital Twin (Top-Down)</h3>
            <span class="text-xs text-slate-400">4 Hz Sync</span>
          </div>
          <svg viewBox="0 0 520 320" class="w-full rounded-xl border border-slate-800 bg-slate-950">
            <!-- Workcell Table -->
            <rect x="40" y="30" width="440" height="250" rx="12" fill="#0f172a" stroke="#334155" stroke-width="1.5" />
            <!-- Stations -->
            <circle :cx="mapX(-430)" :cy="mapY(182)" r="13" fill="#78350f" stroke="#f59e0b" stroke-width="1.5" />
            <text :x="mapX(-430)" :y="mapY(182) - 18" text-anchor="middle" fill="#fcd34d" font-size="10">Scale/Kettle</text>

            <circle :cx="mapX(-210)" :cy="mapY(62)" r="10" fill="#1e293b" stroke="#38bdf8" stroke-width="1.5" />
            <text :x="mapX(-210)" :y="mapY(62) - 14" text-anchor="middle" fill="#7dd3fc" font-size="10">Cup 1</text>

            <circle :cx="mapX(-169)" :cy="mapY(21)" r="11" fill="#064e3b" stroke="#10b981" stroke-width="1.5" />
            <text :x="mapX(-169)" :y="mapY(21) + 22" text-anchor="middle" fill="#6ee7b7" font-size="10">Serving</text>

            <!-- UR10e Arm -->
            <line :x1="ur10eSvg.bx" :y1="ur10eSvg.by" :x2="ur10eSvg.tx" :y2="ur10eSvg.ty" stroke="#f59e0b" stroke-width="5" stroke-linecap="round" />
            <circle :cx="ur10eSvg.bx" :cy="ur10eSvg.by" r="12" fill="#b45309" stroke="#fde68a" stroke-width="2" />
            <circle :cx="ur10eSvg.tx" :cy="ur10eSvg.ty" r="9" fill="#fbbf24" stroke="#ffffff" stroke-width="2" />
            <text :x="ur10eSvg.bx" :y="ur10eSvg.by + 24" text-anchor="middle" fill="#fcd34d" font-size="11" font-weight="bold">UR10e</text>

            <!-- UR10 Arm -->
            <line :x1="ur10Svg.bx" :y1="ur10Svg.by" :x2="ur10Svg.tx" :y2="ur10Svg.ty" stroke="#38bdf8" stroke-width="5" stroke-linecap="round" />
            <circle :cx="ur10Svg.bx" :cy="ur10Svg.by" r="12" fill="#0369a1" stroke="#bae6fd" stroke-width="2" />
            <circle :cx="ur10Svg.tx" :cy="ur10Svg.ty" r="9" fill="#38bdf8" stroke="#ffffff" stroke-width="2" />
            <text :x="ur10Svg.bx" :y="ur10Svg.by + 24" text-anchor="middle" fill="#7dd3fc" font-size="11" font-weight="bold">UR10</text>
          </svg>

          <div class="mt-2.5 grid grid-cols-2 gap-2.5 text-xs">
            <div class="rounded-xl bg-slate-950/70 p-2.5">
              <div class="flex items-center justify-between font-semibold text-amber-300">
                <span>UR10e (Kettle)</span>
                <span>{{ robots?.ur10e?.holding || 'Empty' }}</span>
              </div>
              <div class="mt-1 text-slate-300">
                TCP: {{ robots?.ur10e?.tcp_xyz_mm ? `${robots.ur10e.tcp_xyz_mm[0]}, ${robots.ur10e.tcp_xyz_mm[1]}, ${robots.ur10e.tcp_xyz_mm[2]} mm` : '--' }}
              </div>
              <div class="mt-0.5 truncate text-[11px] text-slate-400">
                J°: {{ robots?.ur10e?.joints_deg ? robots.ur10e.joints_deg.join(', ') : '--' }}
              </div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-2.5">
              <div class="flex items-center justify-between font-semibold text-sky-300">
                <span>UR10 (Cup)</span>
                <span>{{ robots?.ur10?.holding || 'Empty' }}</span>
              </div>
              <div class="mt-1 text-slate-300">
                TCP: {{ robots?.ur10?.tcp_xyz_mm ? `${robots.ur10.tcp_xyz_mm[0]}, ${robots.ur10.tcp_xyz_mm[1]}, ${robots.ur10.tcp_xyz_mm[2]} mm` : '--' }}
              </div>
              <div class="mt-0.5 truncate text-[11px] text-slate-400">
                J°: {{ robots?.ur10?.joints_deg ? robots.ur10.joints_deg.join(', ') : '--' }}
              </div>
            </div>
          </div>
        </div>

        <!-- Active Order Card -->
        <div class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
          <div class="flex items-center justify-between">
            <span class="text-xs font-semibold uppercase tracking-wider text-slate-400">Active Order</span>
            <span class="text-xs text-slate-400">{{ t?.current_phase || 'Idle' }}</span>
          </div>
          <div v-if="order.current" class="mt-2 flex items-baseline justify-between">
            <div class="text-2xl font-bold text-white">Ticket #{{ order.current.ticketNumber }}</div>
            <div class="text-lg font-semibold text-amber-300 uppercase">{{ order.current.options.size }} ({{ system.params.sequence.cupVolumeMl[order.current.options.size] }} ml)</div>
          </div>
          <div v-else class="mt-2 text-lg font-medium text-slate-400">Waiting for next customer order…</div>
        </div>

        <!-- Scale & Pouring Telemetry -->
        <div class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
          <h3 class="mb-3 text-xs font-semibold uppercase tracking-wider text-slate-400">ESP32 Scale &amp; Pouring Kinematics</h3>
          <div class="grid grid-cols-3 gap-3">
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Gross Mass</div>
              <div class="mt-1 text-xl font-bold text-white">{{ t?.scale?.gross_g ?? '--' }} g</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Coffee Left</div>
              <div class="mt-1 text-xl font-bold text-emerald-300">{{ t?.scale?.remaining_coffee_g ?? '--' }} g</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Pour Angle</div>
              <div class="mt-1 text-xl font-bold text-amber-300">{{ t?.scale?.pour_angle_deg != null ? `${t.scale.pour_angle_deg}°` : '--' }}</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Dispensed</div>
              <div class="mt-1 text-lg font-bold text-white">{{ t?.scale?.actual_dispensed_g != null ? `${t.scale.actual_dispensed_g} g` : '--' }}</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Pour Error</div>
              <div class="mt-1 text-lg font-bold text-sky-300">{{ t?.scale?.pouring_error_g != null ? `${t.scale.pouring_error_g} g` : '--' }}</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Min Clearance</div>
              <div class="mt-1 text-lg font-bold text-emerald-300">{{ t?.metrics?.last_min_clearance_mm ?? '--' }} mm</div>
            </div>
          </div>
        </div>

        <!-- Cycle & Energy KPIs -->
        <div class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
          <h3 class="mb-3 text-xs font-semibold uppercase tracking-wider text-slate-400">Cycle Performance &amp; Energy</h3>
          <div class="grid grid-cols-3 gap-3">
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Last Cycle</div>
              <div class="mt-1 text-xl font-bold text-white">{{ t?.metrics?.last_cycle_time_s != null ? `${t.metrics.last_cycle_time_s} s` : '--' }}</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Cycle Energy</div>
              <div class="mt-1 text-xl font-bold text-amber-300">{{ t?.metrics?.live_energy_joules ?? 0 }} J</div>
            </div>
            <div class="rounded-xl bg-slate-950/70 p-3">
              <div class="text-xs text-slate-400">Completed</div>
              <div class="mt-1 text-xl font-bold text-emerald-300">{{ t?.metrics?.successful_orders ?? 0 }} / {{ t?.metrics?.total_orders ?? 0 }}</div>
            </div>
          </div>
        </div>
      </section>
    </main>

    <!-- Bottom Live Sequence Progress Bar -->
    <footer class="rounded-2xl border border-slate-800 bg-slate-900/70 p-4">
      <div class="grid grid-cols-3 gap-2 sm:grid-cols-9">
        <div
          v-for="(st, idx) in stageLabels"
          :key="st.key"
          class="rounded-xl border px-2 py-2 text-center text-xs font-semibold transition"
          :class="
            idx < currentStageIdx
              ? 'border-emerald-500/40 bg-emerald-500/20 text-emerald-200'
              : idx === currentStageIdx
                ? 'border-amber-400 bg-amber-500/25 text-white animate-pulse'
                : 'border-slate-800 bg-slate-950/60 text-slate-500'
          "
        >
          {{ st.label }}
        </div>
      </div>
    </footer>
  </div>
</template>
