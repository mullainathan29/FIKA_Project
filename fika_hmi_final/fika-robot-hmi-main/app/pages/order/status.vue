<script setup lang="ts">
definePageMeta({ layout: 'kiosk' })

const system = useSystemStore()
const order = useOrderStore()
const router = useRouter()

const nowMs = ref(Date.now())
let tickTimer: ReturnType<typeof setInterval> | null = null

onMounted(() => {
  tickTimer = setInterval(() => {
    nowMs.value = Date.now()
  }, 250)
  if (!order.current && !system.systemState?.active_order) {
    router.replace('/')
  }
})

onUnmounted(() => {
  if (tickTimer) clearInterval(tickTimer)
})

const activeOrder = computed(() => system.systemState?.active_order)

const elapsedSeconds = computed(() => {
  const startedIso = activeOrder.value?.started_at
  if (startedIso) {
    const startMs = Date.parse(startedIso)
    if (!Number.isNaN(startMs)) {
      return Math.max(0, (nowMs.value - startMs) / 1000).toFixed(1)
    }
  }
  return (activeOrder.value?.elapsed_seconds ?? 0).toFixed(1)
})

const isCompleted = computed(
  () => system.customerView === 'COMPLETED' || order.current?.stage === 'completed'
)

const isFaulted = computed(
  () => system.customerView === 'FAILED' || Boolean(order.current?.faulted)
)

const displayOrderId = computed(
  () => activeOrder.value?.order_id || (order.current ? `#${order.current.ticketNumber}` : '')
)

const displayDoseMl = computed(() => {
  if (activeOrder.value?.dose_ml) return activeOrder.value.dose_ml
  if (order.current) return system.params.sequence.cupVolumeMl[order.current.options.size]
  return 120
})

function pickup() {
  order.confirmPickup()
}
</script>

<template>
  <div v-if="order.current || activeOrder" class="flex flex-col items-center gap-6 text-center">
    <!-- Fault state -->
    <template v-if="isFaulted">
      <span class="flex h-20 w-20 items-center justify-center rounded-full bg-danger-500/10">
        <Icon name="lucide:heart-handshake" class="h-10 w-10 text-danger-600" />
      </span>
      <div>
        <h1 class="font-[family-name:var(--font-display)] text-3xl font-semibold text-[#241711]">
          {{ $t('status.faultTitle') }}
        </h1>
        <p class="mt-2 max-w-md text-[#543a29]">
          {{ $t('status.faultMessage') }}
        </p>
      </div>
    </template>

    <!-- Completed (Backend-managed 5s interval) -->
    <template v-else-if="isCompleted">
      <span class="text-6xl">🎉</span>
      <h1 class="font-[family-name:var(--font-display)] text-4xl font-semibold text-[#263D32]">
        {{ $t('status.completedTitle') }}
      </h1>
      <p class="text-lg text-[#543a29]">
        Your Fika moment is ready · {{ displayOrderId }} ({{ displayDoseMl }} ml)
      </p>
    </template>

    <!-- Synchronized In-Progress View -->
    <template v-else>
      <div class="flex flex-col items-center gap-1">
        <p class="text-xs font-semibold uppercase tracking-widest text-[#8b6b4f]">
          {{ $t('status.ticketLabel') }} · {{ displayDoseMl }} ml · {{ elapsedSeconds }} s
        </p>
        <p class="font-[family-name:var(--font-display)] text-3xl font-semibold text-[#241711]">
          {{ displayOrderId }}
        </p>
        <p class="text-base font-medium text-[#C49A6C]">
          {{ activeOrder?.progress_label || $t('status.waitMessage') }}
        </p>
      </div>

      <div class="w-full max-w-lg rounded-3xl bg-white/90 p-6 text-left shadow-card ring-1 ring-[#241711]/5">
        <ProgressTracker
          :stage="order.current?.stage || activeOrder?.stage || 'queued'"
          :milk="false"
          mode="default"
          :faulted="false"
        />
      </div>

      <div v-if="(order.current?.stage || activeOrder?.stage) === 'ready'" class="flex w-full max-w-lg flex-col items-center gap-2">
        <button
          type="button"
          class="tap-target w-full rounded-2xl bg-[#263D32] px-8 py-5 text-xl font-semibold text-white shadow-kiosk transition active:scale-[0.98]"
          @click="pickup"
        >
          ✓ {{ $t('status.pickupCta') }}
        </button>
        <p class="text-xs text-[#8b6b4f]">Tap when you have taken your cup (auto-resumes after 5 s buffer)</p>
      </div>
    </template>
  </div>
</template>
