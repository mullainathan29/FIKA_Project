<script setup lang="ts">
const system = useSystemStore()
const order = useOrderStore()
const route = useRoute()
const router = useRouter()
const { t } = useI18n()

const statusTone = computed<'ready' | 'busy' | 'fault' | 'offline'>(() => {
  if (system.backendMode === 'live' && !system.connected) return 'offline'
  if (system.anyFault) return 'fault'
  if (system.anyBusy || system.customerView === 'COMPLETED') return 'busy'
  return 'ready'
})

const statusLabel = computed(() => t(`common.status.${statusTone.value}`))

// Global customer HMI screen synchronization (every connected customer device transitions together)
watch(
  () => [system.customerView, system.systemState?.active_order?.order_id, route.path] as const,
  ([view, activeId, path]) => {
    if (!path.startsWith('/') || path.startsWith('/dev') || path.startsWith('/twin')) return
    const activeViews = ['ORDER_ACCEPTED', 'PREPARING', 'POURING', 'SERVING', 'FINALIZING', 'COMPLETED', 'FAILED']
    if (activeViews.includes(view) && activeId) {
      if (path !== '/order/status') {
        router.replace('/order/status')
      }
    } else if ((view === 'READY' || view === 'UNAVAILABLE') && path === '/order/status') {
      order.clearCurrent()
      router.replace('/')
    }
  },
  { immediate: true }
)
</script>

<template>
  <div
    class="relative min-h-screen overflow-x-hidden bg-[#F5EBDD] text-[#241711]"
    style="padding-top: env(safe-area-inset-top, 0px); padding-bottom: env(safe-area-inset-bottom, 0px); padding-left: env(safe-area-inset-left, 0px); padding-right: env(safe-area-inset-right, 0px);"
  >
    <!-- Warm Scandinavian Café ambient accents -->
    <div class="pointer-events-none absolute inset-0 overflow-hidden">
      <div class="absolute -top-32 -right-24 h-96 w-96 rounded-full bg-[#C49A6C]/25 blur-3xl" />
      <div class="absolute -bottom-40 -left-24 h-[28rem] w-[28rem] rounded-full bg-[#263D32]/10 blur-3xl" />
    </div>

    <div class="relative flex min-h-screen flex-col">
      <!-- Reconnecting Banner -->
      <div
        v-if="system.backendMode === 'live' && !system.connected"
        class="bg-[#241711] px-4 py-2 text-center text-sm font-medium text-[#F5EBDD]"
      >
        Reconnecting to FIKA Café server… New orders are paused until connection is restored.
      </div>

      <header class="flex items-center justify-between px-6 py-4 sm:px-10">
        <NuxtLink to="/" class="flex items-center gap-3">
          <span class="flex h-12 w-12 items-center justify-center rounded-2xl bg-[#241711] text-2xl text-[#F5EBDD] shadow-card">☕</span>
          <span class="font-[family-name:var(--font-display)] text-2xl font-semibold tracking-tight text-[#241711]">
            {{ $t('common.appName') }}
          </span>
        </NuxtLink>
        <div class="flex items-center gap-3">
          <LanguageSwitcher />
          <StatusPill :tone="statusTone" :label="statusLabel" />
        </div>
      </header>

      <main class="flex flex-1 flex-col items-center justify-center px-6 pb-20 sm:px-10">
        <div class="w-full max-w-4xl">
          <slot />
        </div>
      </main>

      <NuxtLink
        to="/dev"
        class="tap-target fixed bottom-4 right-4 flex items-center justify-center rounded-full bg-white/75 p-3 text-[#241711]/50 shadow-sm ring-1 ring-[#241711]/10 transition active:scale-95 sm:bottom-6 sm:right-6"
        style="margin-bottom: env(safe-area-inset-bottom, 0px);"
        :aria-label="$t('common.devModeAria')"
      >
        <Icon name="lucide:settings" class="h-5 w-5" />
      </NuxtLink>
    </div>
  </div>
</template>
