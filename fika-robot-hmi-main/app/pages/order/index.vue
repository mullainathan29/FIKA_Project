<script setup lang="ts">
definePageMeta({ layout: 'kiosk' })

import { CUP_SIZES, type CupSize } from '~/types'

const system = useSystemStore()
const order = useOrderStore()
const router = useRouter()
const { t } = useI18n()

const visibleSizes = computed<CupSize[]>(() =>
  CUP_SIZES.filter((size) => size !== 'large' || system.enableLargeCoffee180ml)
)

const sizeLabels = computed<Record<CupSize, string>>(() => ({
  small: t('order.sizeSmall'),
  medium: t('order.sizeMedium'),
  large: t('order.sizeLarge')
}))

watch(
  () => system.enableLargeCoffee180ml,
  (enabled) => {
    if (!enabled && order.draft.size === 'large') {
      order.setDraftSize('medium')
    }
  },
  { immediate: true }
)

const canSubmit = computed(() => system.systemReady && !order.isActive)

function confirm() {
  if (!canSubmit.value) return
  if (order.draft.size === 'large' && !system.enableLargeCoffee180ml) return
  order.setDraftMilk(false)
  order.setDraftMode('default')
  const created = order.confirmOrder()
  if (created) router.push('/order/status')
}

function goHome() {
  router.push('/')
}
</script>

<template>
  <div class="flex flex-col gap-7">
    <div class="flex items-center gap-3">
      <button
        type="button"
        class="tap-target flex h-11 w-11 items-center justify-center rounded-full bg-white text-roast-500 shadow-card ring-1 ring-roast-500/5 transition hover:bg-cream-200"
        :aria-label="$t('common.back')"
        @click="goHome"
      >
        <Icon name="lucide:arrow-left" class="h-5 w-5" />
      </button>
      <h1 class="font-[family-name:var(--font-display)] text-2xl font-semibold text-roast-600 sm:text-3xl">
        {{ $t('order.title') }}
      </h1>
    </div>

    <div v-if="order.isActive" class="rounded-3xl bg-white p-6 text-center shadow-card ring-1 ring-roast-500/5">
      <p class="mb-4 text-roast-600">{{ $t('home.resumeMessage') }}</p>
      <NuxtLink
        to="/order/status"
        class="tap-target inline-flex items-center justify-center rounded-2xl bg-roast-500 px-6 py-3 font-semibold text-white transition hover:bg-roast-600"
      >
        {{ $t('home.resumeCta') }}
      </NuxtLink>
    </div>

    <template v-else>
      <section class="flex flex-col gap-3">
        <h2 class="text-sm font-semibold uppercase tracking-wider text-roast-400">
          {{ $t('order.glassSizeLabel') }}
        </h2>
        <div class="grid gap-3" :class="visibleSizes.length === 2 ? 'grid-cols-2' : 'grid-cols-3'">
          <button
            v-for="size in visibleSizes"
            :key="size"
            type="button"
            class="tap-target flex flex-col items-center gap-2 rounded-2xl border-2 bg-white p-5 transition active:scale-[0.98]"
            :class="order.draft.size === size ? 'border-accent-500 bg-accent-500/5 shadow-card' : 'border-transparent shadow-card hover:border-cream-200'"
            @click="order.setDraftSize(size)"
          >
            <Icon
              name="lucide:coffee"
              :class="{ 'h-6 w-6': size === 'small', 'h-8 w-8': size === 'medium', 'h-10 w-10': size === 'large' }"
              class="text-roast-500"
            />
            <span class="font-semibold text-ink-900">{{ sizeLabels[size] }}</span>
            <span class="text-xs text-roast-400">{{ system.params.sequence.cupVolumeMl[size] }} ml</span>
          </button>
        </div>
      </section>

      <div class="flex flex-col gap-2 pt-2">
        <button
          type="button"
          class="tap-target w-full rounded-full bg-accent-500 py-5 text-xl font-semibold text-white shadow-kiosk transition hover:bg-accent-600 active:scale-[0.98] disabled:cursor-not-allowed disabled:bg-slate-300 disabled:shadow-none"
          :disabled="!canSubmit"
          @click="confirm"
        >
          {{ $t('order.confirmCta') }}
        </button>
        <p v-if="!system.systemReady" class="text-center text-sm text-danger-600">
          {{ $t('order.unavailable') }}
        </p>
      </div>
    </template>
  </div>
</template>
