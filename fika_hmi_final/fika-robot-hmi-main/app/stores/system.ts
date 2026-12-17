import { defineStore } from 'pinia'
import {
  DEFAULT_SYSTEM_PARAMS,
  type BackendMode,
  type Command,
  type CommandAck,
  type CustomerViewState,
  type GlobalSystemState,
  type LogEntry,
  type OrderConfig,
  type OrderOptions,
  type RobotId,
  type RobotState,
  type SystemParams,
  type SystemTelemetry
} from '~/types'
import { createMockBackend } from '~/services/backend/mockBackend'
import { createLiveBackend } from '~/services/backend/liveBackend'
import type { SupervisorBackend } from '~/services/backend/types'

const MAX_LOGS = 200
let logCounter = 0

function makeLogId() {
  logCounter += 1
  return `log-${Date.now()}-${logCounter}`
}

function resolveDynamicWsUrl(configuredUrl: string): string {
  if (typeof window !== 'undefined') {
    const trimmed = (configuredUrl || '').trim()
    if (!trimmed || trimmed.includes('localhost') || trimmed.includes('127.0.0.1')) {
      const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
      return `${proto}//${window.location.hostname}:8765`
    }
    return trimmed
  }
  return configuredUrl || 'ws://localhost:8765'
}

let activeBackend: SupervisorBackend | null = null

export const useSystemStore = defineStore('system', {
  state: () => ({
    connected: false,
    hasEverConnected: false,
    backendMode: 'mock' as BackendMode,
    robotStates: {
      robotA: 'READY',
      robotB: 'READY'
    } as Record<RobotId, RobotState>,
    logs: [] as LogEntry[],
    params: structuredClone(DEFAULT_SYSTEM_PARAMS) as SystemParams,
    telemetry: null as SystemTelemetry | null,
    systemState: null as GlobalSystemState | null,
    stateVersion: 0,
    lastTelemetryAt: 0,
    stepMode: false,
    lastAck: null as CommandAck | null,
    lastRejectReason: ''
  }),

  getters: {
    anyFaulted: (state) =>
      state.robotStates.robotA === 'FAULT' ||
      state.robotStates.robotB === 'FAULT' ||
      Boolean(state.telemetry?.faulted) ||
      state.systemState?.system_state === 'FAULT',
    anyFault(): boolean {
      return this.anyFaulted
    },
    anyBusy: (state) =>
      state.robotStates.robotA === 'BUSY' ||
      state.robotStates.robotB === 'BUSY' ||
      Boolean(state.telemetry?.is_busy) ||
      state.systemState?.system_state === 'BUSY',
    customerView: (state): CustomerViewState => {
      if (state.backendMode === 'live' && !state.connected) {
        return state.hasEverConnected ? 'UNAVAILABLE' : 'INITIALIZING'
      }
      if (state.systemState?.customer_view) return state.systemState.customer_view
      if (state.telemetry?.faulted) return 'FAILED'
      if (state.telemetry?.is_busy) return 'PREPARING'
      return 'READY'
    },
    enableLargeCoffee180ml: (state) =>
      state.systemState?.enable_large_180ml ??
      state.telemetry?.order_config?.enableLargeCoffee180ml ??
      state.params.orderConfig?.enableLargeCoffee180ml ??
      false,
    acceptingOrders: (state) =>
      state.systemState?.accepting_orders ??
      state.telemetry?.order_config?.acceptingOrders ??
      state.params.orderConfig?.acceptingOrders ??
      true,
    systemReady(): boolean {
      if (this.backendMode === 'live' && !this.connected) return false
      if (!this.acceptingOrders) return false
      return !this.anyFaulted && !this.anyBusy && this.customerView === 'READY'
    }
  },

  actions: {
    init(mode?: BackendMode, wsUrl?: string) {
      if (activeBackend) return
      const pub = useRuntimeConfig().public
      const resolvedMode: BackendMode = mode || ((pub.backendMode as BackendMode) === 'mock' ? 'mock' : 'live')
      const resolvedUrl = resolveDynamicWsUrl(wsUrl ?? (pub.backendWsUrl as string))
      this.backendMode = resolvedMode

      activeBackend = resolvedMode === 'live'
        ? createLiveBackend(resolvedUrl)
        : createMockBackend(() => this.params)

      activeBackend.connect({
        onRobotState: (robot, state) => {
          this.robotStates[robot] = state
        },
        onOrderUpdate: (order) => {
          useOrderStore().applyOrderUpdate(order)
        },
        onLog: (entry) => {
          this.addLog(entry.level, entry.source, entry.message)
        },
        onConnectionChange: (connected) => {
          this.connected = connected
          if (connected) this.hasEverConnected = true
        },
        onSystemState: (gs) => {
          if (typeof gs.state_version === 'number' && gs.state_version < this.stateVersion) {
            return
          }
          if (typeof gs.state_version === 'number') {
            this.stateVersion = gs.state_version
          }
          this.systemState = gs
          if (this.params.orderConfig) {
            this.params.orderConfig.enableLargeCoffee180ml = gs.enable_large_180ml
            this.params.orderConfig.acceptingOrders = gs.accepting_orders
          }
          const orderStore = useOrderStore()
          if (gs.active_order) {
            orderStore.applyOrderUpdate({
              id: gs.active_order.order_id || gs.active_order.id,
              ticketNumber: gs.active_order.ticketNumber,
              options: { size: gs.active_order.size, milk: false, mode: 'default' },
              stage: gs.active_order.stage,
              createdAt: gs.active_order.started_at ? Date.parse(gs.active_order.started_at) : Date.now(),
              updatedAt: Date.now(),
              faulted: gs.active_order.faulted,
              faultReason: gs.active_order.faultReason
            })
          } else if (gs.customer_view === 'READY' || gs.customer_view === 'UNAVAILABLE') {
            orderStore.clearCurrent()
          }
        },
        onSessionReset: (sv) => {
          if (sv >= this.stateVersion) {
            this.stateVersion = sv
            useOrderStore().clearCurrent()
          }
        },
        onOrderRejected: (reason) => {
          this.lastRejectReason = reason
          this.addLog('warn', 'order', reason)
        },
        onTelemetry: (telemetry) => {
          this.telemetry = telemetry
          this.lastTelemetryAt = Date.now()
          this.stepMode = telemetry.step_mode
          if (telemetry.order_config) {
            this.params.orderConfig = {
              enableLargeCoffee180ml: telemetry.order_config.enableLargeCoffee180ml,
              acceptingOrders: telemetry.order_config.acceptingOrders,
              maxQueueSize: telemetry.order_config.maxQueueSize,
              minRequiredCoffeeG: telemetry.order_config.minRequiredCoffeeG
            }
          }
        },
        onCommandAck: (ack) => {
          this.lastAck = ack
          this.addLog(ack.ok ? 'info' : 'warn', 'ack', `[${ack.command}] ${ack.message}`)
        },
        onParams: (params) => {
          this.params = {
            ...this.params,
            ...params,
            robots: { ...this.params.robots, ...(params.robots || {}) },
            sequence: { ...this.params.sequence, ...(params.sequence || {}) },
            orderConfig: { ...this.params.orderConfig, ...(params.orderConfig || {}) } as OrderConfig
          }
        },
        onStepMode: (enabled) => {
          this.stepMode = enabled
        }
      })
    },

    addLog(level: LogEntry['level'], source: string, message: string) {
      this.logs.unshift({
        id: makeLogId(),
        timestamp: Date.now(),
        level,
        source,
        message
      })
      if (this.logs.length > MAX_LOGS) {
        this.logs.length = MAX_LOGS
      }
    },

    submitOrder(options: OrderOptions) {
      if (!activeBackend) return null
      this.lastRejectReason = ''
      return activeBackend.submitOrder(options)
    },

    markPickedUp(orderId: string) {
      activeBackend?.markPickedUp(orderId)
    },

    sendCommand(robot: RobotId, command: Command) {
      activeBackend?.sendCommand(robot, command)
    },

    triggerFault(robot: RobotId, reason: string) {
      activeBackend?.triggerFault(robot, reason)
    },

    clearFault() {
      activeBackend?.clearFault()
    },

    updateParams(params: SystemParams) {
      this.params = structuredClone(params)
      activeBackend?.updateParams(this.params)
    },

    setOrderConfig(cfg: Partial<OrderConfig>) {
      activeBackend?.setOrderConfig?.(cfg)
    },

    setTrajectoryProfile(profile: string) {
      activeBackend?.setTrajectoryProfile?.(profile)
    },

    cancelOrder() {
      activeBackend?.cancelOrder?.()
    },

    setStepMode(enabled: boolean) {
      activeBackend?.setStepMode?.(enabled)
    },

    stepProceed() {
      activeBackend?.stepProceed?.()
    },

    setVisionMode(mode: string) {
      activeBackend?.setVisionMode?.(mode)
    },

    visionCheck() {
      activeBackend?.visionCheck?.()
    },

    refreshCamera() {
      activeBackend?.refreshCamera?.()
    },

    tareScale() {
      activeBackend?.tareScale?.()
    },

    calibrateScale(weightG: number) {
      activeBackend?.calibrateScale?.(weightG)
    },

    resetSimulation() {
      activeBackend?.resetSimulation?.()
    },

    resetParams() {
      this.updateParams(structuredClone(DEFAULT_SYSTEM_PARAMS))
    }
  }
})
