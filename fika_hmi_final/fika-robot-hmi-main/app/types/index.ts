/**
 * Shared types for the Fika Robot HMI.
 */

export const ROBOT_IDS = ['robotA', 'robotB'] as const
export type RobotId = (typeof ROBOT_IDS)[number]

/** States reported back by each robot controller. */
export const ROBOT_STATES = ['READY', 'BUSY', 'DONE', 'FAULT'] as const
export type RobotState = (typeof ROBOT_STATES)[number]

/** High-level commands the supervisor sends to a robot. */
export const COMMANDS = ['PICK_GLASS', 'WEIGH_POT', 'PLACE_ON_SCALE', 'POUR_COFFEE', 'RETURN_KETTLE', 'DELIVER', 'HOME'] as const
export type Command = (typeof COMMANDS)[number]

export type ConnectionMode = 'digital_io' | 'ethernet'
export type BackendMode = 'mock' | 'live'

export const CUP_SIZES = ['small', 'medium', 'large'] as const
export type CupSize = (typeof CUP_SIZES)[number]

/** English labels — only used on the technician (/dev) screens, which are not translated. */
export const CUP_SIZE_LABELS: Record<CupSize, string> = {
  small: 'Small',
  medium: 'Medium',
  large: 'Large'
}

export const SERVING_MODES = ['default', 'stylish'] as const
export type ServingMode = (typeof SERVING_MODES)[number]
export const DEFAULT_SERVING_MODE: ServingMode = 'default'

export const ORDER_STAGES = [
  'queued',
  'weigh_pot',
  'kettle_to_pour',
  'pick_mug',
  'place_glass',
  'grab_items',
  'pour_coffee',
  'pour_milk',
  'return_kettle',
  'deliver',
  'ready',
  'completed'
] as const
export type OrderStage = (typeof ORDER_STAGES)[number]

export interface OrderOptions {
  size: CupSize
  milk: boolean
  mode: ServingMode
}

export interface Order {
  id: string
  ticketNumber: number
  options: OrderOptions
  stage: OrderStage
  createdAt: number
  updatedAt: number
  faulted: boolean
  faultReason?: string
}

export type LogLevel = 'info' | 'warn' | 'error'

export interface LogEntry {
  id: string
  timestamp: number
  level: LogLevel
  source: string
  message: string
}

export interface RobotMotionParams {
  speedPct: number
  accelerationPct: number
  pickupOffsetMm: { x: number; y: number; z: number }
  pourOffsetMm: { x: number; y: number; z: number }
}

export interface OrderConfig {
  enableLargeCoffee180ml: boolean
  acceptingOrders: boolean
  maxQueueSize: number
  minRequiredCoffeeG: number
}

export interface SystemParams {
  robots: Record<RobotId, RobotMotionParams>
  sequence: {
    pourCoffeeDurationS: number
    pourMilkDurationS: number
    interRobotSafetyDelayS: number
    cupVolumeMl: Record<CupSize, number>
    weighingTimeS: number
    placingTimeS: number
    deliveryTimeS: number
  }
  dosing: {
    targetMassG: Record<CupSize, number>
    flowRateGPerS: number
    scaleToleranceG: number
  }
  vision: {
    detectionConfidencePct: number
    detectionTimeoutS: number
    expectedLuxLevel: number
  }
  communication: {
    mode: ConnectionMode
    commandTimeoutMs: number
    retryAttempts: number
  }
  simulation: {
    speedMultiplier: number
    randomFaultsEnabled: boolean
    randomFaultChancePct: number
  }
  orderConfig?: OrderConfig
}

export interface TrajectoryProfileInfo {
  name: string
  label: string
  reported_cycle_s: number
  status: string
  physical_validated: boolean
}

export interface SystemTelemetry {
  type: 'system_telemetry'
  timestamp: number
  execution_mode: 'simulation' | 'physical'
  system_state: 'READY' | 'BUSY' | 'FAULT'
  current_phase: string
  is_busy: boolean
  faulted: boolean
  fault_reason: string
  cancel_requested: boolean
  step_mode: boolean
  single_cup_mode: boolean
  trajectory_profile: string
  available_profiles: Record<string, TrajectoryProfileInfo>
  order_config: {
    enableLargeCoffee180ml: boolean
    acceptingOrders: boolean
    maxQueueSize: number
    minRequiredCoffeeG: number
    availableCupPositions: number[]
    multiCupSupported: boolean
  }
  devices: Record<string, { status: string; detail: string; connected?: boolean; mode?: string }>
  scale: {
    gross_g: number
    empty_kettle_g: number
    remaining_coffee_g: number
    kettle_on_scale: boolean
    connected: boolean
    dummy_mode: boolean
    measurement_valid: boolean
    measurement_ts: number
    requested_dose_ml: number | null
    pour_angle_deg: number | null
    pre_pour_mass_g: number | null
    post_pour_mass_g: number | null
    actual_dispensed_g: number | null
    pouring_error_g: number | null
  }
  vision: {
    mode: string
    camera_connected: boolean
    inference_active: boolean
    summary: Record<string, unknown>
    mjpeg_url: string
    mjpeg_raw_url: string
  }
  metrics: {
    total_orders: number
    successful_orders: number
    failed_orders: number
    last_cycle_time_s: number | null
    last_min_clearance_mm: number | null
    live_power_watts: number
    live_energy_joules: number
    last_warning_or_error: string
  }
  active_order: Order | null
  order_history: Array<Record<string, unknown>>
}

export interface CommandAck {
  type: 'command_ack'
  command: string
  ok: boolean
  message: string
  timestamp: number
}

export type CustomerViewState =
  | 'INITIALIZING'
  | 'UNAVAILABLE'
  | 'READY'
  | 'ORDER_ACCEPTED'
  | 'PREPARING'
  | 'POURING'
  | 'SERVING'
  | 'FINALIZING'
  | 'COMPLETED'
  | 'FAILED'
  | 'RECOVERY_REQUIRED'

export interface GlobalActiveOrder {
  order_id: string
  id: string
  ticketNumber: number
  size: CupSize
  dose_ml: number
  status: 'IN_PROGRESS' | 'COMPLETED' | 'FAULTED'
  phase: string
  progress_label: string
  stage: OrderStage
  started_at: string | null
  elapsed_seconds: number
  faulted: boolean
  faultReason?: string
}

export interface GlobalSystemState {
  type: 'system_state'
  state_version: number
  execution_mode: 'simulation' | 'physical'
  system_state: 'READY' | 'BUSY' | 'FAULT'
  customer_view: CustomerViewState
  accepting_orders: boolean
  active_order: GlobalActiveOrder | null
  available_sizes_ml: number[]
  enable_large_180ml: boolean
  completion_display_s: number
  server_timestamp: string
}

export const DEFAULT_SYSTEM_PARAMS: SystemParams = {
  robots: {
    robotA: {
      speedPct: 60,
      accelerationPct: 50,
      pickupOffsetMm: { x: 0, y: 0, z: 0 },
      pourOffsetMm: { x: 0, y: 0, z: 0 }
    },
    robotB: {
      speedPct: 60,
      accelerationPct: 50,
      pickupOffsetMm: { x: 0, y: 0, z: 0 },
      pourOffsetMm: { x: 0, y: 0, z: 0 }
    }
  },
  sequence: {
    pourCoffeeDurationS: 6,
    pourMilkDurationS: 3,
    interRobotSafetyDelayS: 1.5,
    cupVolumeMl: { small: 90, medium: 120, large: 180 },
    weighingTimeS: 2,
    placingTimeS: 1.5,
    deliveryTimeS: 2
  },
  dosing: {
    targetMassG: { small: 90, medium: 120, large: 180 },
    flowRateGPerS: 25,
    scaleToleranceG: 3
  },
  vision: {
    detectionConfidencePct: 85,
    detectionTimeoutS: 4,
    expectedLuxLevel: 400
  },
  communication: {
    mode: 'digital_io',
    commandTimeoutMs: 2000,
    retryAttempts: 3
  },
  simulation: {
    speedMultiplier: 1,
    randomFaultsEnabled: false,
    randomFaultChancePct: 5
  },
  orderConfig: {
    enableLargeCoffee180ml: false,
    acceptingOrders: true,
    maxQueueSize: 1,
    minRequiredCoffeeG: 50
  }
}
