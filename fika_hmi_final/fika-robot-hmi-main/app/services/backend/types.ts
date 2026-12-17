import type {
  Command,
  CommandAck,
  GlobalSystemState,
  LogEntry,
  Order,
  OrderConfig,
  OrderOptions,
  RobotId,
  RobotState,
  SystemParams,
  SystemTelemetry
} from '~/types'

export interface SupervisorHandlers {
  onRobotState: (robot: RobotId, state: RobotState) => void
  onOrderUpdate: (order: Order) => void
  onLog: (entry: Omit<LogEntry, 'id' | 'timestamp'>) => void
  onConnectionChange: (connected: boolean) => void
  onTelemetry?: (telemetry: SystemTelemetry) => void
  onSystemState?: (state: GlobalSystemState) => void
  onSessionReset?: (stateVersion: number) => void
  onOrderRejected?: (reason: string) => void
  onCommandAck?: (ack: CommandAck) => void
  onParams?: (params: SystemParams) => void
  onStepMode?: (enabled: boolean) => void
}

/**
 * Contract between the HMI and the process that actually runs the coffee
 * sequence. `mockBackend` implements this fully in-browser so the interface
 * can be demoed without the Python supervisor. `liveBackend` speaks
 * the same shape over WebSocket to `rviz_hmi_server.py`.
 */
export interface SupervisorBackend {
  connect(handlers: SupervisorHandlers): void
  disconnect(): void
  submitOrder(options: OrderOptions): Order | null
  /** Manual command dispatch — used by the dev/tuning screen to test the sequence step by step. */
  sendCommand(robot: RobotId, command: Command): void
  markPickedUp(orderId: string): void
  triggerFault(robot: RobotId, reason: string): void
  clearFault(): void
  updateParams(params: SystemParams): void
  requestConfig?: () => void
  setOrderConfig?: (cfg: Partial<OrderConfig>) => void
  setTrajectoryProfile?: (profile: string) => void
  cancelOrder?: () => void
  setStepMode?: (enabled: boolean) => void
  stepProceed?: () => void
  setVisionMode?: (mode: string) => void
  visionCheck?: () => void
  refreshCamera?: () => void
  tareScale?: () => void
  calibrateScale?: (weightG: number) => void
  resetSimulation?: () => void
}
