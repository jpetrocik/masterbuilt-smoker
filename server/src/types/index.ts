export interface SmokerState {
  id: string;
  status: 'online' | 'offline';
  lastSeen: number;
}

export interface SmokerTelemetryPayload {
  smokerTemperature: number | null; // null while the cabinet has no reading
  smokerTarget: number; // 0 when unset
  cookTimer: number;
  cookTime?: number;
  dutyCycle?: number;
  probe1Temperature: number | null; // null while the probe is unplugged
  probe1Target: number; // 0 when unset
  probe1Alarm?: boolean;
  probe1Label: string;
  probe2Temperature: number | null; // null while the probe is unplugged
  probe2Target: number; // 0 when unset
  probe2Alarm?: boolean;
  probe2Label: string;
  probe3Temperature: number | null; // null while the probe is unplugged
  probe3Target: number; // 0 when unset
  probe3Alarm?: boolean;
  probe3Label: string;
  probe4Temperature: number | null; // null while the probe is unplugged
  probe4Target: number; // 0 when unset
  probe4Alarm?: boolean;
  probe4Label: string;
  unit: 'F' | 'C'; // unit of every temperature in the payload
  cannotReachTarget: boolean; // heater near full duty below target for 30 min; the cook continues
  rssi?: number; // Wi-Fi signal, dBm
  ip?: string;
  uptime?: number; // seconds
}

export interface SmokerTelemetryData extends SmokerTelemetryPayload {
  smokerId: string;
  timestamp: number;
}

// cook_history stores the temperatures, targets and timers, not the labels, unit or diagnostics
export interface CookHistoryRow extends Omit<SmokerTelemetryData,
  'probe1Label' | 'probe2Label' | 'probe3Label' | 'probe4Label' |
  'unit' | 'cannotReachTarget' | 'rssi' | 'ip' | 'uptime'> {
  id: number;
}



// Last level of the command topic smoker/<smokerId>/set/<key>
export type SmokerSettingKey =
  | 'targetTemp' | 'cookTime' | 'kp' | 'ki' | 'kd'
  | 'probe1Target' | 'probe2Target' | 'probe3Target' | 'probe4Target'
  | 'probe1Label' | 'probe2Label' | 'probe3Label' | 'probe4Label';
