export interface SmokerState {
  id: string;
  status: 'online' | 'offline';
  lastSeen: number;
}

// A screen's display unit; everything on the wire and in history is °C
export type TemperatureUnit = 'F' | 'C';

// A phone's FCM token and the unit its notifications are written in
export interface FcmToken {
  token: string;
  unit: TemperatureUnit;
}

// Temperatures and targets are °C, at most 1 decimal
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
  // Auto-Hold; firmware without it doesn't send the optional ones
  holdProbe?: number; // 0 off, 1..4
  holdTemp?: number; // 0 off
  holdActive?: boolean; // triggered: coasting or holding
  holdCoasting: boolean; // active, the smoker target is below holdTemp so the meat cools; false while holding
  rssi?: number; // Wi-Fi signal, dBm
  ip?: string;
  uptime?: number; // seconds
}

export interface SmokerTelemetryData extends SmokerTelemetryPayload {
  smokerId: string;
  timestamp: number;
}

// cook_history stores the temperatures, targets, timers, not the labels or diagnostics
export interface CookHistoryRow extends Omit<SmokerTelemetryData,
  'probe1Label' | 'probe2Label' | 'probe3Label' | 'probe4Label' |
  'holdProbe' | 'holdTemp' | 'holdActive' | 'holdCoasting' | 'rssi' | 'ip' | 'uptime'> {
  id: number;
}



// Last level of the command topic smoker/<smokerId>/set/<key>
export type SmokerSettingKey =
  | 'targetTemp' | 'cookTime' | 'kp' | 'ki' | 'kd' | 'holdProbe' | 'holdTemp'
  | 'probe1Target' | 'probe2Target' | 'probe3Target' | 'probe4Target'
  | 'probe1Label' | 'probe2Label' | 'probe3Label' | 'probe4Label';
