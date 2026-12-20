// API Configuration
const API_BASE = import.meta.env.VITE_API_BASE || 'http://localhost:3000';

export interface Smoker {
  id: string;
  status: 'online' | 'offline';
  lastSeen: number;
}

export type TemperatureUnit = 'F' | 'C';

export interface TelemetryData {
  smokerTemperature: number | null; // null while the cabinet has no reading
  smokerTarget: number; // 0 when off
  cookTimer: number;
  cookTime?: number;
  dutyCycle?: number;
  // Temperatures are °C (at most 1 decimal).
  // probeNTemperature is null while the probe is unplugged; probeNTarget is 0 when unset.
  // Labels and cannotReachTarget come only in live status.
  probe1Temperature?: number | null;
  probe1Target?: number;
  probe1Alarm?: boolean;
  probe1Label?: string;
  probe2Temperature?: number | null;
  probe2Target?: number;
  probe2Alarm?: boolean;
  probe2Label?: string;
  probe3Temperature?: number | null;
  probe3Target?: number;
  probe3Alarm?: boolean;
  probe3Label?: string;
  probe4Temperature?: number | null;
  probe4Target?: number;
  probe4Alarm?: boolean;
  probe4Label?: string;
  cannotReachTarget?: boolean; // heater at >= 99 % duty below target for 30 min; the cook continues
  rssi?: number; // dBm
  ip?: string;
  uptime?: number; // seconds
  timestamp?: number;
}

export interface PresenceData {
  smokerId: string;
  status: 'online' | 'offline';
}

// Where a probe is in its cook, for the ETA (server/src/types/index.ts)
export type ProbeCookPhase = 'inactive' | 'estimating' | 'cooking' | 'stalled' | 'done';

export interface ProbePrediction {
  phase: ProbeCookPhase;
  etaSeconds: number | null; // null unless phase === 'cooking'
  estimatedDoneAt: number | null; // Unix ms, null unless phase === 'cooking'
  rateCPerHour: number | null;
  stallLikely: boolean; // cooking toward a >= 85 °C target, not yet at the stall
  carryoverWarning: boolean; // rising fast toward a < 85 °C target, within the pull-early margin
}

// One prediction per probe, keyed 1..4
export type ProbePredictions = Record<1 | 2 | 3 | 4, ProbePrediction>;

export interface WebSocketMessage {
  type: 'historical' | 'live' | 'presence' | 'predictions';
  data: TelemetryData | TelemetryData[] | PresenceData | ProbePredictions;
}

// Get list of online smokers
export async function getSmokers(status: 'online' | 'offline' | 'all' = 'online'): Promise<Smoker[]> {
  const response = await fetch(`${API_BASE}/api/smokers?status=${status}`);
  if (!response.ok) {
    throw new Error(`Failed to fetch smokers: ${response.statusText}`);
  }
  return response.json();
}

// Register FCM token for a smoker
export async function registerFcmToken(smokerId: string, fcmToken: string, displayUnit: TemperatureUnit): Promise<void> {
  const response = await fetch(`${API_BASE}/api/fcm/register`, {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json',
    },
    body: JSON.stringify({ smokerId, token: fcmToken, displayUnit }),
  });
  if (!response.ok) {
    throw new Error(`Failed to register FCM token: ${response.statusText}`);
  }
}

// Send command via WebSocket
export function sendCommand(ws: WebSocket | null, commandKey: string, commandValue?: string | number): void {
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    console.warn('WebSocket is not connected');
    return;
  }

  const message = {
    action: 'command',
    commandKey,
    commandValue,
  };

  ws.send(JSON.stringify(message));
}
