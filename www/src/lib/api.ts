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
  // Labels, cannotReachTarget and the Auto-Hold fields come only in live status.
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
  holdProbe?: number; // Auto-Hold probe, 0 off, 1..4
  holdTemp?: number; // Auto-Hold temperature, 0 off
  holdActive?: boolean; // triggered: smokerTarget is holdTemp
  rssi?: number; // dBm
  ip?: string;
  uptime?: number; // seconds
  timestamp?: number;
}

export interface PresenceData {
  smokerId: string;
  status: 'online' | 'offline';
}

export interface WebSocketMessage {
  type: 'historical' | 'live' | 'presence';
  data: TelemetryData | TelemetryData[] | PresenceData;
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
