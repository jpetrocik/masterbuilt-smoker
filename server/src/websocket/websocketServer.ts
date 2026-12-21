import { WebSocketServer, WebSocket } from 'ws';
import http from 'http';
import url from 'url';
import { getHistoricalData } from '../database/database';
import { telemetryEmitter } from '../utils/eventEmitter';
import { ProbePredictions, SmokerSettingKey, SmokerTelemetryData } from '../types';
import { publishSetting } from '../mqtt/mqttService';
import { getProbePredictions } from '../prediction/cookPredictionService';

// commandKey the PWA sends -> setting key of smoker/<smokerId>/set/<key>
const SETTING_KEY_BY_COMMAND_KEY = new Map<string, SmokerSettingKey>([
  ['setTemp', 'targetTemp'],
  ['setCookTime', 'cookTime'],
  ['setKp', 'kp'],
  ['setKi', 'ki'],
  ['setKd', 'kd'],
  ['setProbe1Target', 'probe1Target'],
  ['setProbe2Target', 'probe2Target'],
  ['setProbe3Target', 'probe3Target'],
  ['setProbe4Target', 'probe4Target'],
  ['setProbe1Label', 'probe1Label'],
  ['setProbe2Label', 'probe2Label'],
  ['setProbe3Label', 'probe3Label'],
  ['setProbe4Label', 'probe4Label'],
]);

export function createWebSocketServer(server: http.Server): void {
  const wss = new WebSocketServer({ noServer: true });

  server.on('upgrade', (request, socket, head) => {
    if (!request.url) {
      socket.destroy();
      return;
    }
    
    const pathname = url.parse(request.url).pathname;
    
    // Check if the path matches /ws/smoker/:id/data
    const match = pathname?.match(/^\/ws\/smoker\/([^\/]+)\/data$/);
    
    if (match) {
      const smokerId = match[1];
      
      wss.handleUpgrade(request, socket, head, (ws) => {
        wss.emit('connection', ws, request, smokerId);
      });
    } else {
      socket.destroy();
    }
  });

  wss.on('connection', (ws: WebSocket, request: http.IncomingMessage, smokerId: string) => {
    console.log(`[WebSocket] Connection established for smoker: ${smokerId}`);
    
    // Parse 'since' query parameter (in seconds)
    if (!request.url) return;
    const query = url.parse(request.url, true).query;
    
    // Only fetch and send historical data if 'since' parameter is provided
    if (query.since) {
      const sinceSeconds = parseInt(query.since as string, 10);
      const since = Date.now() - (sinceSeconds * 1000);
      
      const historicalData = getHistoricalData(smokerId, since);

      let nextTimestamp = 0;
      const reducedHistoricalData = historicalData.filter(row => {
        if (row.timestamp >= nextTimestamp) {
          nextTimestamp = Math.floor(row.timestamp / 60000) * 60000 + 60000; // Next minute mark
          return true;
        }
        return false;
      });

      console.log(`[WebSocket] Fetching historical data for ${smokerId} since ${new Date(since).toISOString()}: ${reducedHistoricalData.length} records`);
      if (reducedHistoricalData.length > 0) {
        ws.send(JSON.stringify({
          type: 'historical',
          data: reducedHistoricalData
        }));
      }
    }
    
    // Listener for new telemetry data
    const onTelemetry = (smokerTelemetryData: SmokerTelemetryData) => {
      if (smokerTelemetryData.smokerId === smokerId) {

        ws.send(JSON.stringify({
          type: 'live',
          data: smokerTelemetryData
        }));
      }
    };
    
    telemetryEmitter.on('telemetry', onTelemetry);

    // Listener for presence changes
    const onPresenceChange = (changedSmokerId: string, status: 'online' | 'offline') => {
      if (changedSmokerId === smokerId) {
        ws.send(JSON.stringify({
          type: 'presence',
          data: { smokerId: changedSmokerId, status }
        }));
      }
    };
    telemetryEmitter.on('presenceChange', onPresenceChange);

    // Probe predictions: now, then every minute and when the smoker goes offline
    ws.send(JSON.stringify({
      type: 'predictions',
      data: getProbePredictions(smokerId)
    }));
    const onPredictions = (changedSmokerId: string, predictions: ProbePredictions) => {
      if (changedSmokerId === smokerId) {
        ws.send(JSON.stringify({
          type: 'predictions',
          data: predictions
        }));
      }
    };
    telemetryEmitter.on('predictions', onPredictions);

    // Handle incoming messages (commands)
    ws.on('message', (data) => {
      try {
        const messageStr = data.toString();
        const message = JSON.parse(messageStr);

        // Validate action
        if (message.action !== 'command') {
          console.warn(`Invalid action: ${message.action}. Expected 'command'.`);
          return;
        }

        // The PWA still sends the legacy command names; the firmware takes them as set/<key>
        const settingKey = SETTING_KEY_BY_COMMAND_KEY.get(message.commandKey);
        if (!settingKey) {
          console.warn(`Invalid commandKey: ${message.commandKey}`);
          return;
        }

        if (message.commandValue === undefined || message.commandValue === null) {
          console.warn(`Missing commandValue for commandKey: ${message.commandKey}`);
          return;
        }

        publishSetting(smokerId, settingKey, message.commandValue);

      } catch (err) {
        console.warn(`Failed to process WebSocket message: ${(err as Error).message}`);
      }
    });
    
    // Cleanup on close
    ws.on('close', () => {
      console.log(`WebSocket disconnected for smoker: ${smokerId}`);
      telemetryEmitter.off('telemetry', onTelemetry);
      telemetryEmitter.off('presenceChange', onPresenceChange);
      telemetryEmitter.off('predictions', onPredictions);
    });
    
    ws.on('error', (err) => {
      console.error(`WebSocket error for smoker ${smokerId}:`, err);
      telemetryEmitter.off('telemetry', onTelemetry);
      telemetryEmitter.off('presenceChange', onPresenceChange);
      telemetryEmitter.off('predictions', onPredictions);
    });
  });
}