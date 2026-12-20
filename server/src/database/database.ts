import { DatabaseSync } from 'node:sqlite';
import path from 'path';
import config from '../config';
import { CookHistoryRow, FcmToken, SmokerTelemetryData, TemperatureUnit } from '../types';

// Initialize database
const dbPath = path.resolve(config.database.path);
const db = new DatabaseSync(dbPath);

export function initDatabase(): void {
  console.log(`Initializing database at ${dbPath}`);
  
  // Enable WAL mode for better concurrency
  db.exec('PRAGMA journal_mode = WAL;');
  
  // Create smokers table
  db.exec(`
    CREATE TABLE IF NOT EXISTS smokers (
      id TEXT PRIMARY KEY,
      status TEXT NOT NULL,
      lastSeen INTEGER NOT NULL
    )
  `);
  
// Create cook_history table
  db.exec(`
    CREATE TABLE IF NOT EXISTS cook_history (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      smokerId TEXT NOT NULL,
      timestamp INTEGER NOT NULL,
      smokerTemperature REAL,
      smokerTarget REAL,
      cookTimer INTEGER,
      cookTime INTEGER,
      dutyCycle REAL,
      probe1Temperature REAL,
      probe1Target REAL,
      probe1Alarm INTEGER,
      probe2Temperature REAL,
      probe2Target REAL,
      probe2Alarm INTEGER,
      probe3Temperature REAL,
      probe3Target REAL,
      probe3Alarm INTEGER,
      probe4Temperature REAL,
      probe4Target REAL,
      probe4Alarm INTEGER,
      FOREIGN KEY (smokerId) REFERENCES smokers(id) ON DELETE CASCADE
    )
  `);

  // History is °C now: drop the unit column of older databases. Their rows are not converted;
  // retention purges them.
  if (hasColumn('cook_history', 'unit')) {
    db.exec('ALTER TABLE cook_history DROP COLUMN unit');
  }
  
  // Create fcm_tokens table
  db.exec(`
    CREATE TABLE IF NOT EXISTS fcm_tokens (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      smokerId TEXT NOT NULL,
      token TEXT NOT NULL UNIQUE,
      updated_at INTEGER NOT NULL,
      unit TEXT NOT NULL DEFAULT 'F',
      FOREIGN KEY (smokerId) REFERENCES smokers(id) ON DELETE CASCADE
    )
  `);
  
  // Databases created before the unit column: add it. Their tokens get 'F'.
  if (!hasColumn('fcm_tokens', 'unit')) {
    db.exec("ALTER TABLE fcm_tokens ADD COLUMN unit TEXT NOT NULL DEFAULT 'F'");
  }

  // Create index for faster queries
  db.exec(`
    CREATE INDEX IF NOT EXISTS idx_cook_history_smoker_timestamp 
    ON cook_history(smokerId, timestamp)
  `);
}

function hasColumn(table: 'cook_history' | 'fcm_tokens', column: string): boolean {
  const columns = db.prepare(`PRAGMA table_info(${table})`).all() as { name: string }[];
  return columns.some(tableColumn => tableColumn.name === column);
}

// 'C' or 'F'; anything else (missing, NULL, invalid) is 'F'
function toTemperatureUnit(unitText: unknown): TemperatureUnit {
  return unitText === 'C' ? 'C' : 'F';
}

// displayUnit is the phone's display unit, stored as 'C' or 'F' (anything else as 'F')
export function registerFcmToken(smokerId: string, token: string, displayUnit: unknown): void {
  const stmt = db.prepare(`
    INSERT OR REPLACE INTO fcm_tokens (smokerId, token, updated_at, unit)
    VALUES (?, ?, ?, ?)
  `);
  stmt.run(smokerId, token, Date.now(), toTemperatureUnit(displayUnit));
}

export function getTokensForSmoker(smokerId: string): FcmToken[] {
  const stmt = db.prepare('SELECT token, unit FROM fcm_tokens WHERE smokerId = ?');
  const results = stmt.all(smokerId) as { token: string; unit: string | null }[];
  return results.map(row => ({ token: row.token, unit: toTemperatureUnit(row.unit) }));
}

export function insertTelemetry(data: SmokerTelemetryData): void {
  
  // Insert into cook_history
  const stmt = db.prepare(`
    INSERT INTO cook_history (
      smokerId, timestamp, smokerTemperature, smokerTarget, cookTimer, cookTime, dutyCycle,
      probe1Temperature, probe1Target, probe1Alarm,
      probe2Temperature, probe2Target, probe2Alarm,
      probe3Temperature, probe3Target, probe3Alarm,
      probe4Temperature, probe4Target, probe4Alarm
    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
  `);
  
  stmt.run(
    data.smokerId,
    data.timestamp,
    data.smokerTemperature,
    data.smokerTarget,
    data.cookTimer,
    data.cookTime ?? null,
    data.dutyCycle ?? null,
    data.probe1Temperature ?? null,
    data.probe1Target ?? null,
    data.probe1Alarm ? 1 : 0,
    data.probe2Temperature ?? null,
    data.probe2Target ?? null,
    data.probe2Alarm ? 1 : 0,
    data.probe3Temperature ?? null,
    data.probe3Target ?? null,
    data.probe3Alarm ? 1 : 0,
    data.probe4Temperature ?? null,
    data.probe4Target ?? null,
    data.probe4Alarm ? 1 : 0
  );
  
  // Update smoker status
  //updateSmokerStatus(smokerId, 'online');
}

export function updateSmokerStatus(smokerId: string, status: 'online' | 'offline'): void {
  const timestamp = Date.now();
  
  const stmt = db.prepare(`
    INSERT INTO smokers (id, status, lastSeen)
    VALUES (?, ?, ?)
    ON CONFLICT(id) DO UPDATE SET
    status = EXCLUDED.status,
    lastSeen = EXCLUDED.lastSeen
  `);
  
  stmt.run(smokerId, status, timestamp);
}

export function getSmokers(filterStatus?: 'online' | 'offline' | 'all'): { id: string; status: string; lastSeen: number }[] {
  let sql = 'SELECT id, status, lastSeen FROM smokers';
  
  if (filterStatus && filterStatus !== 'all') {
    sql += ' WHERE status = ?';
    const stmt = db.prepare(sql);
    return stmt.all(filterStatus) as unknown as { id: string; status: string; lastSeen: number }[];
  }
  
  const stmt = db.prepare(sql);
  return stmt.all() as unknown as { id: string; status: string; lastSeen: number }[];
}

export function getHistoricalData(smokerId: string, since: number): CookHistoryRow[] {
  const stmt = db.prepare(`
    SELECT * FROM cook_history 
    WHERE smokerId = ? AND timestamp >= ? 
    ORDER BY timestamp ASC
  `);
  
  return stmt.all(smokerId, since) as unknown as CookHistoryRow[];
}

export function purgeOldHistory(retentionHours: number): void {
  const now = Date.now();
  const globalCutoff = now - (retentionHours * 60 * 60 * 1000);
  
  // Purge old history based on timestamp (global retention)
  const globalStmt = db.prepare('DELETE FROM cook_history WHERE timestamp < ?');
  globalStmt.run(globalCutoff);
}

export function closeDatabase(): void {
  db.close();
}
