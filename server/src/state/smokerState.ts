// server/src/state/smokerState.ts
interface NotificationLock {
  lastSeenValue: number;
  notified: boolean;
}

interface DelayNotificationLock extends NotificationLock {
  timerId?: NodeJS.Timeout;
}

interface SmokerNotificationState {
  smoker: NotificationLock;
  cookTimer: NotificationLock;
  probes: { [key: number]: NotificationLock };
  stall: { [key: number]: NotificationLock };
  carryover: { [key: number]: NotificationLock };
  status: DelayNotificationLock;
  cannotReachTarget: NotificationLock;
}

// In-memory state store
const smokerStates = new Map<string, SmokerNotificationState>();

// Helper to get a clean, default lock
function getDefaultLock(): NotificationLock {
  return { lastSeenValue: -1, notified: true };
}


// Helper to get or create a state for a smoker
function getSmokerState(smokerId: string): SmokerNotificationState {
  if (!smokerStates.has(smokerId)) {
    smokerStates.set(smokerId, {
      smoker: getDefaultLock(),
      cookTimer: getDefaultLock(),
      probes: {},
      stall: {},
      carryover: {},
      status: getDefaultLock(),
      cannotReachTarget: getDefaultLock(),
    });
  }
  return smokerStates.get(smokerId)!;
}

/**
 * Checks if the smoker's target temperature has changed.
 * If it has, it resets the notification lock for that item before returning.
 * @returns The current notification lock state for the smoker.
 */
export function getAndUpdateSmokerTemperatureNotificationLock(smokerId: string, currentSmokerTarget: number): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock: NotificationLock = state.smoker;

  if (currentSmokerTarget !== notificationLock.lastSeenValue) {
    notificationLock.lastSeenValue = currentSmokerTarget;
    notificationLock.notified = false;
  }
  
  return notificationLock;
}

/**
 * Checks if the probe's target temperature has changed.
 * If it has, it resets the notification lock for that item before returning.
 * @returns The current notification lock state for the probe.
 */
export function getAndUpdateProbeTemperatureNotificationLock(smokerId: string, probeIndex: number, currentProbeTarget: number): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock: NotificationLock = state.probes[probeIndex] || getDefaultLock();

  if (currentProbeTarget !== notificationLock.lastSeenValue) {
    // Target has changed, reset the lock
    notificationLock.lastSeenValue = currentProbeTarget;
    notificationLock.notified = false;
  }
  
  // Ensure it's stored back in the state if it was newly created
  state.probes[probeIndex] = notificationLock; 

  return notificationLock;
}

/**
 * Manages the notification lock for the smoker's online/offline status.
 * @param smokerId The ID of the smoker.
 * @param currentStatus 1 for online, 0 for offline.
 * @returns The notification lock for the smoker's status.
 */
export function getAndUpdatePresenceLock(smokerId: string, status: 'online' | 'offline'): DelayNotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock = state.status;

  // If status changes from online (1) to offline (0), reset notified flag
  const currentStatus = status === 'online' ? 1 : 0;
  if (notificationLock.lastSeenValue === 1 && currentStatus === 0) {
    notificationLock.notified = false;
  }

  notificationLock.lastSeenValue = currentStatus;
  return notificationLock;
}

/**
 * Check if the cook timer has been reset after reaching zero.
 * Gets the previous cook timer value and updates it with the current one.
 * @returns The previous cook timer value for the given smoker.
 */
export function getAndUpdateCookTimerNotificationLock(smokerId: string, currentCookTimer: number): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock = state.cookTimer;
  if (notificationLock.lastSeenValue <= 0 && currentCookTimer > 0) {
    // Target has changed, reset the lock
    notificationLock.notified = false;
  }

    notificationLock.lastSeenValue = currentCookTimer;

  return notificationLock;
}

/**
 * Checks if a stall notification has been sent for a specific probe.
 * A new lock starts as not notified, so the probe can raise one stall notification.
 */
export function getStallNotificationLock(smokerId: string, probeIndex: number): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock: NotificationLock = state.stall[probeIndex] || { lastSeenValue: -1, notified: false };

  // Ensure it's stored back in the state if it was newly created
  state.stall[probeIndex] = notificationLock; 

  return notificationLock;
}

/**
 * Clears the stall notification locks of every probe of a smoker, so each probe can notify again.
 */
export function clearStallNotificationLocks(smokerId: string): void {
  const state = smokerStates.get(smokerId);
  if (state) {
    state.stall = {};
  }
}

/**
 * Checks if a carryover (pull soon) notification has been sent for a probe's current target.
 * A new lock, or a changed target, starts as not notified, so each target notifies once.
 */
export function getAndUpdateCarryoverNotificationLock(smokerId: string, probeIndex: number, currentProbeTarget: number): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock: NotificationLock = state.carryover[probeIndex] || { lastSeenValue: -1, notified: false };

  if (currentProbeTarget !== notificationLock.lastSeenValue) {
    notificationLock.lastSeenValue = currentProbeTarget;
    notificationLock.notified = false;
  }

  state.carryover[probeIndex] = notificationLock;

  return notificationLock;
}

/**
 * Clears the carryover notification locks of every probe of a smoker, so each probe can notify again.
 */
export function clearCarryoverNotificationLocks(smokerId: string): void {
  const state = smokerStates.get(smokerId);
  if (state) {
    state.carryover = {};
  }
}

/**
 * Manages the notification lock for the smoker's cannot-reach-target warning.
 * The lock resets when the warning goes from not seen or false to true, once per occurrence.
 * @returns The notification lock for the cannot-reach-target warning.
 */
export function getAndUpdateCannotReachTargetNotificationLock(smokerId: string, cannotReachTarget: boolean): NotificationLock {
  const state = getSmokerState(smokerId);
  const notificationLock = state.cannotReachTarget;

  const currentValue = cannotReachTarget ? 1 : 0;
  if (notificationLock.lastSeenValue !== 1 && currentValue === 1) {
    notificationLock.notified = false;
  }

  notificationLock.lastSeenValue = currentValue;
  return notificationLock;
}
