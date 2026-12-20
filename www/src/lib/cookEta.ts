// Cook ETA text for the probe cards, in the browser's locale

// A duration as "1h 45m", or "45m" under an hour
export const formatDuration = (seconds: number): string => {
  const totalMinutes = Math.round(seconds / 60);
  const hours = Math.floor(totalMinutes / 60);
  const minutes = totalMinutes % 60;
  return hours > 0 ? `${hours}h ${minutes}m` : `${minutes}m`;
};

// A Unix ms time as a clock time, e.g. "5:30 PM"
export const formatClockTime = (unixMs: number): string =>
  new Date(unixMs).toLocaleTimeString([], { hour: 'numeric', minute: '2-digit' });
