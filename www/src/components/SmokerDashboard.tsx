import React, { useState, useEffect } from 'react';
import {
  LineChart,
  Line,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
  ResponsiveContainer,
} from 'recharts';
import { Wifi, WifiOff, Flame, TriangleAlert, Timer } from 'lucide-react';
import { cn } from '../lib/utils';
import { useSmokerStore, type ProbeNumber } from '../store/useSmokerStore';
import { useUserPreferenceStore } from '../store/useUserPreferenceStore';
import { useTelemetryWebSocket, sendCommand } from '../lib/useTelemetryWebSocket';
import type { Smoker, TemperatureUnit } from '../lib/api';
import { getSmokers } from '../lib/api';
import { TargetTemperatureModal } from './TargetTemperatureModal';
import { SmokerPickerModal } from './SmokerPickerModal';
import { TimerSetModal } from './TimerSetModal';
import { AutoHoldModal } from './AutoHoldModal';
import { LostConnectionModal } from './LostConnectionModal';
import {
  toDisplayTemp,
  fromDisplayTemp,
  formatReading,
  formatTarget,
  DEFAULT_SMOKER_TARGET,
  DEFAULT_PROBE_TARGET,
  DEFAULT_HOLD_TEMP,
  SMOKER_TARGET_RANGE,
  PROBE_TARGET_RANGE,
  HOLD_TEMP_RANGE,
} from '../lib/temperature';

export const SmokerDashboard: React.FC = () => {
  const { 
    isOnline, 
    isHeatOn, 
    smokerTemperature, 
    smokerTarget, 
    cookTime, 
    cookTimer, 
    probe1,
    probe2,
    probe3,
    probe4,
    cannotReachTarget,
    holdProbe,
    holdTemp,
    holdActive,
    historicalData,
    isConnecting,
  } = useSmokerStore();
  
  const { 
    carouselIndex,
    setCarouselIndex,
    selectedSmokerId,
    setSelectedSmokerId,
    displayUnit,
  } = useUserPreferenceStore();
  const [smokers, setSmokers] = useState<Smoker[]>([]);
  const [showPicker, setShowPicker] = useState(false);
  const carouselRef = React.useRef<HTMLDivElement>(null);
  const [modalState, setModalState] = useState({
    isOpen: false,
    targetType: '',
    title: '',
    currentTarget: 0,
  });
  const [isTimerModalOpen, setIsTimerModalOpen] = useState(false);
  const [isAutoHoldModalOpen, setIsAutoHoldModalOpen] = useState(false);

  // --- Modal Handlers ---
  // The modal edits whole display degrees; an unset target (0) opens at the default.
  const modalTarget = (celsiusTarget: number, defaultTarget: Record<TemperatureUnit, number>): number =>
    celsiusTarget ? toDisplayTemp(celsiusTarget, displayUnit) : defaultTarget[displayUnit];

  const handleOpenModal = (targetType: string, title: string, currentTarget: number) => {
    setModalState({
      isOpen: true,
      targetType,
      title,
      currentTarget: currentTarget || 0,
    });
  };

  const handleCloseModal = () => {
    setModalState({ isOpen: false, targetType: '', title: '', currentTarget: 0 });
  };

  const handleSetTarget = (displayTarget: number) => {
    const { targetType } = modalState;
    if (!targetType) return;

    // The store and the command are in °C
    const newTemperature = fromDisplayTemp(displayTarget, displayUnit);

    let commandKey = '';
    
    // Optimistically update the UI
    if (targetType === 'smoker') {
      commandKey = 'setTemp';
      useSmokerStore.getState().setSmokerTarget(newTemperature);
    } else if (/^probe[1-4]$/.test(targetType)) {
      const probeNumber = parseInt(targetType.replace('probe', ''), 10) as ProbeNumber;
      commandKey = `setProbe${probeNumber}Target`;
      useSmokerStore.getState().setProbeTarget(probeNumber, newTemperature);
    }
    
    // Dispatch command
    if (commandKey) {
      sendCommand({
        action: 'command',
        commandKey,
        commandValue: newTemperature.toString(),
      });
    }
  };

  const handleSetTimer = (totalSeconds: number) => {
    // Optimistically update the UI
    useSmokerStore.getState().setCookTimer(totalSeconds);

    const totalMinutes = Math.ceil(totalSeconds / 60);

    // Dispatch command
    sendCommand({
      action: 'command',
      commandKey: 'setCookTime',
      commandValue: totalMinutes.toString(),
    });
  };

  // holdTemp first, so holdProbe arms the hold with both set. While holding only the
  // temperature changes: a new probe would be stored without arming again.
  const handleSetHold = (newHoldProbe: number, displayHoldTemp: number) => {
    const newHoldTemp = fromDisplayTemp(displayHoldTemp, displayUnit);
    useSmokerStore.getState().setHold(holdActive ? holdProbe : newHoldProbe, newHoldTemp);
    sendCommand({ action: 'command', commandKey: 'setHoldTemp', commandValue: newHoldTemp.toString() });
    if (!holdActive) {
      sendCommand({ action: 'command', commandKey: 'setHoldProbe', commandValue: newHoldProbe.toString() });
    }
  };

  const handleTurnOffHold = () => {
    useSmokerStore.getState().setHold(0, 0);
    sendCommand({ action: 'command', commandKey: 'setHoldProbe', commandValue: '0' });
  };

  const reloadSmokers = async () => {
    try {
      const data = await getSmokers('online');
      setSmokers(data);
      setShowPicker(true);
    } catch (err) {
      console.error('Failed to load smokers:', err);
    }
  };

  const handleSelectSmoker = (smokerId: string) => {
    setSelectedSmokerId(smokerId);
    setShowPicker(false);
  };

  // Load smokers on mount
  useEffect(() => {
    const loadSmokers = async () => {
      try {
        const data = await getSmokers('online');
        setSmokers(data);
        
        // Auto-select logic based on persisted selectedSmokerId
        const availableIds = data.map(s => s.id);
        
        if (selectedSmokerId && availableIds.includes(selectedSmokerId)) {
          // Selected smoker is available, no action needed
        } else if (data.length === 1) {
          setSelectedSmokerId(data[0].id);
        } else if (data.length > 1) {
          setShowPicker(true);
        }
      } catch (err) {
        console.error('Failed to load smokers:', err);
      }
    };
    
    loadSmokers();
  }, [setSelectedSmokerId, selectedSmokerId]);

  // Connect to WebSocket (handles messages directly in store)
  useTelemetryWebSocket(selectedSmokerId);

  // Set initial scroll position of the carousel
  useEffect(() => {
    if (carouselRef.current) {
      const slideWidth = carouselRef.current.clientWidth;
      carouselRef.current.scrollLeft = carouselIndex * slideWidth;
    }
  }, [carouselIndex]);

  // Set isOnline status when selectedSmokerId or smokers list changes
  useEffect(() => {
    if (selectedSmokerId && smokers.length > 0) {
      const selectedSmoker = smokers.find(s => s.id === selectedSmokerId);
      if (selectedSmoker) {
        useSmokerStore.getState().setIsOnline(selectedSmoker.status === 'online');
      }
    }
  }, [selectedSmokerId, smokers]);

  // Update carousel index based on scroll position
  const handleScroll = (e: React.UIEvent<HTMLDivElement>) => {
    const target = e.currentTarget;
    const scrollLeft = target.scrollLeft;
    const slideWidth = target.clientWidth;
    const currentIndex = Math.round(scrollLeft / slideWidth);
    
    if (currentIndex !== carouselIndex) {
      setCarouselIndex(currentIndex);
    }
  };

  // Format time for display
  const formatTimerDisplay = (seconds: number): string => {
    if (!seconds || seconds <= 0) return '--:--';
    const hrs = Math.floor(seconds / 3600);
    const mins = Math.ceil((seconds % 3600) / 60);
    return `${hrs.toString().padStart(2, '0')}:${mins.toString().padStart(2, '0')}`;
  };

  const formatElaspedTimeDisplay = (seconds: number): string => {
    if (!seconds || seconds <= 0) return '--:--';
    const hrs = Math.floor(seconds / 3600);
    const mins = Math.floor((seconds % 3600) / 60);
    return `${hrs.toString().padStart(2, '0')}:${mins.toString().padStart(2, '0')}`;
  };

  const probes = [
    { probeNumber: 1, probe: probe1 },
    { probeNumber: 2, probe: probe2 },
    { probeNumber: 3, probe: probe3 },
    { probeNumber: 4, probe: probe4 },
  ] as const;

  // On: armed (waiting for the probe) or active (holding)
  const isHoldOn = holdProbe > 0 && holdTemp > 0;
  const holdProbeLabel = probes.find(({ probeNumber }) => probeNumber === holdProbe)?.probe.label ?? '';
  const holdBadge = holdActive
    ? `Holding at ${formatTarget(holdTemp, displayUnit)}°`
    : isHoldOn
      ? `Auto-Hold: ${formatTarget(holdTemp, displayUnit)}° on ${holdProbeLabel}`
      : 'Auto-Hold';

  // Prepare chart data from historical and live data
  const chartData = React.useMemo(() => {
    const chartTemp = (celsius: number | null | undefined): number | null =>
      celsius === null || celsius === undefined ? null : toDisplayTemp(celsius, displayUnit);

    return historicalData.map((item) => ({
      // 1. Keep the raw numerical timestamp. This becomes our true X-axis value.
      timestamp: item.timestamp, 
      
      // 2. Keep a formatted string just for the hover Tooltip to use
      time: item.timestamp ? new Date(item.timestamp).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }) : '',
      
      // 3. Temperatures in the display unit; no reading stays null
      probe1: chartTemp(item.probe1Temperature),
      probe2: chartTemp(item.probe2Temperature),
      probe3: chartTemp(item.probe3Temperature),
      probe4: chartTemp(item.probe4Temperature),
    }));
  }, [historicalData, displayUnit]);

  // Calculate hourly ticks for the X-axis
  const hourlyTicks = React.useMemo(() => {
    if (historicalData.length < 2) {
      return [];
    }

    const getHourlyTicks = (data: typeof historicalData) => {
      const timestamps = data.map(d => d.timestamp).filter(t => t) as number[];
      if (timestamps.length < 2) {
        return [];
      }

      const minTime = Math.min(...timestamps);
      const maxTime = Math.max(...timestamps);

      const start = new Date(minTime);
      start.setMinutes(0, 0, 0);
      start.setHours(start.getHours() + 1); 

      const end = new Date(maxTime);
      end.setMinutes(0, 0, 0);

      const ticks = [];
      let current = start.getTime();

      while (current <= end.getTime()) {
        ticks.push(current);
        current += 3600000; // Add one hour
      }
      return ticks;
    };

    return getHourlyTicks(historicalData);
  }, [historicalData]);

  const formatXAxisTick = (unixTime: number): string => {
    const date = new Date(unixTime);
    let hours = date.getHours();
    const ampm = hours >= 12 ? 'pm' : 'am';
    hours %= 12;
    hours = hours || 12; // the hour '0' should be '12'
    return `${hours.toString().padStart(2, '0')}${ampm}`;
  };

  return (
    <div className="min-h-screen bg-zinc-950 text-white p-4 md:p-6 pb-20 safe-area-inset-bottom">
      {isConnecting && <LostConnectionModal />}
      <TargetTemperatureModal
        key={modalState.targetType}
        isOpen={modalState.isOpen}
        onClose={handleCloseModal}
        onSave={handleSetTarget}
        title={modalState.title}
        currentTarget={modalState.currentTarget}
        unit={displayUnit}
        targetRange={modalState.targetType === 'smoker' ? SMOKER_TARGET_RANGE[displayUnit] : PROBE_TARGET_RANGE[displayUnit]}
      />
      <TimerSetModal
        isOpen={isTimerModalOpen}
        onClose={() => setIsTimerModalOpen(false)}
        onSave={handleSetTimer}
        title="Set Cook Timer"
        currentValueInSeconds={cookTimer}
      />
      <AutoHoldModal
        key={isAutoHoldModalOpen ? 'open' : 'closed'}
        isOpen={isAutoHoldModalOpen}
        onClose={() => setIsAutoHoldModalOpen(false)}
        onSave={handleSetHold}
        onTurnOff={handleTurnOffHold}
        probes={probes.map(({ probeNumber, probe }) => ({ probeNumber, label: probe.label, hasTarget: probe.target > 0 }))}
        currentProbe={holdProbe}
        currentTemp={modalTarget(holdTemp, DEFAULT_HOLD_TEMP)}
        isOn={isHoldOn}
        isActive={holdActive}
        unit={displayUnit}
        tempRange={HOLD_TEMP_RANGE[displayUnit]}
      />
      <SmokerPickerModal
        isOpen={showPicker}
        onClose={() => setShowPicker(false)}
        onSelect={handleSelectSmoker}
        smokers={smokers}
      />

      {/* Header */}
      <header className="mb-6 flex items-center justify-between">
        <button 
          onClick={reloadSmokers}
          className="text-2xl font-bold text-orange-500 text-left bg-transparent disabled:cursor-not-allowed hover:opacity-80 transition-opacity"
        >
          Smoker {selectedSmokerId ? `#${selectedSmokerId}` : ''}
        </button>
        <div className="flex items-center">
          {isOnline ? (
            <Wifi className="text-orange-500" size={24} />
          ) : (
            <WifiOff className="text-zinc-400" size={24} />
          )}
        </div>
      </header>

      {cannotReachTarget && (
        <div role="alert" className="mb-6 flex items-start gap-3 rounded-xl border border-amber-600 bg-amber-950/60 p-4 text-amber-200">
          <TriangleAlert className="mt-0.5 shrink-0 text-amber-400" size={20} />
          <div className="text-sm">
            <div className="font-semibold">Can't reach target temperature</div>
            <div>The heater has been at full power for 30 minutes without reaching the target. The cook continues.</div>
          </div>
        </div>
      )}

      {/* Temperature Grid */}
      <div className="grid grid-cols-2 gap-4 mb-8">
        {/* Hero Card: Carousel */}
        <div className="col-span-2 bg-zinc-900 border border-zinc-800 rounded-xl p-6 relative overflow-hidden">
          {/* Carousel Header */}
          <div className="absolute top-4 left-4 text-zinc-300 text-sm font-semibold z-10">
            {carouselIndex === 0 ? "Smoker Temp" : carouselIndex === 1 ? "Cook Timer" : "Elapsed Time"}
          </div>

          {/* Auto-Hold badge: opens the Auto-Hold modal */}
          <button
            onClick={() => setIsAutoHoldModalOpen(true)}
            className={cn(
              "absolute top-3 right-4 z-10 flex items-center gap-1 rounded-full border px-3 py-1 text-xs font-semibold max-w-[60%] truncate",
              holdActive
                ? "border-orange-500 bg-orange-600 text-white"
                : isHoldOn
                  ? "border-orange-500 text-orange-400"
                  : "border-zinc-700 text-zinc-400"
            )}
          >
            <Timer size={14} className="shrink-0" />
            <span className="truncate">{holdBadge}</span>
          </button>

           {/* Swipeable Container */}
           <div 
            ref={carouselRef}
            className="mt-4 flex overflow-x-auto snap-x snap-mandatory snap-start h-36 items-center scrollbar-hide"
            onScroll={handleScroll}
          >
            {/* Slide 1: Temp */}
            <div className="snap-start shrink-0 w-full flex flex-col items-center justify-center">
              <button onClick={() => handleOpenModal('smoker', 'Smoker Temperature', modalTarget(smokerTarget, DEFAULT_SMOKER_TARGET))}>
                <div className="flex items-center justify-center gap-2">
                  <Flame 
                    className={cn(
                      "w-12 h-12",
                      isHeatOn ? "text-orange-500" : "text-zinc-400"
                    )} 
                  />
                  <div className={cn(
                    "text-7xl font-bold tracking-tighter",
                    isHeatOn ? "text-orange-500 [text-shadow:0_0_20px_rgba(249,115,22,0.6)]" : "text-zinc-400"
                  )}>
                    {formatReading(smokerTemperature, displayUnit)}°
                  </div>
                </div>
                <div className="text-zinc-500 text-xl mt-1">
                  {formatTarget(smokerTarget, displayUnit)}°
                </div>
              </button>
            </div>

            {/* Slide 2: Timer */}
            <div className="snap-start shrink-0 w-full flex flex-col items-center justify-center">
              <button onClick={() => setIsTimerModalOpen(true)}>
                <div className="flex items-center justify-center gap-2">
                  <Flame 
                    className={cn(
                      "w-12 h-12",
                      isHeatOn ? "text-orange-500" : "text-zinc-400"
                    )} 
                  />
                  <div className={cn(
                    "text-7xl font-bold tracking-widest font-mono",
                    isHeatOn ? "text-orange-500" : "text-zinc-400"
                  )}>
                    {formatTimerDisplay(cookTimer)}
                  </div>
                </div>
                <div className="text-zinc-500 text-xl mt-1">
                  Remaining
                </div>
              </button>
            </div>

            {/* Slide 3: Elapsed Time */}
            <div className="snap-start shrink-0 w-full flex flex-col items-center justify-center">
              <div className="flex items-center justify-center gap-2">
                <Flame 
                  className={cn(
                    "w-12 h-12",
                    isHeatOn ? "text-orange-500" : "text-zinc-400"
                  )} 
                />
                <div className={cn(
                  "text-7xl font-bold tracking-widest font-mono",
                  isHeatOn ? "text-orange-500" : "text-zinc-400"
                )}>
                  {formatElaspedTimeDisplay(cookTime)}
                </div>
              </div>
              <div className="text-zinc-500 text-xl mt-1">
                Elapsed
              </div>
            </div>
          </div>

          {/* Carousel Indicators */}
          <div className="absolute bottom-4 left-0 right-0 flex justify-center gap-2">
            <button aria-label="Smoker Temperature" onClick={() => setCarouselIndex(0)} className={cn("w-2 h-2 rounded-full cursor-pointer", carouselIndex === 0 ? "bg-orange-500" : "bg-zinc-600")} />
            <button aria-label="Cook Timer" onClick={() => setCarouselIndex(1)} className={cn("w-2 h-2 rounded-full cursor-pointer", carouselIndex === 1 ? "bg-orange-500" : "bg-zinc-600")} />
            <button aria-label="Elapsed Time" onClick={() => setCarouselIndex(2)} className={cn("w-2 h-2 rounded-full cursor-pointer", carouselIndex === 2 ? "bg-orange-500" : "bg-zinc-600")} />
          </div>
        </div>

        {/* Probe Cards */}
        {probes.map(({ probeNumber, probe }) => {
          const isUnplugged = probe.temperature === null;
          return (
            <button
              key={probeNumber}
              onClick={() => handleOpenModal(`probe${probeNumber}`, `${probe.label} Alarm`, modalTarget(probe.target, DEFAULT_PROBE_TARGET))}
              className="bg-zinc-900 border border-zinc-800 rounded-xl p-4 flex flex-col items-center justify-center text-left w-full min-w-0"
            >
              <div className="text-zinc-300 text-sm font-semibold mb-2 self-start w-full truncate">
                {probe.label}
              </div>
              {/* null means unplugged; any reading, 0° included, shows its number */}
              <div className={cn("text-5xl font-bold", isUnplugged ? "text-zinc-500" : "text-orange-500 [text-shadow:0_0_20px_rgba(249,115,22,0.6)]")}>
                {formatReading(probe.temperature, displayUnit)}°
              </div>
              <div className="text-zinc-500 text-lg mt-1">
                {formatTarget(probe.target, displayUnit)}°
              </div>
            </button>
          );
        })}
      </div>

      {/* Historical Chart Section */}
      <div className="bg-zinc-900 border border-zinc-800 rounded-xl p-4 h-80 flex flex-col">
        <div className="text-zinc-300 font-semibold mb-4 text-sm tracking-wider">
          Probe Temperature History
        </div>
        <div className="flex-1 w-full min-h-0">
          <ResponsiveContainer width="100%" height="100%">
            <LineChart
              data={chartData}
              margin={{ top: 5, right: 20, left: -10, bottom: 5 }}
            >
              <CartesianGrid strokeDasharray="3 3" stroke="#3f3f46" />
                <XAxis 
                  dataKey="timestamp"
                  type="number"
                  scale="time"
                  domain={['dataMin', 'dataMax']}
                  stroke="#71717a" 
                  fontSize={12} 
                  tickLine={false}
                  tickFormatter={formatXAxisTick}
                  ticks={hourlyTicks}

                />
              <YAxis 
                stroke="#71717a" 
                fontSize={12} 
                tickLine={false}
                allowDecimals={false}
                tickFormatter={(value) => `${value}°`}
                domain={displayUnit === 'C' ? [10, 175] : [50, 350]}
              />              
              <Tooltip
                contentStyle={{
                  backgroundColor: '#18181b',
                  borderColor: '#27272a',
                  color: '#fff',
                }}
                formatter={(value, name) => [`${Math.round(Number(value))}°${displayUnit}`, name]}
                labelFormatter={(label) => {
                  return new Date(label).toLocaleTimeString([], { 
                    hour: '2-digit', 
                    minute: '2-digit' 
                  });
                }}
              />
              <Line 
                type="monotone" 
                dataKey="probe1" 
                stroke="#fdba74" 
                strokeWidth={1.5} 
                dot={false}
                name={probe1.label}
              />
              <Line 
                type="monotone" 
                dataKey="probe2" 
                stroke="#a1a1aa" 
                strokeWidth={1.5} 
                dot={false}
                name={probe2.label}
              />
              <Line 
                type="monotone" 
                dataKey="probe3" 
                stroke="#fb923c" 
                strokeWidth={1.5} 
                dot={false}
                name={probe3.label}
              />
              <Line 
                type="monotone" 
                dataKey="probe4" 
                stroke="#78716c" 
                strokeWidth={1.5} 
                dot={false}
                name={probe4.label}
              />
            </LineChart>
          </ResponsiveContainer>
        </div>
      </div>
    </div>
  );
};
