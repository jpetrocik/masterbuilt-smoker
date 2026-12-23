import { useState } from 'react';
import type { TemperatureUnit } from '../lib/api';
import type { TargetRange } from '../lib/temperature';
import { cn } from '../lib/utils';
import { TemperatureStepper } from './TemperatureStepper';

export interface AutoHoldProbeOption {
  probeNumber: number;
  label: string;
  hasTarget: boolean;
}

interface AutoHoldModalProps {
  isOpen: boolean;
  onClose: () => void;
  onSave: (holdProbe: number, holdTemp: number) => void; // holdTemp in whole display degrees
  onTurnOff: () => void;
  probes: AutoHoldProbeOption[];
  currentProbe: number; // 0 when off
  currentTemp: number; // whole display degrees
  isOn: boolean; // armed or active, so there is something to turn off
  isActive: boolean; // coasting or holding: only the temperature can change
  isCoasting: boolean; // active, cooling down before holding
  unit: TemperatureUnit;
  tempRange: TargetRange;
}

// Arms, edits or turns off Auto-Hold: once the chosen probe reaches its target the
// smoker cools down, then holds at the hold temperature.
export const AutoHoldModal = ({
  isOpen,
  onClose,
  onSave,
  onTurnOff,
  probes,
  currentProbe,
  currentTemp,
  isOn,
  isActive,
  isCoasting,
  unit,
  tempRange,
}: AutoHoldModalProps) => {
  const [holdProbe, setHoldProbe] = useState(currentProbe || 1);
  const [holdTemp, setHoldTemp] = useState(currentTemp);

  // Hold temperatures stay inside tempRange; a typed value is only capped, as it can
  // pass through numbers below the minimum on the way, and Save raises it.
  const steppedTemp = (fromTemp: number, step: number): number =>
    Math.max(tempRange.min, Math.min(tempRange.max, fromTemp + step));
  const typedTemp = (typedValue: number): number =>
    Math.max(0, Math.min(tempRange.max, Math.round(typedValue) || 0));

  if (!isOpen) return null;

  const selectedProbe = probes.find(probe => probe.probeNumber === holdProbe);
  // While active the probe has done its job: its target may since have been cleared
  const canSave = isActive || (selectedProbe?.hasTarget ?? false);

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm p-4">
      <div className="relative w-full max-w-sm rounded-2xl bg-gray-800 p-6 shadow-2xl border border-gray-700">
        <h3 className="text-2xl font-bold text-white text-center mb-2">
          Auto-Hold
        </h3>
        <p className="text-sm text-gray-400 text-center mb-6">
          When the probe reaches its target, the smoker cools down, then holds at the hold temperature.
        </p>

        {isActive ? (
          <p className="mb-6 text-sm text-orange-400 text-center truncate">
            {isCoasting ? 'Cooling down' : 'Holding'}: {selectedProbe?.label} reached its target
          </p>
        ) : (
          <>
            <div className="grid grid-cols-2 gap-2 mb-2">
              {probes.map(probe => (
                <button
                  key={probe.probeNumber}
                  onClick={() => setHoldProbe(probe.probeNumber)}
                  className={cn(
                    'rounded-xl py-2 px-3 text-sm font-semibold truncate',
                    probe.probeNumber === holdProbe ? 'bg-orange-600 text-white' : 'bg-gray-700 text-gray-200'
                  )}
                >
                  {probe.label}
                </button>
              ))}
            </div>
            <div className="h-5 mb-4 text-sm text-amber-400 text-center">
              {!canSave && 'Set a target on this probe first'}
            </div>
          </>
        )}

        <div className="mb-8">
          <TemperatureStepper
            temperature={holdTemp}
            unit={unit}
            onStep={step => setHoldTemp(prev => steppedTemp(prev, step))}
            onType={typedValue => setHoldTemp(typedTemp(typedValue))}
          />
        </div>

        <div className="flex gap-3">
          <button
            onClick={onClose}
            className="flex-1 rounded-xl bg-gray-700 py-3 text-lg font-bold text-white active:bg-gray-600"
          >
            Cancel
          </button>
          {isOn && (
            <button
              onClick={() => {
                onTurnOff();
                onClose();
              }}
              className="flex-1 rounded-xl bg-gray-700 py-3 text-lg font-bold text-white active:bg-gray-600"
            >
              Turn off
            </button>
          )}
          <button
            disabled={!canSave}
            onClick={() => {
              onSave(holdProbe, Math.max(tempRange.min, holdTemp));
              onClose();
            }}
            className="flex-1 rounded-xl bg-orange-600 py-3 text-lg font-bold text-white active:bg-orange-700 disabled:opacity-40"
          >
            Save
          </button>
        </div>
      </div>
    </div>
  );
};
