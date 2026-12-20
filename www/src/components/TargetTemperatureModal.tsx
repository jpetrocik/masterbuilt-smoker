import { useState } from 'react';
import type { TemperatureUnit } from '../lib/api';
import type { TargetRange } from '../lib/temperature';
import { TemperatureStepper } from './TemperatureStepper';

interface TargetTemperatureModalProps {
  isOpen: boolean;
  onClose: () => void;
  onSave: (newTarget: number) => void;
  title: string;
  currentTarget: number;
  unit: TemperatureUnit;
  targetRange: TargetRange;
}

export const TargetTemperatureModal = ({
  isOpen,
  onClose,
  onSave,
  title,
  currentTarget,
  unit,
  targetRange
}: TargetTemperatureModalProps) => {
  const [tempVal, setTempState] = useState(currentTarget);

  // Valid targets are 0 (off / no target) or targetRange.min..max. Stepping
  // below the minimum goes to 0, and stepping up from 0 goes to the minimum.
  const stepTarget = (fromTarget: number, step: number): number => {
    if (fromTarget === 0) {
      return step > 0 ? targetRange.min : 0;
    }
    const steppedTarget = fromTarget + step;
    if (steppedTarget < targetRange.min) {
      return step < 0 ? 0 : targetRange.min;
    }
    return Math.min(targetRange.max, steppedTarget);
  };

  // A typed value can pass through numbers below the minimum ("2" on the way to
  // "225"), so typing only caps it; Ok raises 1..min-1 to the minimum.
  const typedTarget = (typedValue: number): number =>
    Math.max(0, Math.min(targetRange.max, Math.round(typedValue) || 0));

  const savedTarget = (target: number): number =>
    target === 0 ? 0 : Math.max(targetRange.min, target);

  if (!isOpen) return null;


  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm p-4">
      <div className="relative w-full max-w-sm rounded-2xl bg-gray-800 p-6 shadow-2xl border border-gray-700">
        
        <h3 className="text-2xl font-bold text-white text-center mb-6">
          {title}
        </h3>

        <div className="mb-8">
          <TemperatureStepper
            temperature={tempVal}
            unit={unit}
            onStep={step => setTempState(prev => stepTarget(prev, step))}
            onType={typedValue => setTempState(typedTarget(typedValue))}
          />
        </div>

        <div className="flex gap-3">
          <button 
            onClick={onClose}
            className="flex-1 rounded-xl bg-gray-700 py-3 text-lg font-bold text-white active:bg-gray-600"
          >
            Cancel
          </button>
          <button 
            onClick={() => {
              onSave(savedTarget(tempVal));
              onClose();
            }}
            className="flex-1 rounded-xl bg-orange-600 py-3 text-lg font-bold text-white active:bg-orange-700"
          >
            Ok
          </button>
        </div>
      </div>
    </div>
  );
};