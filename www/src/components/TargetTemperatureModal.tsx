import { useState, useRef } from 'react';
import { useLongPress } from '../lib/useLongPress';
import type { TemperatureUnit } from '../lib/api';
import type { TargetRange } from '../lib/temperatureLimits';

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
  const decreaseRef = useRef<HTMLButtonElement>(null);
  const increaseRef = useRef<HTMLButtonElement>(null);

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

  const decreaseHandlers = useLongPress(decreaseRef, {
    onClick: () => setTempState(prev => stepTarget(prev, -1)),
    onLongPress: () => setTempState(prev => stepTarget(prev, -5)),
  });

  const increaseHandlers = useLongPress(increaseRef, {
    onClick: () => setTempState(prev => stepTarget(prev, 1)),
    onLongPress: () => setTempState(prev => stepTarget(prev, 5)),
  });

  if (!isOpen) return null;


  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm p-4">
      <div className="relative w-full max-w-sm rounded-2xl bg-gray-800 p-6 shadow-2xl border border-gray-700">
        
        <h3 className="text-2xl font-bold text-white text-center mb-6">
          {title}
        </h3>

        <div className="flex items-center justify-center gap-4 mb-8">
          {/* Quick Decrease */}
          <button 
            ref={decreaseRef}
            {...decreaseHandlers}
            className="h-16 w-16 rounded-full bg-gray-700 text-2xl font-bold text-white active:bg-gray-600 transition-colors select-none"
          >
            -
          </button>

          {/* MAIN INPUT */}
          <div className="flex w-40 items-center rounded-xl border-2 border-gray-700 bg-gray-900 pr-4 focus-within:border-orange-500">
            <input 
              type="number" 
              inputMode="numeric"
              value={tempVal}
              onChange={(e) => setTempState(typedTarget(Number(e.target.value)))}
              // The crazy bracket classes at the end hide the default browser spinner arrows
              className="w-full bg-transparent py-4 text-right text-5xl font-black text-orange-500 focus:outline-none [appearance:textfield] [&::-webkit-inner-spin-button]:appearance-none [&::-webkit-outer-spin-button]:appearance-none"
            />
            <span className="ml-2 text-2xl font-bold text-gray-400">
              °{unit}
            </span>
          </div>

          {/* Quick Increase */}
          <button 
            ref={increaseRef}
            {...increaseHandlers}
            className="h-16 w-16 rounded-full bg-gray-700 text-2xl font-bold text-white active:bg-gray-600 transition-colors select-none"
          >
            +
          </button>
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