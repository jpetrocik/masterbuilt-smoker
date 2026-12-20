import { useRef } from 'react';
import { useLongPress } from '../lib/useLongPress';
import type { TemperatureUnit } from '../lib/api';

interface TemperatureStepperProps {
  temperature: number; // whole display degrees
  unit: TemperatureUnit;
  // Steps of 1, and 5 on a long press; negative steps down. The caller applies its range.
  onStep: (step: number) => void;
  // A typed number; the caller applies its range.
  onType: (typedTemperature: number) => void;
}

// A temperature in display degrees with - and + buttons and a number input.
export const TemperatureStepper = ({ temperature, unit, onStep, onType }: TemperatureStepperProps) => {
  const decreaseRef = useRef<HTMLButtonElement>(null);
  const increaseRef = useRef<HTMLButtonElement>(null);

  const decreaseHandlers = useLongPress(decreaseRef, {
    onClick: () => onStep(-1),
    onLongPress: () => onStep(-5),
  });

  const increaseHandlers = useLongPress(increaseRef, {
    onClick: () => onStep(1),
    onLongPress: () => onStep(5),
  });

  return (
    <div className="flex items-center justify-center gap-4">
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
          value={temperature}
          onChange={(e) => onType(Number(e.target.value))}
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
  );
};
