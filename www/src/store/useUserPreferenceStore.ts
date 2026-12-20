import { create } from 'zustand';
import { persist } from 'zustand/middleware';
import type { TemperatureUnit } from '../lib/api';

interface UserPreferenceState {
  carouselIndex: number;
  selectedSmokerId: string | null;
  // No UI yet: set "displayUnit" in the 'user-preferences' localStorage entry to change it.
  displayUnit: TemperatureUnit;
  setCarouselIndex: (index: number) => void;
  setSelectedSmokerId: (id: string | null) => void;
  setDisplayUnit: (unit: TemperatureUnit) => void;
}

export const useUserPreferenceStore = create<UserPreferenceState>()(
  persist(
    (set) => ({
      carouselIndex: 0,
      selectedSmokerId: null,
      displayUnit: 'F',
      setCarouselIndex: (index: number) => set({ carouselIndex: index }),
      setSelectedSmokerId: (id: string | null) => set({ selectedSmokerId: id }),
      setDisplayUnit: (unit: TemperatureUnit) => set({ displayUnit: unit }),
    }),
    {
      name: 'user-preferences',
      // localStorage is edited by hand for now, so anything but 'C' falls back to 'F'
      merge: (persistedState, currentState) => {
        const persisted = (
          persistedState !== null && typeof persistedState === 'object' && !Array.isArray(persistedState)
            ? persistedState
            : {}
        ) as Partial<UserPreferenceState>;
        return {
          ...currentState,
          ...persisted,
          displayUnit: persisted.displayUnit === 'C' ? 'C' : 'F',
        };
      },
    }
  )
);
