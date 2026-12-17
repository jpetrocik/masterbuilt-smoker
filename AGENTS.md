# AGENTS.md

This document contains information for agentic coding agents operating in this repository.

## Project Overview

This is a multitenant smoker telemetry project consisting of:
- **Frontend (`www/`)**: React PWA with TypeScript/Vite (Tailwind CSS, Zustand, Recharts)
- **Backend (`server/`)**: TypeScript/Node.js server with SQLite, MQTT, and WebSocket
- **Firmware (`firmware/`)**: ESP32 firmware (PlatformIO/C++)
- **Simulator (`simulator/`)**: Node.js MQTT simulator for testing

## Build/Lint/Test Commands

### Frontend (React PWA)
Located in `/www`.

*   **Build**: `npm run build` (Compiles TypeScript and builds PWA)
*   **Dev**: `npm run dev` (Starts Vite dev server)
*   **Lint**: `npm run lint` (Runs ESLint)

### Server (TypeScript/Node.js)
Located in `/server`.

*   **Build**: `npm run build` (Compiles TypeScript to `dist/`)
*   **Start**: `npm start` (Runs compiled JS from `dist/`)
*   **Dev**: `npm run dev` (Runs `src/index.ts` with `ts-node-dev`)
*   **Lint**: `npm run lint` (Runs ESLint on `src/**/*.ts`)

*Note: No tests were found in the `server/tests/` directory.*

### Firmware (ESP32/C++)
Located in `/firmware`.

*   **Build**: `pio run` (Uses PlatformIO)
*   **Upload**: `pio run --target upload`
*   **Monitor**: `pio device monitor`
*   **Test**: `pio test` (Runs PlatformIO unit tests)
    *   **Single Test**: `pio test --filter "<test_name>"` (Runs a specific test by name)

### Simulator (Node.js)
Located in `/simulator`.

*   **Start**: `npm start` (Runs the simulator)
*   **Dev**: `npm run dev` (Runs the simulator)

*Note: No build, lint, or test scripts are defined for the simulator.*

## Code Style Guidelines

### General
*   **Root Directory**: Project contains server, frontend, firmware, and simulator code.
*   **EditorConfig**: Check for `.editorconfig` (if present) for indentation rules.

### Server (TypeScript)

*   **Formatting**: Prettier is not explicitly configured. Standard TypeScript formatting applies (2 spaces indentation).
*   **Linting**: ESLint with `@typescript-eslint/recommended`.
*   **Imports**:
    *   Use absolute imports for internal modules (e.g., `import { foo } from 'src/utils/foo'`).
    *   Group imports: external modules first (e.g., `express`, `cors`), then internal modules (e.g., `./routes`).
*   **Types**:
    *   Use explicit types for function arguments and return values.
    *   Use interfaces for object shapes (e.g., `SmokerTelemetryPayload` in `src/types/index.ts`).
    *   Avoid `any` unless strictly necessary (prefer `unknown`).
*   **Error Handling**:
    *   Use `try-catch` blocks for async operations and external API calls.
    *   Use a consistent error logging approach, preferably with a dedicated logging utility.
    *   For Express routes, use a centralized error handling middleware.
*   **Naming Conventions**:
    *   `camelCase` for variables and functions.
    *   `PascalCase` for types and classes.
    *   `UPPER_SNAKE_CASE` for constants.
*   **Data Transformation**: Be aware that data from the database may be in `snake_case` and might need to be transformed to `camelCase` before being sent to the frontend.

### Firmware (C++)

*   **Formatting**: 2 spaces indentation (based on `main.cpp`).
*   **Naming Conventions**:
    *   `camelCase` for variables and functions.
    *   `PascalCase` for classes/types.
    *   `UPPER_SNAKE_CASE` for constants and macros.
*   **Includes**: Order includes by relevance (Arduino.h first, then libraries, then local headers).
*   **Error Handling**:
    *   Use `debug.h` for logging errors and debugging information.
    *   Check return values of functions and handle potential errors.
    *   Use assertions for validating preconditions and assumptions.

## Cursor/Copilot Rules

No specific Cursor or Copilot configuration files were found in the repository root. If they exist in a nested directory, they are not currently tracked.
