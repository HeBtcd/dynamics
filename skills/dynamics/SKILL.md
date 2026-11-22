---
name: dynamics
description: Second-order spring-damper dynamics filter and phase-space rest detector with matching Rust, C#, TypeScript, and C++ implementations and shared conformance vectors.
---

# Dynamics

Discrete-time second-order dynamics filter (`step` / `Step`) and phase-space rest detector (`try_stop` / `TryStop` / `tryStop`) implemented identically across Rust, C#, TypeScript, and C++ and verified against `vectors.json`.

## Repository Layout

- `vectors.json`: Shared conformance test suite (`def_validity_cases`, `precision_validity_cases`, `step_cases`, `try_stop_cases`, `trajectory_cases`).
- `rust/`: Crate `dynamics` (`Cargo.toml`, `src/lib.rs`, `tests/conformance.rs`).
- `csharp/`: Class library (`src/Dynamics.csproj`, namespace `Dynamics`) and console conformance runner (`tests/Dynamics.Tests.csproj`, `tests/Program.cs`).
- `ts/`: Private ESM package (`package.json`, `src/index.ts`, `test/conformance.test.ts`).
- `cpp/`: Header-only CMake interface library (`CMakeLists.txt`, `include/dynamics/dynamics.hpp`) and standalone conformance runner (`tests/conformance.cpp`).

## Shared Semantics & Validity Rules

### Types & Validity

- **`DynamicsDef`** (`frequency`, `damping`, `response`):
  - Valid iff all three values are finite (`!NaN && !Infinity`), `frequency >= 0.0`, and `damping >= 0.0`.
  - `response` may be negative, zero, or positive.
  - `-0.0` is valid for all three fields (`-0.0 >= 0.0` is `true`).
- **`DynamicsState`** (`value`, `velocity`):
  - Represents both the filter state and the target `input` state. Has no separate validity method; finiteness is checked in `step` and `try_stop` / `TryStop` / `tryStop`.
- **`DynamicsPrecision`** (`maximum_error` / `MaximumError` / `maximumError`):
  - Valid iff finite and strictly `> 0.0` (`0.0`, `-0.0`, negative values, `NaN`, and `±Infinity` are invalid).

### Integration (`step` / `DynamicsFilter.Step`)

Given `(input, state, def, dt)`:

1. **Invalid-input guard**: If `dt` is non-finite or `dt <= 0.0`, `!def.is_valid()`, or any field of `input` or `state` is non-finite, return `state` unchanged (preserving exact bit representation).
2. **Zero-frequency coasting** (`frequency == 0.0`): Return `{ value: state.value + state.velocity * dt, velocity: state.velocity }`. Ignores `input`, `damping`, and `response`.
3. **Equilibrium shortcut** (`frequency > 0.0`): If `input.value == state.value && input.velocity == 0.0 && state.velocity == 0.0`, return `state` unchanged.
4. **Semi-implicit Euler step** (`frequency > 0.0`):
   - `omega = 2.0 * pi * frequency`
   - `k1 = 2.0 * damping / omega`
   - `k2 = 1.0 / (omega * omega)`
   - `k2_stable = max(k2, max(dt * (dt + k1) * 0.5, dt * k1))`
   - `k3 = response * damping / omega`
   - `value = state.value + dt * state.velocity`
   - `velocity = state.velocity + dt * (input.value + k3 * input.velocity - value - k1 * state.velocity) / k2_stable`
   - Return `{ value, velocity }`. (Note: `velocity` uses the newly computed `value`.)

### Rest Detection (`try_stop` / `DynamicsRest.TryStop` / `tryStop`)

Given `(state, target, def, precision)`:

1. **Invalid-input guard**: If `!precision.is_valid()`, `!def.is_valid()`, `target` is non-finite, or any field of `state` is non-finite, return `(false, state)` unchanged (preserving exact bit representation).
2. **Exact rest**: `error = state.value - target`; `stopped = (error == 0.0 && state.velocity == 0.0)`.
3. **Zero-frequency rest** (`!stopped && frequency == 0.0`): `stopped = (state.velocity == 0.0 && abs(error) <= maximum_error)`.
4. **Positive-frequency rest** (`!stopped && frequency > 0.0`):
   - `omega = 2.0 * pi * frequency`
   - `x = abs(error) / maximum_error`
   - `y = abs(state.velocity / omega) / maximum_error`
   - `stopped = (x <= 1.0 && y <= 1.0 && x * x + y * y <= 1.0)`
   - Independent of `damping` and `response`.
5. **Output**:
   - If `stopped` is `true`, return `stopped = true` and snapped state `{ value: target, velocity: 0.0 }`.
   - If `stopped` is `false`, return `stopped = false` and `state` unchanged.

## Language APIs & Commands

### Rust (`rust/`)

- Crate: `dynamics` (`publish = false`); features: `default = []`, `serde = ["dep:serde"]`.
- Exports in `dynamics` (`rust/src/lib.rs`):
  - `pub struct DynamicsDef { pub frequency: f64, pub damping: f64, pub response: f64 }` (`Debug, Clone, Copy, PartialEq`) — `pub fn is_valid(&self) -> bool`
  - `pub struct DynamicsState { pub value: f64, pub velocity: f64 }` (`Debug, Clone, Copy, Default, PartialEq`)
  - `pub struct DynamicsPrecision { pub maximum_error: f64 }` (`Debug, Clone, Copy, PartialEq`) — `pub fn is_valid(&self) -> bool`
  - When `feature = "serde"` is enabled, all three structs derive `serde::Serialize, serde::Deserialize` with `#[serde(deny_unknown_fields)]` and exact snake_case field names (no `#[serde(default)]`; missing or extra fields fail deserialization).
  - `pub fn step(input: DynamicsState, state: DynamicsState, def: DynamicsDef, dt: f64) -> DynamicsState`
  - `pub fn try_stop(state: DynamicsState, target: f64, def: DynamicsDef, precision: DynamicsPrecision) -> (bool, DynamicsState)`
- Build & test (from `rust/`):
  - `cargo build` / `cargo build --features serde`
  - `cargo test`
  - `cargo test --features serde`

### C# (`csharp/`)

- Project: `csharp/src/Dynamics.csproj` (`Nullable=enable`, `ImplicitUsings=disable`, `TreatWarningsAsErrors=true`).
- Namespace: `Dynamics`
  - `public readonly struct DynamicsDef` (`src/DynamicsDef.cs`):
    - Fields: `public readonly double Frequency;`, `public readonly double Damping;`, `public readonly double Response;`
    - Constructor: `public DynamicsDef(double frequency, double damping, double response)`
    - Method: `public bool IsValid()`
  - `public readonly struct DynamicsState` (`src/DynamicsState.cs`):
    - Fields: `public readonly double Value;`, `public readonly double Velocity;`
    - Constructor: `public DynamicsState(double value, double velocity)`
  - `public readonly struct DynamicsPrecision` (`src/DynamicsPrecision.cs`):
    - Field: `public readonly double MaximumError;`
    - Constructor: `public DynamicsPrecision(double maximumError)`
    - Method: `public bool IsValid()`
  - `public static class DynamicsFilter` (`src/DynamicsFilter.cs`):
    - `public static DynamicsState Step(in DynamicsState input, in DynamicsState state, in DynamicsDef def, double dt)`
  - `public static class DynamicsRest` (`src/DynamicsRest.cs`):
    - `public static bool TryStop(in DynamicsState state, double target, in DynamicsDef def, in DynamicsPrecision precision, out DynamicsState result)`
- Build & test (from repo root):
  - `dotnet build csharp/src/Dynamics.csproj`
  - `dotnet run --project csharp/tests/Dynamics.Tests.csproj` (exits `0` on pass, `1` on failure; locates `vectors.json` by walking up from `AppContext.BaseDirectory` or current working directory)

### TypeScript (`ts/`)

- Package: `ts/package.json` (`"name": "dynamics"`, `"private": true`, `"type": "module"`, `"exports": "./src/index.ts"`, zero dependencies, no build step).
- Exports in `ts/src/index.ts`:
  - `export interface DynamicsDef { readonly frequency: number; readonly damping: number; readonly response: number; }`
  - `export interface DynamicsState { readonly value: number; readonly velocity: number; }`
  - `export interface DynamicsPrecision { readonly maximumError: number; }` (Note: camelCase `maximumError`, unlike `maximum_error` in `vectors.json`.)
  - `export interface TryStopResult { readonly stopped: boolean; readonly state: DynamicsState; }`
  - `export function isValidDef(def: DynamicsDef): boolean`
  - `export function isValidPrecision(precision: DynamicsPrecision): boolean`
  - `export function step(input: DynamicsState, state: DynamicsState, def: DynamicsDef, dt: number): DynamicsState`
  - `export function tryStop(state: DynamicsState, target: number, def: DynamicsDef, precision: DynamicsPrecision): TryStopResult`
- Test (from `ts/`):
  - `node --test test/conformance.test.ts`

### C++ (`cpp/`)

- CMake `INTERFACE` library target `dynamics` (`cpp/CMakeLists.txt`) exposing `cpp/include` (`#include "dynamics/dynamics.hpp"`), header-only with zero external dependencies.
- Namespace: `dynamics` (`cpp/include/dynamics/dynamics.hpp`):
  - Constants: `inline constexpr double kPi`, `inline constexpr double kTwoPi`
  - `struct DynamicsDef { double frequency; double damping; double response; bool is_valid() const noexcept; }`
  - `struct DynamicsState { double value; double velocity; }`
  - `struct DynamicsPrecision { double maximum_error; bool is_valid() const noexcept; }`
  - `struct TryStopResult { bool stopped; DynamicsState state; }`
  - `inline DynamicsState step(const DynamicsState& input, const DynamicsState& state, const DynamicsDef& def, double dt) noexcept`
  - `inline TryStopResult try_stop(const DynamicsState& state, double target, const DynamicsDef& def, const DynamicsPrecision& precision) noexcept`
- Build & test (from repo root):
  - `cmake -S cpp -B cpp/build`
  - `cmake --build cpp/build --config Release`
  - `ctest --test-dir cpp/build -C Release --output-on-failure` (runs `dynamics_conformance`, compiled with `/W4 /WX /permissive-` on MSVC or `-Wall -Wextra -Wpedantic -Werror` otherwise; locates `vectors.json` via `DYNAMICS_VECTORS_PATH` or walking up from current working directory)

## Conformance Vectors (`vectors.json`)

All four test suites load `vectors.json`, assert every array is non-empty, and verify finite outputs within `1e-12` (`abs(actual - expected) <= 1e-12` and finite `actual`):

- `def_validity_cases`: `{ name, def: { frequency, damping, response }, expected_valid }`
- `precision_validity_cases`: `{ name, precision: { maximum_error }, expected_valid }`
- `step_cases`: `{ name, input: { value, velocity }, state: { value, velocity }, def: { frequency, damping, response }, dt, expected: { value, velocity } }`
- `try_stop_cases`: `{ name, state: { value, velocity }, target, def: { frequency, damping, response }, precision: { maximum_error }, expected_stopped, expected_state: { value, velocity } }`
- `trajectory_cases`: `{ name, def, initial_state: { value, velocity }, precision: { maximum_error }, stop_target, steps: [{ input, dt, expected_state, expected_stopped }], expected_final_stopped, expected_final_state }`
  - Runner sequence: start with `state = initial_state`; for each entry in `steps`, set `state = step(step.input, state, def, step.dt)`, assert `state` matches `step.expected_state`, and assert `try_stop` returns `step.expected_stopped` **without** replacing `state` with the snapped output between steps; after all steps, assert `try_stop(state, stop_target, def, precision)` matches `expected_final_stopped` and `expected_final_state`.

Non-finite (`NaN`, `±Infinity`) and `-0.0` bit-identity checks (`to_bits` in Rust, `BitConverter.DoubleToInt64Bits` in C#, `Object.is` in TypeScript, `std::memcmp` in C++) live directly in `rust/tests/conformance.rs`, `csharp/tests/Program.cs`, `ts/test/conformance.test.ts`, and `cpp/tests/conformance.cpp` because JSON cannot represent those values.

When editing any implementation or adding vectors to `vectors.json`, verify all suites pass:

- `cargo test` (in `rust/`)
- `cargo test --features serde` (in `rust/`)
- `dotnet run --project csharp/tests/Dynamics.Tests.csproj` (from repo root)
- `node --test test/conformance.test.ts` (in `ts/`)
- `cmake -S cpp -B cpp/build`, `cmake --build cpp/build --config Release`, and `ctest --test-dir cpp/build -C Release --output-on-failure` (from repo root)
