---
name: dynamics
description: Orthogonal 3-atom second-order spring-damper dynamics filter (velocity kick, closed-form analytical step, and phase-space try_stop rest detector) with matching Rust, C#, TypeScript, and C++ implementations and shared conformance vectors.
---

# Dynamics

Second-order spring-damper dynamics filter (`kick` / `Kick`, closed-form analytical `step` / `Step`) and phase-space rest detector (`try_stop` / `TryStop` / `tryStop`) implemented identically across Rust, C#, TypeScript, and C++ and verified against `vectors.json`.

## Repository Layout

- `vectors.json`: Shared conformance test suite (`def_validity_cases`, `precision_validity_cases`, `kick_cases`, `step_cases`, `try_stop_cases`, `trajectory_cases`).
- `rust/`: Crate `dynamics` (`Cargo.toml`, `src/lib.rs`, `tests/conformance.rs`).
- `csharp/`: Class library (`src/Dynamics.csproj`, namespace `Dynamics`: `DynamicsDef.cs`, `DynamicsState.cs`, `DynamicsPrecision.cs`, `DynamicsFilter.cs`, `DynamicsRest.cs`) and console conformance runner (`tests/Dynamics.Tests.csproj`, `tests/Program.cs`).
- `ts/`: Private ESM package (`package.json`, `src/index.ts`, `test/conformance.test.ts`).
- `cpp/`: Header-only CMake `INTERFACE` library (`CMakeLists.txt`, `include/dynamics/dynamics.hpp`) and standalone conformance runner (`tests/conformance.cpp`).

## Shared Semantics & Validity Rules

### Types & Validity

- **`DynamicsDef`** (`frequency`, `damping`, `response`; PascalCase in C#: `Frequency`, `Damping`, `Response`):
  - Valid iff all three values are finite (`!NaN && !Infinity`), `frequency >= 0.0`, and `damping >= 0.0`.
  - `response` may be negative, zero, or positive.
  - `-0.0` is valid for all three fields (`-0.0 >= 0.0` is `true`).
- **`DynamicsState`** (`value`, `velocity`; PascalCase in C#: `Value`, `Velocity`):
  - Represents both the filter state and the target `input` state. Has no separate validity method; finiteness is checked by `kick` / `Kick`, `step` / `Step`, and `try_stop` / `TryStop` / `tryStop`.
- **`DynamicsPrecision`** (`maximum_error` in Rust/C++, `MaximumError` in C#, `maximumError` in TypeScript):
  - Valid iff finite and strictly `> 0.0` (`0.0`, `-0.0`, negative values, `NaN`, and `±Infinity` are invalid).

### Target-Jump Velocity Impulse (`kick` / `DynamicsFilter.Kick` / `kick`)

Given `(state, delta_target, def)` (`deltaTarget` in C# and TypeScript):

1. **Invalid-input guard**: If `!def.is_valid()`, `delta_target` is non-finite, or any field of `state` is non-finite, return `state` unchanged (preserving exact bit representation).
2. **No-op shortcut**: If `frequency == 0.0 || delta_target == 0.0`, return `state` unchanged (preserving exact bit representation).
3. **Instantaneous velocity jump** (`frequency > 0.0 && delta_target != 0.0`):
   - `omega = 2.0 * pi * frequency`
   - `dv = response * damping * omega * delta_target`
   - Return `{ value: state.value, velocity: state.velocity + dv }`. (`value` preserves `state.value`; only `velocity` shifts by `dv`.)

### Closed-Form Analytical Integration (`step` / `DynamicsFilter.Step` / `step`)

Given `(input, state, def, dt)`:

1. **Invalid-input guard**: If `dt` is non-finite or `dt <= 0.0`, `!def.is_valid()`, or any field of `input` or `state` is non-finite, return `state` unchanged (preserving exact bit representation).
2. **Zero-frequency coasting** (`frequency == 0.0`): Return `{ value: state.value + state.velocity * dt, velocity: state.velocity }`. Ignores `input`, `damping`, and `response`.
3. **Closed-form analytical step** (`frequency > 0.0`, assuming constant `input.velocity` over `[0, dt]`):
   - `omega = 2.0 * pi * frequency`
   - `k1 = 2.0 * damping / omega`
   - `k3 = response * damping / omega`
   - `yp0 = input.value + (k3 - k1) * input.velocity`
   - `yp_dt = input.value + input.velocity * dt + (k3 - k1) * input.velocity`
   - `z0 = state.value - yp0`
   - `v0 = state.velocity - input.velocity`
   - **Particular-solution shortcut**: If `z0 == 0.0 && v0 == 0.0`, return `{ value: yp_dt, velocity: input.velocity }`.
   - Otherwise, let `alpha = damping * omega` and compute transient `(z, vz)` by damping regime:
     - **Underdamped** (`damping < 1.0`):
       - `omega_d = omega * sqrt(1.0 - damping * damping)`
       - `theta = omega_d * dt`
       - `e = exp(-alpha * dt)`
       - `c = cos(theta)`
       - `sinc_dt = dt * (1.0 - t2 / 6.0 + (t2 * t2) / 120.0)` with `t2 = theta * theta` when `theta < 1e-4`, else `sin(theta) / omega_d`
       - `z = e * (z0 * c + (v0 + alpha * z0) * sinc_dt)`
       - `vz = e * (v0 * c - (alpha * v0 + omega * omega * z0) * sinc_dt)`
     - **Critically damped** (`damping == 1.0`):
       - `e = exp(-omega * dt)`
       - `z = e * (z0 + (v0 + omega * z0) * dt)`
       - `vz = e * (v0 - omega * (v0 + omega * z0) * dt)`
     - **Overdamped** (`damping > 1.0`):
       - `s = damping` when `damping > 1e8`, else `sqrt(damping * damping - 1.0)`
       - `omega_h = omega * s`
       - `denom = alpha + omega_h`
       - `r2 = -denom`
       - `r1 = -(omega * omega) / denom`
       - `e1 = exp(r1 * dt)`
       - `u = -2.0 * omega_h * dt`
       - `phi1 = dt * e1` when `u == 0.0`, else `-e1 * expm1(u) / (2.0 * omega_h)`
       - `z = z0 * e1 + (v0 - r1 * z0) * phi1`
       - `vz = v0 * e1 + (r2 * v0 - omega * omega * z0) * phi1`
   - Return `{ value: yp_dt + z, velocity: input.velocity + vz }`.

### Phase-Space Rest Detection (`try_stop` / `DynamicsRest.TryStop` / `tryStop`)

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
- Exports in `rust/src/lib.rs`:
  - `pub struct DynamicsDef { pub frequency: f64, pub damping: f64, pub response: f64 }` (`Debug, Clone, Copy, PartialEq`) — `pub fn is_valid(&self) -> bool`
  - `pub struct DynamicsState { pub value: f64, pub velocity: f64 }` (`Debug, Clone, Copy, Default, PartialEq`)
  - `pub struct DynamicsPrecision { pub maximum_error: f64 }` (`Debug, Clone, Copy, PartialEq`) — `pub fn is_valid(&self) -> bool`
  - When `feature = "serde"` is enabled, all three structs derive `serde::Serialize, serde::Deserialize` with `#[serde(deny_unknown_fields)]` and exact snake_case field names (no `#[serde(default)]`; missing or extra fields fail deserialization).
  - `pub fn kick(state: DynamicsState, delta_target: f64, def: DynamicsDef) -> DynamicsState`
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
    - `public static DynamicsState Kick(in DynamicsState state, double deltaTarget, in DynamicsDef def)`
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
  - `export interface DynamicsPrecision { readonly maximumError: number; }` (camelCase `maximumError`, unlike `maximum_error` in `vectors.json`)
  - `export interface TryStopResult { readonly stopped: boolean; readonly state: DynamicsState; }`
  - `export function isValidDef(def: DynamicsDef): boolean`
  - `export function isValidPrecision(precision: DynamicsPrecision): boolean`
  - `export function kick(state: DynamicsState, deltaTarget: number, def: DynamicsDef): DynamicsState`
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
  - `inline DynamicsState kick(const DynamicsState& state, double delta_target, const DynamicsDef& def) noexcept`
  - `inline DynamicsState step(const DynamicsState& input, const DynamicsState& state, const DynamicsDef& def, double dt) noexcept`
  - `inline TryStopResult try_stop(const DynamicsState& state, double target, const DynamicsDef& def, const DynamicsPrecision& precision) noexcept`
- Build & test (from repo root):
  - `cmake -S cpp -B cpp/build`
  - `cmake --build cpp/build --config Release`
  - `ctest --test-dir cpp/build -C Release --output-on-failure` (runs `dynamics_conformance`, compiled with `/W4 /WX /permissive-` on MSVC or `-Wall -Wextra -Wpedantic -Werror` otherwise; locates `vectors.json` via `DYNAMICS_VECTORS_PATH` or walking up from current working directory)

## Conformance Vectors (`vectors.json`) & Property/Edge Tests

All four test runners (`rust/tests/conformance.rs`, `csharp/tests/Program.cs`, `ts/test/conformance.test.ts`, `cpp/tests/conformance.cpp`) load `vectors.json`, assert every array is non-empty, and verify finite outputs within `1e-12` (`abs(actual - expected) <= 1e-12` and finite `actual`):

- `def_validity_cases`: `{ name, def: { frequency, damping, response }, expected_valid }`
- `precision_validity_cases`: `{ name, precision: { maximum_error }, expected_valid }`
- `kick_cases`: `{ name, state: { value, velocity }, delta_target, def: { frequency, damping, response }, expected: { value, velocity } }`
- `step_cases`: `{ name, input: { value, velocity }, state: { value, velocity }, def: { frequency, damping, response }, dt, expected: { value, velocity } }`
- `try_stop_cases`: `{ name, state: { value, velocity }, target, def: { frequency, damping, response }, precision: { maximum_error }, expected_stopped, expected_state: { value, velocity } }`
- `trajectory_cases`: `{ name, def, initial_state: { value, velocity }, precision: { maximum_error }, stop_target, steps: [{ delta_target, input: { value, velocity }, dt, expected_after_kick: { value, velocity }, expected_state: { value, velocity }, expected_stopped }], expected_final_stopped, expected_final_state: { value, velocity } }`
  - Runner sequence: start with `state = initial_state`; for each entry in `steps`, set `state = kick(state, step.delta_target, def)` and assert `state` matches `step.expected_after_kick`, then set `state = step(step.input, state, def, step.dt)` and assert `state` matches `step.expected_state`, then check `try_stop(state, stop_target, def, precision)` matches `step.expected_stopped` **without** replacing `state` with the snapped output between steps; after all steps, assert `try_stop(state, stop_target, def, precision)` matches `expected_final_stopped` and `expected_final_state`.

Additional property and edge checks live directly in all four runners:

- **Semigroup invariance (`step`)**: Compares one-shot `step(input, state, def, dt)` against `substeps` sequential `step` calls with `sub_dt = dt / substeps` and advancing `cur_val += input.velocity * sub_dt` within `1e-11` across undamped, underdamped, near-critical, critical, and overdamped regimes (including large damping, zero lag, predictive lead, and negative response).
- **Non-finite (`NaN`, `±Infinity`) and `-0.0` bit-identity checks**: Uses `to_bits` in Rust, `BitConverter.DoubleToInt64Bits` in C#, `Object.is` in TypeScript, and `std::memcmp` in C++ across validity predicates, `kick`, `step`, and `try_stop` (because JSON cannot represent non-finite values or reliably roundtrip signed zero).
- **Rust `serde` checks** (`#[cfg(feature = "serde")]` in `rust/tests/conformance.rs`): Roundtrip bit-identity, `deny_unknown_fields`, and missing-field rejection for `DynamicsDef`, `DynamicsState`, and `DynamicsPrecision`.

When editing any implementation or adding vectors to `vectors.json`, verify all suites pass:

- `cargo build` and `cargo build --features serde` (in `rust/`)
- `cargo test` and `cargo test --features serde` (in `rust/`)
- `dotnet build csharp/src/Dynamics.csproj` and `dotnet run --project csharp/tests/Dynamics.Tests.csproj` (from repo root)
- `node --test test/conformance.test.ts` (in `ts/`)
- `cmake -S cpp -B cpp/build`, `cmake --build cpp/build --config Release`, and `ctest --test-dir cpp/build -C Release --output-on-failure` (from repo root)
