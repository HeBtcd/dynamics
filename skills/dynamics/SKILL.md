---
name: dynamics
description: Orthogonal 3-atom second-order spring-damper dynamics filter (velocity kick, closed-form analytical step, and phase-space try_stop rest detector) with matching Rust, C#, TypeScript, and C++ implementations and shared conformance vectors.
---

# Dynamics

3-atom pure-value second-order spring-damper filter (`kick`, closed-form `step`, phase-space `try_stop`) verified against `vectors.json` across Rust, C#, TypeScript, and C++.

## Layout

- `vectors.json`: Shared suite (`def_validity_cases`, `precision_validity_cases`, `kick_cases`, `step_cases`, `try_stop_cases`, `trajectory_cases`; tolerances `1e-12` against vectors).
- `rust/`: Crate `dynamics` (`src/lib.rs`, `tests/conformance.rs`; optional `serde` feature with `#[serde(deny_unknown_fields)]`).
- `csharp/`: Class library `Dynamics` (`src/Dynamics*.cs`, `Nullable=enable`, `TreatWarningsAsErrors=true`) and runner (`tests/Program.cs`).
- `ts/`: Private ESM package (`src/index.ts`, `test/conformance.test.ts`; zero deps, uses camelCase `maximumError` / `deltaTarget` / `isValidDef` / `isValidPrecision` / `tryStop`).
- `cpp/`: Header-only CMake `INTERFACE` target (`include/dynamics/dynamics.hpp`, `tests/conformance.cpp`).

## Contracts & Boundaries

Read `rust/src/lib.rs` (184L) for the exact closed-form ODE equations (underdamped, critical, overdamped) and exports. Key contracts:

- **Validity predicates** (`is_valid` / `IsValid` / `isValid*`):
  - `DynamicsDef { frequency, damping, response }`: valid iff all finite, `frequency >= 0`, `damping >= 0` (`-0.0 >= 0.0` is `true`; `response` may be negative).
  - `DynamicsPrecision { maximum_error }` (`MaximumError` in C#, `maximumError` in TS): valid iff finite and `> 0.0`.
- **Total bit-preserving invalid guards**: if `!def.is_valid()`, `!precision.is_valid()`, `dt <= 0`, or any scalar input/state field is non-finite, `kick`, `step`, and `try_stop` return input `state` unchanged (preserving `-0.0` and `NaN` bits).
- **Zero-frequency & shortcut semantics**:
  - `kick`: no-op when `frequency == 0.0 || delta_target == 0.0`; otherwise shifts only `velocity` by `response * damping * 2 * pi * frequency * delta_target`.
  - `step`: assumes constant `input.velocity` over `[0, dt]`; when `frequency == 0.0`, coasts via `value + velocity * dt`; at equilibrium (`z0 == 0 && v0 == 0`), jumps directly to `(yp_dt, input.velocity)`.
  - `try_stop`: returns `(true, { value: target, velocity: 0.0 })` inside the scaled phase-space ellipse `(error / maximum_error)^2 + (velocity / (omega * maximum_error))^2 <= 1` (or `velocity == 0 && |error| <= maximum_error` when `frequency == 0`). Callers must **not** feed snapped output back between intermediate `step` calls (`trajectory_cases` verify `try_stop` observationally without replacing `state`).

## Conformance & Algebraic Status

- **Substep invariance (`step`)**: Test suites verify one-shot `step(input, state, def, dt)` against `substeps` sequential `step` calls (advancing `input.value += input.velocity * sub_dt` externally) within `1e-11` over `f64` across 15 fixed trajectories. Under `algebraize`, this status is **unrefuted within `1e-11` (`f64`)** (approximate equality is not transitive / not a strict congruence relation, and `try_stop` breaks composition if applied mid-trajectory).
- **Bit-identity checks**: Test suites verify `-0.0` and `NaN`/`±Infinity` preservation using `to_bits` (Rust), `BitConverter.DoubleToInt64Bits` (C#), `Object.is` (TS), and `std::memcmp` (C++).

## Verification Commands

```sh
# Rust
(cd rust && cargo test && cargo test --features serde)
# C#
dotnet build csharp/src/Dynamics.csproj && dotnet run --project csharp/tests/Dynamics.Tests.csproj
# TypeScript
(cd ts && node --test test/conformance.test.ts)
# C++
cmake -S cpp -B cpp/build && cmake --build cpp/build --config Release && ctest --test-dir cpp/build -C Release --output-on-failure
```
