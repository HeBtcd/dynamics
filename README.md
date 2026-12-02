# dynamics

Deterministic zero-dependency second-order spring-damper filter (`kick`, closed-form `step`, and phase-space `try_stop`) with bit-preserving invalid guards across Rust, C#, TypeScript, and C++17.

## Layout & API

| Target | Entry / Package | Verification |
|---|---|---|
| Vectors | `vectors.json` | Tolerance `1e-12` against analytical reference (`f64`) |
| Rust | `rust/` (`dynamics`, optional `serde` feature) | `cd rust && cargo test && cargo test --features serde` |
| C# | `csharp/src/Dynamics.csproj` (`net8.0`) | `dotnet build csharp/src/Dynamics.csproj && dotnet run --project csharp/tests/Dynamics.Tests.csproj` |
| TypeScript | `ts/` (`src/index.ts`, camelCase API) | `cd ts && node --test test/conformance.test.ts` |
| C++17 | `cpp/include/dynamics/dynamics.hpp` (header-only CMake `INTERFACE`) | `cmake -S cpp -B cpp/build && cmake --build cpp/build --config Release && ctest --test-dir cpp/build -C Release --output-on-failure` |

## Contracts

- **Validity**: `DynamicsDef` (`frequency >= 0`, `damping >= 0`, finite scalars; `response` signed); `DynamicsPrecision` (`maximum_error > 0`, finite).
- **Total bit-preserving guards**: non-finite inputs, invalid `def`/`precision`, or `dt <= 0` return `state` unchanged (`-0.0` and `NaN` payloads preserved across all 4 languages).
- **Skill**: [`skills/dynamics/SKILL.md`](skills/dynamics/SKILL.md).

## Host Requirements

Requires Rust/Cargo (Rust), .NET 8 SDK (C#), Node.js with native TypeScript execution (TS), and CMake + C++17 compiler (C++).
