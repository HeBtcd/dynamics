# dynamics

[English](README.md) / [简体中文](README.zh-CN.md)

Closed-form second-order spring-damper filter in [TS](ts/src/index.ts), [Rust](rust/src/lib.rs), [C#](csharp/src/DynamicsFilter.cs), and [C++17](cpp/include/dynamics/dynamics.hpp).

* `step`: analytical solver for underdamped, critically damped, and overdamped regimes
* `kick`: `response`-scaled velocity impulse on target discontinuities
* `tryStop`: phase-space ellipse rest check and snap
* Bit-identical pass-through on invalid inputs; conformance suite in [vectors.json](vectors.json)

## Getting Started

Node.js 22.18+, Rust, .NET 8, or CMake (C++17):

```sh
node --test ts/test/conformance.test.ts
cargo test --manifest-path rust/Cargo.toml
dotnet run --project csharp/tests/Dynamics.Tests.csproj
cmake -S cpp -B cpp/build && cmake --build cpp/build && ctest --test-dir cpp/build
```

```ts
import { step, tryStop } from './ts/src/index.ts';
const d = { frequency: 2, damping: 1, response: 0 };
let s = { value: 0, velocity: 0 };
for (let i = 0; i < 60; i++) s = step({ value: 10, velocity: 0 }, s, d, 1 / 60);
tryStop(s, 10, d, { maximumError: 0.001 });
```

[Contracts](skills/dynamics/SKILL.md)
