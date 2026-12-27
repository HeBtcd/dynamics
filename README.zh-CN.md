# dynamics

[English](README.md) / [简体中文](README.zh-CN.md)

二阶弹簧阻尼解析滤波器，实现于 [TS](ts/src/index.ts)、[Rust](rust/src/lib.rs)、[C#](csharp/src/DynamicsFilter.cs) 与 [C++17](cpp/include/dynamics/dynamics.hpp)。

* `step`：欠阻尼、临界阻尼与过阻尼闭式解
* `kick`：按 `response` 对目标跃变施加初速度项
* `tryStop`：相空间椭圆静止判定与吸附
* 非法输入原样返回，一致性测试见 [vectors.json](vectors.json)

## 快速开始

Node.js 22.18+、Rust、.NET 8 或 CMake（C++17）：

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

[契约](skills/dynamics/SKILL.md)
