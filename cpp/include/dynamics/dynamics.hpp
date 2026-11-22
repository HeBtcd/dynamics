#pragma once

#include <algorithm>
#include <cmath>

namespace dynamics {

inline constexpr double kPi = 3.141592653589793238462643383279502884;
inline constexpr double kTwoPi = 2.0 * kPi;

struct DynamicsDef {
  double frequency;
  double damping;
  double response;

  bool is_valid() const noexcept {
    return std::isfinite(frequency) && frequency >= 0.0 &&
           std::isfinite(damping) && damping >= 0.0 &&
           std::isfinite(response);
  }
};

struct DynamicsState {
  double value;
  double velocity;
};

struct DynamicsPrecision {
  double maximum_error;

  bool is_valid() const noexcept {
    return std::isfinite(maximum_error) && maximum_error > 0.0;
  }
};

struct TryStopResult {
  bool stopped;
  DynamicsState state;
};

inline DynamicsState step(const DynamicsState& input,
                          const DynamicsState& state,
                          const DynamicsDef& def,
                          double dt) noexcept {
  if (!std::isfinite(dt) || dt <= 0.0 || !def.is_valid() ||
      !std::isfinite(input.value) || !std::isfinite(input.velocity) ||
      !std::isfinite(state.value) || !std::isfinite(state.velocity)) {
    return state;
  }
  if (def.frequency == 0.0) {
    return DynamicsState{state.value + state.velocity * dt, state.velocity};
  }
  if (input.value == state.value && input.velocity == 0.0 &&
      state.velocity == 0.0) {
    return state;
  }

  double omega = kTwoPi * def.frequency;
  double k1 = 2.0 * def.damping / omega;
  double k2 = 1.0 / (omega * omega);
  double k2_stable = (std::max)(k2, (std::max)(dt * (dt + k1) * 0.5, dt * k1));
  double k3 = def.response * def.damping / omega;

  double value = state.value + dt * state.velocity;
  double velocity = state.velocity +
                    dt *
                        (input.value + k3 * input.velocity - value -
                         k1 * state.velocity) /
                        k2_stable;

  return DynamicsState{value, velocity};
}

inline TryStopResult try_stop(const DynamicsState& state,
                              double target,
                              const DynamicsDef& def,
                              const DynamicsPrecision& precision) noexcept {
  if (!precision.is_valid() || !def.is_valid() || !std::isfinite(target) ||
      !std::isfinite(state.value) || !std::isfinite(state.velocity)) {
    return TryStopResult{false, state};
  }

  double error = state.value - target;
  bool stopped = (error == 0.0 && state.velocity == 0.0);

  if (!stopped && def.frequency == 0.0) {
    stopped =
        state.velocity == 0.0 && std::abs(error) <= precision.maximum_error;
  } else if (!stopped) {
    double omega = kTwoPi * def.frequency;
    double x = std::abs(error) / precision.maximum_error;
    double y = std::abs(state.velocity / omega) / precision.maximum_error;
    stopped = x <= 1.0 && y <= 1.0 && x * x + y * y <= 1.0;
  }

  if (stopped) {
    return TryStopResult{true, DynamicsState{target, 0.0}};
  }
  return TryStopResult{false, state};
}

}
