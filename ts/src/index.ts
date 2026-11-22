export interface DynamicsDef {
  readonly frequency: number;
  readonly damping: number;
  readonly response: number;
}

export interface DynamicsState {
  readonly value: number;
  readonly velocity: number;
}

export interface DynamicsPrecision {
  readonly maximumError: number;
}

export interface TryStopResult {
  readonly stopped: boolean;
  readonly state: DynamicsState;
}

const TWO_PI = 2.0 * Math.PI;

export function isValidDef(def: DynamicsDef): boolean {
  return (
    Number.isFinite(def.frequency) &&
    def.frequency >= 0.0 &&
    Number.isFinite(def.damping) &&
    def.damping >= 0.0 &&
    Number.isFinite(def.response)
  );
}

export function isValidPrecision(precision: DynamicsPrecision): boolean {
  return Number.isFinite(precision.maximumError) && precision.maximumError > 0.0;
}

export function step(
  input: DynamicsState,
  state: DynamicsState,
  def: DynamicsDef,
  dt: number,
): DynamicsState {
  if (
    !Number.isFinite(dt) ||
    dt <= 0.0 ||
    !isValidDef(def) ||
    !Number.isFinite(input.value) ||
    !Number.isFinite(input.velocity) ||
    !Number.isFinite(state.value) ||
    !Number.isFinite(state.velocity)
  ) {
    return state;
  }

  if (def.frequency === 0.0) {
    return {
      value: state.value + state.velocity * dt,
      velocity: state.velocity,
    };
  }

  if (input.value === state.value && input.velocity === 0.0 && state.velocity === 0.0) {
    return state;
  }

  const omega = TWO_PI * def.frequency;
  const k1 = 2.0 * def.damping / omega;
  const k2 = 1.0 / (omega * omega);
  const k2Stable = Math.max(k2, Math.max(dt * (dt + k1) * 0.5, dt * k1));
  const k3 = def.response * def.damping / omega;

  const value = state.value + dt * state.velocity;
  const velocity =
    state.velocity +
    dt * (input.value + k3 * input.velocity - value - k1 * state.velocity) / k2Stable;

  return { value, velocity };
}

export function tryStop(
  state: DynamicsState,
  target: number,
  def: DynamicsDef,
  precision: DynamicsPrecision,
): TryStopResult {
  if (
    !isValidPrecision(precision) ||
    !isValidDef(def) ||
    !Number.isFinite(target) ||
    !Number.isFinite(state.value) ||
    !Number.isFinite(state.velocity)
  ) {
    return { stopped: false, state };
  }

  const error = state.value - target;
  let stopped = error === 0.0 && state.velocity === 0.0;

  if (!stopped && def.frequency === 0.0) {
    stopped = state.velocity === 0.0 && Math.abs(error) <= precision.maximumError;
  } else if (!stopped) {
    const omega = TWO_PI * def.frequency;
    const x = Math.abs(error) / precision.maximumError;
    const y = Math.abs(state.velocity / omega) / precision.maximumError;
    stopped = x <= 1.0 && y <= 1.0 && x * x + y * y <= 1.0;
  }

  if (stopped) {
    return {
      stopped: true,
      state: { value: target, velocity: 0.0 },
    };
  }

  return { stopped: false, state };
}
