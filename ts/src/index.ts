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

export function kick(
  state: DynamicsState,
  deltaTarget: number,
  def: DynamicsDef,
): DynamicsState {
  if (
    !isValidDef(def) ||
    !Number.isFinite(deltaTarget) ||
    !Number.isFinite(state.value) ||
    !Number.isFinite(state.velocity)
  ) {
    return state;
  }

  if (def.frequency === 0.0 || deltaTarget === 0.0) {
    return state;
  }

  const omega = TWO_PI * def.frequency;
  const dv = def.response * def.damping * omega * deltaTarget;
  return {
    value: state.value,
    velocity: state.velocity + dv,
  };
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

  const omega = TWO_PI * def.frequency;
  const k1 = 2.0 * def.damping / omega;
  const k3 = def.response * def.damping / omega;
  const yp0 = input.value + (k3 - k1) * input.velocity;
  const ypDt = input.value + input.velocity * dt + (k3 - k1) * input.velocity;
  const z0 = state.value - yp0;
  const v0 = state.velocity - input.velocity;

  if (z0 === 0.0 && v0 === 0.0) {
    return {
      value: ypDt,
      velocity: input.velocity,
    };
  }

  const alpha = def.damping * omega;
  let z: number;
  let vz: number;

  if (def.damping < 1.0) {
    const omegaD = omega * Math.sqrt(1.0 - def.damping * def.damping);
    const theta = omegaD * dt;
    const e = Math.exp(-alpha * dt);
    const c = Math.cos(theta);
    let sincDt: number;
    if (theta < 1e-4) {
      const t2 = theta * theta;
      sincDt = dt * (1.0 - t2 / 6.0 + (t2 * t2) / 120.0);
    } else {
      sincDt = Math.sin(theta) / omegaD;
    }
    z = e * (z0 * c + (v0 + alpha * z0) * sincDt);
    vz = e * (v0 * c - (alpha * v0 + omega * omega * z0) * sincDt);
  } else if (def.damping === 1.0) {
    const e = Math.exp(-omega * dt);
    z = e * (z0 + (v0 + omega * z0) * dt);
    vz = e * (v0 - omega * (v0 + omega * z0) * dt);
  } else {
    const s =
      def.damping > 1e8 ? def.damping : Math.sqrt(def.damping * def.damping - 1.0);
    const omegaH = omega * s;
    const denom = alpha + omegaH;
    const r2 = -denom;
    const r1 = -(omega * omega) / denom;
    const e1 = Math.exp(r1 * dt);
    const u = -2.0 * omegaH * dt;
    const phi1 = u === 0.0 ? dt * e1 : (-e1 * Math.expm1(u)) / (2.0 * omegaH);
    z = z0 * e1 + (v0 - r1 * z0) * phi1;
    vz = v0 * e1 + (r2 * v0 - omega * omega * z0) * phi1;
  }

  return {
    value: ypDt + z,
    velocity: input.velocity + vz,
  };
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
