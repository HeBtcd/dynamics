#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct DynamicsDef {
    pub frequency: f64,
    pub damping: f64,
    pub response: f64,
}

impl DynamicsDef {
    pub fn is_valid(&self) -> bool {
        self.frequency.is_finite()
            && self.frequency >= 0.0
            && self.damping.is_finite()
            && self.damping >= 0.0
            && self.response.is_finite()
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct DynamicsState {
    pub value: f64,
    pub velocity: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct DynamicsPrecision {
    pub maximum_error: f64,
}

impl DynamicsPrecision {
    pub fn is_valid(&self) -> bool {
        self.maximum_error.is_finite() && self.maximum_error > 0.0
    }
}

pub fn step(
    input: DynamicsState,
    state: DynamicsState,
    def: DynamicsDef,
    dt: f64,
) -> DynamicsState {
    if !dt.is_finite()
        || dt <= 0.0
        || !def.is_valid()
        || !input.value.is_finite()
        || !input.velocity.is_finite()
        || !state.value.is_finite()
        || !state.velocity.is_finite()
    {
        return state;
    }
    if def.frequency == 0.0 {
        return DynamicsState {
            value: state.value + state.velocity * dt,
            velocity: state.velocity,
        };
    }
    if input.value == state.value && input.velocity == 0.0 && state.velocity == 0.0 {
        return state;
    }

    let omega = 2.0 * std::f64::consts::PI * def.frequency;
    let k1 = 2.0 * def.damping / omega;
    let k2 = 1.0 / (omega * omega);
    let k2_stable = k2.max((dt * (dt + k1) * 0.5).max(dt * k1));
    let k3 = def.response * def.damping / omega;

    let value = state.value + dt * state.velocity;
    let velocity = state.velocity
        + dt * (input.value + k3 * input.velocity - value - k1 * state.velocity) / k2_stable;

    DynamicsState { value, velocity }
}

pub fn try_stop(
    state: DynamicsState,
    target: f64,
    def: DynamicsDef,
    precision: DynamicsPrecision,
) -> (bool, DynamicsState) {
    if !precision.is_valid()
        || !def.is_valid()
        || !target.is_finite()
        || !state.value.is_finite()
        || !state.velocity.is_finite()
    {
        return (false, state);
    }

    let error = state.value - target;
    let mut stopped = error == 0.0 && state.velocity == 0.0;

    if !stopped && def.frequency == 0.0 {
        stopped = state.velocity == 0.0 && error.abs() <= precision.maximum_error;
    } else if !stopped {
        let omega = 2.0 * std::f64::consts::PI * def.frequency;
        let x = error.abs() / precision.maximum_error;
        let y = (state.velocity / omega).abs() / precision.maximum_error;
        stopped = x <= 1.0 && y <= 1.0 && x * x + y * y <= 1.0;
    }

    if stopped {
        (
            true,
            DynamicsState {
                value: target,
                velocity: 0.0,
            },
        )
    } else {
        (false, state)
    }
}
