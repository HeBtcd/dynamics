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

pub fn kick(state: DynamicsState, delta_target: f64, def: DynamicsDef) -> DynamicsState {
    if !def.is_valid()
        || !delta_target.is_finite()
        || !state.value.is_finite()
        || !state.velocity.is_finite()
    {
        return state;
    }
    if def.frequency == 0.0 || delta_target == 0.0 {
        return state;
    }
    let omega = 2.0 * std::f64::consts::PI * def.frequency;
    let dv = def.response * def.damping * omega * delta_target;
    DynamicsState {
        value: state.value,
        velocity: state.velocity + dv,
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

    let omega = 2.0 * std::f64::consts::PI * def.frequency;
    let k1 = 2.0 * def.damping / omega;
    let k3 = def.response * def.damping / omega;
    let yp0 = input.value + (k3 - k1) * input.velocity;
    let yp_dt = input.value + input.velocity * dt + (k3 - k1) * input.velocity;
    let z0 = state.value - yp0;
    let v0 = state.velocity - input.velocity;

    if z0 == 0.0 && v0 == 0.0 {
        return DynamicsState {
            value: yp_dt,
            velocity: input.velocity,
        };
    }

    let alpha = def.damping * omega;
    let (z, vz) = if def.damping < 1.0 {
        let omega_d = omega * (1.0 - def.damping * def.damping).sqrt();
        let theta = omega_d * dt;
        let e = (-alpha * dt).exp();
        let c = theta.cos();
        let sinc_dt = if theta < 1e-4 {
            let t2 = theta * theta;
            dt * (1.0 - t2 / 6.0 + (t2 * t2) / 120.0)
        } else {
            theta.sin() / omega_d
        };
        let z = e * (z0 * c + (v0 + alpha * z0) * sinc_dt);
        let vz = e * (v0 * c - (alpha * v0 + omega * omega * z0) * sinc_dt);
        (z, vz)
    } else if def.damping == 1.0 {
        let e = (-omega * dt).exp();
        let z = e * (z0 + (v0 + omega * z0) * dt);
        let vz = e * (v0 - omega * (v0 + omega * z0) * dt);
        (z, vz)
    } else {
        let s = if def.damping > 1e8 {
            def.damping
        } else {
            (def.damping * def.damping - 1.0).sqrt()
        };
        let omega_h = omega * s;
        let denom = alpha + omega_h;
        let r2 = -denom;
        let r1 = -(omega * omega) / denom;
        let e1 = (r1 * dt).exp();
        let u = -2.0 * omega_h * dt;
        let phi1 = if u == 0.0 {
            dt * e1
        } else {
            -e1 * u.exp_m1() / (2.0 * omega_h)
        };
        let z = z0 * e1 + (v0 - r1 * z0) * phi1;
        let vz = v0 * e1 + (r2 * v0 - omega * omega * z0) * phi1;
        (z, vz)
    };

    DynamicsState {
        value: yp_dt + z,
        velocity: input.velocity + vz,
    }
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
