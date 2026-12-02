use std::fs;
use std::path::Path;

use dynamics::{DynamicsDef, DynamicsPrecision, DynamicsState, kick, step, try_stop};
use serde::Deserialize;

const TOLERANCE: f64 = 1e-12;
const SEMIGROUP_TOLERANCE: f64 = 1e-11;

#[derive(Deserialize)]
struct DefDto {
    frequency: f64,
    damping: f64,
    response: f64,
}

impl DefDto {
    fn to_def(&self) -> DynamicsDef {
        DynamicsDef {
            frequency: self.frequency,
            damping: self.damping,
            response: self.response,
        }
    }
}

#[derive(Deserialize)]
struct StateDto {
    value: f64,
    velocity: f64,
}

impl StateDto {
    fn to_state(&self) -> DynamicsState {
        DynamicsState {
            value: self.value,
            velocity: self.velocity,
        }
    }
}

#[derive(Deserialize)]
struct PrecisionDto {
    maximum_error: f64,
}

impl PrecisionDto {
    fn to_precision(&self) -> DynamicsPrecision {
        DynamicsPrecision {
            maximum_error: self.maximum_error,
        }
    }
}

#[derive(Deserialize)]
struct DefValidityCase {
    name: String,
    def: DefDto,
    expected_valid: bool,
}

#[derive(Deserialize)]
struct PrecisionValidityCase {
    name: String,
    precision: PrecisionDto,
    expected_valid: bool,
}

#[derive(Deserialize)]
struct KickCase {
    name: String,
    state: StateDto,
    delta_target: f64,
    def: DefDto,
    expected: StateDto,
}

#[derive(Deserialize)]
struct StepCase {
    name: String,
    input: StateDto,
    state: StateDto,
    def: DefDto,
    dt: f64,
    expected: StateDto,
}

#[derive(Deserialize)]
struct TryStopCase {
    name: String,
    state: StateDto,
    target: f64,
    def: DefDto,
    precision: PrecisionDto,
    expected_stopped: bool,
    expected_state: StateDto,
}

#[derive(Deserialize)]
struct TrajectoryStep {
    delta_target: f64,
    input: StateDto,
    dt: f64,
    expected_after_kick: StateDto,
    expected_state: StateDto,
    expected_stopped: bool,
}

#[derive(Deserialize)]
struct TrajectoryCase {
    name: String,
    def: DefDto,
    initial_state: StateDto,
    precision: PrecisionDto,
    stop_target: f64,
    steps: Vec<TrajectoryStep>,
    expected_final_stopped: bool,
    expected_final_state: StateDto,
}

#[derive(Deserialize)]
struct VectorSuite {
    def_validity_cases: Vec<DefValidityCase>,
    precision_validity_cases: Vec<PrecisionValidityCase>,
    kick_cases: Vec<KickCase>,
    step_cases: Vec<StepCase>,
    try_stop_cases: Vec<TryStopCase>,
    trajectory_cases: Vec<TrajectoryCase>,
}

fn load_suite() -> VectorSuite {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../vectors.json");
    let raw = fs::read_to_string(&path).expect("failed to read vectors.json");
    serde_json::from_str(&raw).expect("failed to parse vectors.json")
}

fn assert_close_within(actual: f64, expected: f64, tol: f64, context: &str) {
    let diff = (actual - expected).abs();
    assert!(
        actual.is_finite() && diff <= tol,
        "{context}: expected {expected}, got {actual} (diff={diff}, tol={tol})"
    );
}

fn assert_state_within(
    actual: DynamicsState,
    expected: DynamicsState,
    tol: f64,
    context: &str,
) {
    assert_close_within(actual.value, expected.value, tol, &format!("{context}.value"));
    assert_close_within(
        actual.velocity,
        expected.velocity,
        tol,
        &format!("{context}.velocity"),
    );
}

fn assert_state_close(actual: DynamicsState, expected: DynamicsState, context: &str) {
    assert_state_within(actual, expected, TOLERANCE, context);
}

fn assert_same_f64(actual: f64, expected: f64, context: &str) {
    if expected.is_nan() {
        assert!(actual.is_nan(), "{context}: expected NaN, got {actual}");
    } else {
        assert_eq!(
            actual.to_bits(),
            expected.to_bits(),
            "{context}: expected {expected}, got {actual}"
        );
    }
}

fn assert_same_state(actual: DynamicsState, expected: DynamicsState, context: &str) {
    assert_same_f64(actual.value, expected.value, &format!("{context}.value"));
    assert_same_f64(
        actual.velocity,
        expected.velocity,
        &format!("{context}.velocity"),
    );
}

#[test]
fn conformance_def_validity_vectors() {
    let suite = load_suite();
    assert!(!suite.def_validity_cases.is_empty());
    for case in &suite.def_validity_cases {
        let def = case.def.to_def();
        assert_eq!(
            def.is_valid(),
            case.expected_valid,
            "def_validity case {}",
            case.name
        );
    }
}

#[test]
fn conformance_precision_validity_vectors() {
    let suite = load_suite();
    assert!(!suite.precision_validity_cases.is_empty());
    for case in &suite.precision_validity_cases {
        let precision = case.precision.to_precision();
        assert_eq!(
            precision.is_valid(),
            case.expected_valid,
            "precision_validity case {}",
            case.name
        );
    }
}

#[test]
fn conformance_kick_vectors() {
    let suite = load_suite();
    assert!(!suite.kick_cases.is_empty());
    for case in &suite.kick_cases {
        let actual = kick(case.state.to_state(), case.delta_target, case.def.to_def());
        assert_state_close(
            actual,
            case.expected.to_state(),
            &format!("kick case {}", case.name),
        );
    }
}

#[test]
fn conformance_step_vectors() {
    let suite = load_suite();
    assert!(!suite.step_cases.is_empty());
    for case in &suite.step_cases {
        let actual = step(
            case.input.to_state(),
            case.state.to_state(),
            case.def.to_def(),
            case.dt,
        );
        assert_state_close(
            actual,
            case.expected.to_state(),
            &format!("step case {}", case.name),
        );
    }
}

#[test]
fn conformance_try_stop_vectors() {
    let suite = load_suite();
    assert!(!suite.try_stop_cases.is_empty());
    for case in &suite.try_stop_cases {
        let (stopped, next_state) = try_stop(
            case.state.to_state(),
            case.target,
            case.def.to_def(),
            case.precision.to_precision(),
        );
        assert_eq!(
            stopped, case.expected_stopped,
            "try_stop stopped mismatch in case {}",
            case.name
        );
        assert_state_close(
            next_state,
            case.expected_state.to_state(),
            &format!("try_stop case {}", case.name),
        );
    }
}

#[test]
fn conformance_trajectory_vectors() {
    let suite = load_suite();
    assert!(!suite.trajectory_cases.is_empty());
    for case in &suite.trajectory_cases {
        let def = case.def.to_def();
        let precision = case.precision.to_precision();
        let mut state = case.initial_state.to_state();
        for (idx, step_vec) in case.steps.iter().enumerate() {
            state = kick(state, step_vec.delta_target, def);
            assert_state_close(
                state,
                step_vec.expected_after_kick.to_state(),
                &format!("trajectory {} step {} kick", case.name, idx),
            );
            state = step(step_vec.input.to_state(), state, def, step_vec.dt);
            assert_state_close(
                state,
                step_vec.expected_state.to_state(),
                &format!("trajectory {} step {}", case.name, idx),
            );
            let (stopped, _) = try_stop(state, case.stop_target, def, precision);
            assert_eq!(
                stopped, step_vec.expected_stopped,
                "trajectory {} step {} stopped mismatch",
                case.name, idx
            );
        }
        let (final_stopped, final_state) = try_stop(state, case.stop_target, def, precision);
        assert_eq!(
            final_stopped, case.expected_final_stopped,
            "trajectory {} final stopped mismatch",
            case.name
        );
        assert_state_close(
            final_state,
            case.expected_final_state.to_state(),
            &format!("trajectory {} final", case.name),
        );
    }
}

#[test]
fn non_finite_def_and_precision_validity() {
    let non_finite = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
    for val in non_finite {
        assert!(!DynamicsDef {
            frequency: val,
            damping: 0.5,
            response: 0.0,
        }
        .is_valid());
        assert!(!DynamicsDef {
            frequency: 1.0,
            damping: val,
            response: 0.0,
        }
        .is_valid());
        assert!(!DynamicsDef {
            frequency: 1.0,
            damping: 0.5,
            response: val,
        }
        .is_valid());
        assert!(!DynamicsPrecision { maximum_error: val }.is_valid());
    }
    assert!(DynamicsDef {
        frequency: -0.0,
        damping: -0.0,
        response: -0.0,
    }
    .is_valid());
    assert!(!DynamicsPrecision {
        maximum_error: -0.0,
    }
    .is_valid());
}

#[test]
fn non_finite_try_stop_inputs() {
    let non_finite = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
    let valid_state = DynamicsState {
        value: 1.0,
        velocity: 0.0,
    };
    let valid_def = DynamicsDef {
        frequency: 2.0,
        damping: 0.5,
        response: 1.0,
    };
    let valid_precision = DynamicsPrecision {
        maximum_error: 0.1,
    };

    for val in non_finite {
        let (stopped, out) = try_stop(
            valid_state,
            1.0,
            valid_def,
            DynamicsPrecision { maximum_error: val },
        );
        assert!(!stopped);
        assert_same_state(out, valid_state, "try_stop non-finite precision");

        let (stopped, out) = try_stop(
            valid_state,
            1.0,
            DynamicsDef {
                frequency: val,
                ..valid_def
            },
            valid_precision,
        );
        assert!(!stopped);
        assert_same_state(out, valid_state, "try_stop non-finite frequency");

        let (stopped, out) = try_stop(
            valid_state,
            1.0,
            DynamicsDef {
                damping: val,
                ..valid_def
            },
            valid_precision,
        );
        assert!(!stopped);
        assert_same_state(out, valid_state, "try_stop non-finite damping");

        let (stopped, out) = try_stop(
            valid_state,
            1.0,
            DynamicsDef {
                response: val,
                ..valid_def
            },
            valid_precision,
        );
        assert!(!stopped);
        assert_same_state(out, valid_state, "try_stop non-finite response");

        let (stopped, out) = try_stop(valid_state, val, valid_def, valid_precision);
        assert!(!stopped);
        assert_same_state(out, valid_state, "try_stop non-finite target");

        let bad_val_state = DynamicsState {
            value: val,
            velocity: 0.0,
        };
        let (stopped, out) = try_stop(bad_val_state, 1.0, valid_def, valid_precision);
        assert!(!stopped);
        assert_same_state(out, bad_val_state, "try_stop non-finite state.value");

        let bad_vel_state = DynamicsState {
            value: 1.0,
            velocity: val,
        };
        let (stopped, out) = try_stop(bad_vel_state, 1.0, valid_def, valid_precision);
        assert!(!stopped);
        assert_same_state(out, bad_vel_state, "try_stop non-finite state.velocity");
    }
}

#[cfg(feature = "serde")]
mod serde_conformance {
    use dynamics::{DynamicsDef, DynamicsPrecision, DynamicsState};

    #[test]
    fn serde_roundtrip_all_types() {
        let def = DynamicsDef {
            frequency: 2.5,
            damping: 0.75,
            response: -1.25,
        };
        let def_json = serde_json::to_string(&def).expect("serialize DynamicsDef");
        let def_back: DynamicsDef =
            serde_json::from_str(&def_json).expect("deserialize DynamicsDef");
        assert_eq!(def_back.frequency.to_bits(), def.frequency.to_bits());
        assert_eq!(def_back.damping.to_bits(), def.damping.to_bits());
        assert_eq!(def_back.response.to_bits(), def.response.to_bits());

        let state = DynamicsState {
            value: -42.5,
            velocity: 13.75,
        };
        let state_json = serde_json::to_string(&state).expect("serialize DynamicsState");
        let state_back: DynamicsState =
            serde_json::from_str(&state_json).expect("deserialize DynamicsState");
        assert_eq!(state_back.value.to_bits(), state.value.to_bits());
        assert_eq!(state_back.velocity.to_bits(), state.velocity.to_bits());

        let precision = DynamicsPrecision {
            maximum_error: 0.0005,
        };
        let precision_json =
            serde_json::to_string(&precision).expect("serialize DynamicsPrecision");
        let precision_back: DynamicsPrecision =
            serde_json::from_str(&precision_json).expect("deserialize DynamicsPrecision");
        assert_eq!(
            precision_back.maximum_error.to_bits(),
            precision.maximum_error.to_bits()
        );
    }

    #[test]
    fn serde_deny_unknown_fields() {
        let def_err = serde_json::from_str::<DynamicsDef>(
            r#"{"frequency":1.0,"damping":0.5,"response":0.0,"extra":1.0}"#,
        );
        assert!(def_err.is_err());

        let state_err = serde_json::from_str::<DynamicsState>(
            r#"{"value":1.0,"velocity":0.0,"extra":2.0}"#,
        );
        assert!(state_err.is_err());

        let precision_err = serde_json::from_str::<DynamicsPrecision>(
            r#"{"maximum_error":0.01,"extra":3.0}"#,
        );
        assert!(precision_err.is_err());
    }

    #[test]
    fn serde_reject_missing_fields() {
        assert!(serde_json::from_str::<DynamicsDef>(r#"{"frequency":1.0,"damping":0.5}"#).is_err());
        assert!(serde_json::from_str::<DynamicsState>(r#"{"value":1.0}"#).is_err());
        assert!(serde_json::from_str::<DynamicsPrecision>(r#"{}"#).is_err());
    }
}

#[test]
fn step_semigroup_invariance() {
    let cases = [
        (
            "undamped_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.0,
                response: 1.5,
            },
            DynamicsState {
                value: 1.0,
                velocity: 4.0,
            },
            DynamicsState {
                value: -2.0,
                velocity: 3.0,
            },
            0.4,
            16_usize,
        ),
        (
            "underdamped_step",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.5,
                response: 1.0,
            },
            DynamicsState {
                value: 5.0,
                velocity: 0.0,
            },
            DynamicsState {
                value: -1.0,
                velocity: 2.0,
            },
            0.5,
            20,
        ),
        (
            "underdamped_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.5,
                response: 0.5,
            },
            DynamicsState {
                value: 2.0,
                velocity: 3.0,
            },
            DynamicsState {
                value: 0.5,
                velocity: -1.0,
            },
            0.5,
            20,
        ),
        (
            "near_critical_underdamped_small",
            DynamicsDef {
                frequency: 2.0,
                damping: 1.0 - 1e-9,
                response: 1.0,
            },
            DynamicsState {
                value: 10.0,
                velocity: 0.0,
            },
            DynamicsState {
                value: 0.0,
                velocity: 0.0,
            },
            0.1,
            10,
        ),
        (
            "near_critical_underdamped_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 1.0 - 1e-9,
                response: 1.0,
            },
            DynamicsState {
                value: 3.0,
                velocity: 1.5,
            },
            DynamicsState {
                value: -2.0,
                velocity: 0.5,
            },
            0.8,
            8,
        ),
        (
            "critical_step",
            DynamicsDef {
                frequency: 1.5,
                damping: 1.0,
                response: 1.0,
            },
            DynamicsState {
                value: 4.0,
                velocity: 0.0,
            },
            DynamicsState {
                value: -1.0,
                velocity: 2.0,
            },
            0.5,
            10,
        ),
        (
            "critical_ramp",
            DynamicsDef {
                frequency: 1.5,
                damping: 1.0,
                response: 1.0,
            },
            DynamicsState {
                value: 4.0,
                velocity: 2.5,
            },
            DynamicsState {
                value: 1.0,
                velocity: 0.5,
            },
            0.5,
            10,
        ),
        (
            "near_critical_overdamped_small",
            DynamicsDef {
                frequency: 2.0,
                damping: 1.0 + 1e-9,
                response: 1.0,
            },
            DynamicsState {
                value: 10.0,
                velocity: 0.0,
            },
            DynamicsState {
                value: 0.0,
                velocity: 0.0,
            },
            0.1,
            10,
        ),
        (
            "near_critical_overdamped_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 1.0 + 1e-9,
                response: 0.5,
            },
            DynamicsState {
                value: 10.0,
                velocity: 2.0,
            },
            DynamicsState {
                value: -5.0,
                velocity: 3.0,
            },
            0.8,
            8,
        ),
        (
            "overdamped_step",
            DynamicsDef {
                frequency: 1.5,
                damping: 2.0,
                response: 0.5,
            },
            DynamicsState {
                value: -2.0,
                velocity: 0.0,
            },
            DynamicsState {
                value: 1.0,
                velocity: 0.75,
            },
            0.5,
            16,
        ),
        (
            "overdamped_ramp",
            DynamicsDef {
                frequency: 1.0,
                damping: 2.0,
                response: 1.0,
            },
            DynamicsState {
                value: -2.0,
                velocity: -1.5,
            },
            DynamicsState {
                value: 1.0,
                velocity: 0.75,
            },
            0.5,
            16,
        ),
        (
            "overdamped_thousand_ramp",
            DynamicsDef {
                frequency: 1.0,
                damping: 1000.0,
                response: 1.0,
            },
            DynamicsState {
                value: 5.0,
                velocity: 2.0,
            },
            DynamicsState {
                value: 1.0,
                velocity: -1.0,
            },
            5.0,
            25,
        ),
        (
            "zero_lag_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.7,
                response: 2.0,
            },
            DynamicsState {
                value: -3.0,
                velocity: 6.0,
            },
            DynamicsState {
                value: 0.0,
                velocity: 0.0,
            },
            0.6,
            12,
        ),
        (
            "predictive_lead_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.8,
                response: 3.0,
            },
            DynamicsState {
                value: 1.0,
                velocity: -4.0,
            },
            DynamicsState {
                value: 2.0,
                velocity: 1.0,
            },
            0.5,
            10,
        ),
        (
            "negative_response_ramp",
            DynamicsDef {
                frequency: 2.0,
                damping: 0.7,
                response: -1.5,
            },
            DynamicsState {
                value: 2.0,
                velocity: 3.0,
            },
            DynamicsState {
                value: -1.0,
                velocity: 0.5,
            },
            0.5,
            10,
        ),
    ];

    for (name, def, input, initial_state, dt, substeps) in cases {
        let one_shot = step(input, initial_state, def, dt);
        let sub_dt = dt / (substeps as f64);
        let mut cur_state = initial_state;
        let mut cur_val = input.value;
        for _ in 0..substeps {
            cur_state = step(
                DynamicsState {
                    value: cur_val,
                    velocity: input.velocity,
                },
                cur_state,
                def,
                sub_dt,
            );
            cur_val += input.velocity * sub_dt;
        }
        assert_state_within(
            cur_state,
            one_shot,
            SEMIGROUP_TOLERANCE,
            &format!("semigroup {name}"),
        );
    }
}

#[test]
fn non_finite_and_neg_zero_kick_and_step() {
    let non_finite = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
    let valid_input = DynamicsState {
        value: 3.0,
        velocity: 1.5,
    };
    let valid_def = DynamicsDef {
        frequency: 2.0,
        damping: 0.5,
        response: 1.0,
    };
    let valid_dt = 0.02;
    let probe_states = [
        DynamicsState {
            value: 1.25,
            velocity: -3.5,
        },
        DynamicsState {
            value: -0.0,
            velocity: -0.0,
        },
    ];

    assert_ne!(0.0_f64.to_bits(), (-0.0_f64).to_bits());

    for st in probe_states {
        for val in non_finite {
            assert_same_state(kick(st, val, valid_def), st, "kick non-finite delta");
            assert_same_state(
                kick(
                    st,
                    2.0,
                    DynamicsDef {
                        frequency: val,
                        ..valid_def
                    },
                ),
                st,
                "kick non-finite frequency",
            );
            assert_same_state(
                kick(
                    st,
                    2.0,
                    DynamicsDef {
                        damping: val,
                        ..valid_def
                    },
                ),
                st,
                "kick non-finite damping",
            );
            assert_same_state(
                kick(
                    st,
                    2.0,
                    DynamicsDef {
                        response: val,
                        ..valid_def
                    },
                ),
                st,
                "kick non-finite response",
            );

            assert_same_state(
                step(valid_input, st, valid_def, val),
                st,
                "step non-finite dt",
            );
            assert_same_state(
                step(
                    valid_input,
                    st,
                    DynamicsDef {
                        frequency: val,
                        ..valid_def
                    },
                    valid_dt,
                ),
                st,
                "step non-finite frequency",
            );
            assert_same_state(
                step(
                    valid_input,
                    st,
                    DynamicsDef {
                        damping: val,
                        ..valid_def
                    },
                    valid_dt,
                ),
                st,
                "step non-finite damping",
            );
            assert_same_state(
                step(
                    valid_input,
                    st,
                    DynamicsDef {
                        response: val,
                        ..valid_def
                    },
                    valid_dt,
                ),
                st,
                "step non-finite response",
            );
            assert_same_state(
                step(
                    DynamicsState {
                        value: val,
                        ..valid_input
                    },
                    st,
                    valid_def,
                    valid_dt,
                ),
                st,
                "step non-finite input.value",
            );
            assert_same_state(
                step(
                    DynamicsState {
                        velocity: val,
                        ..valid_input
                    },
                    st,
                    valid_def,
                    valid_dt,
                ),
                st,
                "step non-finite input.velocity",
            );
        }

        assert_same_state(
            kick(st, -0.0, valid_def),
            st,
            "kick neg-zero delta",
        );
        assert_same_state(
            kick(
                st,
                2.0,
                DynamicsDef {
                    frequency: -0.0,
                    ..valid_def
                },
            ),
            st,
            "kick neg-zero frequency",
        );
        assert_same_state(
            kick(
                st,
                2.0,
                DynamicsDef {
                    frequency: -1.0,
                    ..valid_def
                },
            ),
            st,
            "kick invalid def",
        );
        assert_same_state(
            step(valid_input, st, valid_def, -0.0),
            st,
            "step neg-zero dt",
        );
        assert_same_state(
            step(valid_input, st, valid_def, -0.016),
            st,
            "step negative dt",
        );
        assert_same_state(
            step(
                valid_input,
                st,
                DynamicsDef {
                    damping: -0.1,
                    ..valid_def
                },
                valid_dt,
            ),
            st,
            "step invalid def",
        );
    }

    for val in non_finite {
        let bad_val = DynamicsState {
            value: val,
            velocity: 0.5,
        };
        assert_same_state(
            kick(bad_val, 2.0, valid_def),
            bad_val,
            "kick non-finite state.value",
        );
        assert_same_state(
            step(valid_input, bad_val, valid_def, valid_dt),
            bad_val,
            "step non-finite state.value",
        );

        let bad_vel = DynamicsState {
            value: 0.5,
            velocity: val,
        };
        assert_same_state(
            kick(bad_vel, 2.0, valid_def),
            bad_vel,
            "kick non-finite state.velocity",
        );
        assert_same_state(
            step(valid_input, bad_vel, valid_def, valid_dt),
            bad_vel,
            "step non-finite state.velocity",
        );
    }

    let neg_zero_state = DynamicsState {
        value: -0.0,
        velocity: -0.0,
    };
    assert_same_state(
        step(
            valid_input,
            neg_zero_state,
            DynamicsDef {
                frequency: -0.0,
                damping: 0.5,
                response: 1.0,
            },
            valid_dt,
        ),
        neg_zero_state,
        "step zero_freq neg_zero_state",
    );
    assert_same_state(
        step(
            valid_input,
            DynamicsState {
                value: 1.5,
                velocity: -0.0,
            },
            DynamicsDef {
                frequency: -0.0,
                damping: 0.5,
                response: 1.0,
            },
            0.25,
        ),
        DynamicsState {
            value: 1.5,
            velocity: -0.0,
        },
        "step zero_freq neg_zero_velocity",
    );
    assert_same_state(
        step(
            DynamicsState {
                value: -0.0,
                velocity: -0.0,
            },
            neg_zero_state,
            DynamicsDef {
                frequency: 2.0,
                damping: 0.5,
                response: 2.0,
            },
            valid_dt,
        ),
        neg_zero_state,
        "step equilibrium zero_lag neg_zero",
    );
    assert_same_state(
        step(
            DynamicsState {
                value: 5.0,
                velocity: -0.0,
            },
            DynamicsState {
                value: 5.0,
                velocity: -0.0,
            },
            valid_def,
            valid_dt,
        ),
        DynamicsState {
            value: 5.0,
            velocity: -0.0,
        },
        "step equilibrium nonzero_val neg_zero_vel",
    );
    let kicked_neg_zero_val = kick(
        DynamicsState {
            value: -0.0,
            velocity: 1.0,
        },
        2.0,
        valid_def,
    );
    assert_same_f64(
        kicked_neg_zero_val.value,
        -0.0,
        "kick preserves neg_zero value",
    );
}
