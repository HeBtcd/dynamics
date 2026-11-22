use std::fs;
use std::path::Path;

use dynamics::{DynamicsDef, DynamicsPrecision, DynamicsState, step, try_stop};
use serde::Deserialize;

const TOLERANCE: f64 = 1e-12;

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
    input: StateDto,
    dt: f64,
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
    step_cases: Vec<StepCase>,
    try_stop_cases: Vec<TryStopCase>,
    trajectory_cases: Vec<TrajectoryCase>,
}

fn load_suite() -> VectorSuite {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../vectors.json");
    let raw = fs::read_to_string(&path).expect("failed to read vectors.json");
    serde_json::from_str(&raw).expect("failed to parse vectors.json")
}

fn assert_close(actual: f64, expected: f64, context: &str) {
    let diff = (actual - expected).abs();
    assert!(
        actual.is_finite() && diff <= TOLERANCE,
        "{context}: expected {expected}, got {actual} (diff={diff})"
    );
}

fn assert_state_close(actual: DynamicsState, expected: DynamicsState, context: &str) {
    assert_close(actual.value, expected.value, &format!("{context}.value"));
    assert_close(
        actual.velocity,
        expected.velocity,
        &format!("{context}.velocity"),
    );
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
fn non_finite_step_inputs() {
    let non_finite = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
    let valid_input = DynamicsState {
        value: 3.0,
        velocity: 1.5,
    };
    let valid_state = DynamicsState {
        value: 1.25,
        velocity: -0.75,
    };
    let valid_def = DynamicsDef {
        frequency: 2.0,
        damping: 0.5,
        response: 1.0,
    };
    let valid_dt = 0.02;

    for val in non_finite {
        assert_same_state(
            step(valid_input, valid_state, valid_def, val),
            valid_state,
            "step non-finite dt",
        );
        assert_same_state(
            step(
                valid_input,
                valid_state,
                DynamicsDef {
                    frequency: val,
                    ..valid_def
                },
                valid_dt,
            ),
            valid_state,
            "step non-finite frequency",
        );
        assert_same_state(
            step(
                valid_input,
                valid_state,
                DynamicsDef {
                    damping: val,
                    ..valid_def
                },
                valid_dt,
            ),
            valid_state,
            "step non-finite damping",
        );
        assert_same_state(
            step(
                valid_input,
                valid_state,
                DynamicsDef {
                    response: val,
                    ..valid_def
                },
                valid_dt,
            ),
            valid_state,
            "step non-finite response",
        );
        assert_same_state(
            step(
                DynamicsState {
                    value: val,
                    ..valid_input
                },
                valid_state,
                valid_def,
                valid_dt,
            ),
            valid_state,
            "step non-finite input.value",
        );
        assert_same_state(
            step(
                DynamicsState {
                    velocity: val,
                    ..valid_input
                },
                valid_state,
                valid_def,
                valid_dt,
            ),
            valid_state,
            "step non-finite input.velocity",
        );
        let bad_state_val = DynamicsState {
            value: val,
            velocity: 0.5,
        };
        assert_same_state(
            step(valid_input, bad_state_val, valid_def, valid_dt),
            bad_state_val,
            "step non-finite state.value",
        );
        let bad_state_vel = DynamicsState {
            value: 0.5,
            velocity: val,
        };
        assert_same_state(
            step(valid_input, bad_state_vel, valid_def, valid_dt),
            bad_state_vel,
            "step non-finite state.velocity",
        );
    }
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
