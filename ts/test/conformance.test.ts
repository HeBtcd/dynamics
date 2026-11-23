import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  isValidDef,
  isValidPrecision,
  kick,
  step,
  tryStop,
} from "../src/index.ts";
import type {
  DynamicsDef,
  DynamicsPrecision,
  DynamicsState,
} from "../src/index.ts";

interface PrecisionDto {
  readonly maximum_error: number;
}

interface DefValidityCase {
  readonly name: string;
  readonly def: DynamicsDef;
  readonly expected_valid: boolean;
}

interface PrecisionValidityCase {
  readonly name: string;
  readonly precision: PrecisionDto;
  readonly expected_valid: boolean;
}

interface KickCase {
  readonly name: string;
  readonly state: DynamicsState;
  readonly delta_target: number;
  readonly def: DynamicsDef;
  readonly expected: DynamicsState;
}

interface StepCase {
  readonly name: string;
  readonly input: DynamicsState;
  readonly state: DynamicsState;
  readonly def: DynamicsDef;
  readonly dt: number;
  readonly expected: DynamicsState;
}

interface TryStopCase {
  readonly name: string;
  readonly state: DynamicsState;
  readonly target: number;
  readonly def: DynamicsDef;
  readonly precision: PrecisionDto;
  readonly expected_stopped: boolean;
  readonly expected_state: DynamicsState;
}

interface TrajectoryStep {
  readonly delta_target: number;
  readonly input: DynamicsState;
  readonly dt: number;
  readonly expected_after_kick: DynamicsState;
  readonly expected_state: DynamicsState;
  readonly expected_stopped: boolean;
}

interface TrajectoryCase {
  readonly name: string;
  readonly def: DynamicsDef;
  readonly initial_state: DynamicsState;
  readonly precision: PrecisionDto;
  readonly stop_target: number;
  readonly steps: readonly TrajectoryStep[];
  readonly expected_final_stopped: boolean;
  readonly expected_final_state: DynamicsState;
}

interface VectorSuite {
  readonly def_validity_cases: readonly DefValidityCase[];
  readonly precision_validity_cases: readonly PrecisionValidityCase[];
  readonly kick_cases: readonly KickCase[];
  readonly step_cases: readonly StepCase[];
  readonly try_stop_cases: readonly TryStopCase[];
  readonly trajectory_cases: readonly TrajectoryCase[];
}

const TOLERANCE = 1e-12;
const SEMIGROUP_TOLERANCE = 1e-11;

function loadSuite(): VectorSuite {
  const url = new URL("../../vectors.json", import.meta.url);
  const raw = readFileSync(url, "utf8");
  return JSON.parse(raw) as VectorSuite;
}

function toPrecision(dto: PrecisionDto): DynamicsPrecision {
  return { maximumError: dto.maximum_error };
}

function assertCloseWithin(
  actual: number,
  expected: number,
  tol: number,
  context: string,
): void {
  const diff = Math.abs(actual - expected);
  assert.ok(
    Number.isFinite(actual) && diff <= tol,
    `${context}: expected ${expected}, got ${actual} (diff=${diff}, tol=${tol})`,
  );
}

function assertStateWithin(
  actual: DynamicsState,
  expected: DynamicsState,
  tol: number,
  context: string,
): void {
  assertCloseWithin(actual.value, expected.value, tol, `${context}.value`);
  assertCloseWithin(actual.velocity, expected.velocity, tol, `${context}.velocity`);
}

function assertStateClose(
  actual: DynamicsState,
  expected: DynamicsState,
  context: string,
): void {
  assertStateWithin(actual, expected, TOLERANCE, context);
}

function assertSameNumber(actual: number, expected: number, context: string): void {
  if (Number.isNaN(expected)) {
    assert.ok(Number.isNaN(actual), `${context}: expected NaN, got ${actual}`);
    return;
  }
  assert.equal(
    Object.is(actual, expected),
    true,
    `${context}: expected ${expected}, got ${actual}`,
  );
}

function assertSameState(
  actual: DynamicsState,
  expected: DynamicsState,
  context: string,
): void {
  assertSameNumber(actual.value, expected.value, `${context}.value`);
  assertSameNumber(actual.velocity, expected.velocity, `${context}.velocity`);
}

test("conformance def validity vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.def_validity_cases.length > 0);
  for (const testCase of suite.def_validity_cases) {
    assert.equal(
      isValidDef(testCase.def),
      testCase.expected_valid,
      `def_validity case ${testCase.name}`,
    );
  }
});

test("conformance precision validity vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.precision_validity_cases.length > 0);
  for (const testCase of suite.precision_validity_cases) {
    assert.equal(
      isValidPrecision(toPrecision(testCase.precision)),
      testCase.expected_valid,
      `precision_validity case ${testCase.name}`,
    );
  }
});

test("conformance kick vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.kick_cases.length > 0);
  for (const testCase of suite.kick_cases) {
    const actual = kick(testCase.state, testCase.delta_target, testCase.def);
    assertStateClose(actual, testCase.expected, `kick case ${testCase.name}`);
  }
});

test("conformance step vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.step_cases.length > 0);
  for (const testCase of suite.step_cases) {
    const actual = step(testCase.input, testCase.state, testCase.def, testCase.dt);
    assertStateClose(actual, testCase.expected, `step case ${testCase.name}`);
  }
});

test("conformance tryStop vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.try_stop_cases.length > 0);
  for (const testCase of suite.try_stop_cases) {
    const result = tryStop(
      testCase.state,
      testCase.target,
      testCase.def,
      toPrecision(testCase.precision),
    );
    assert.equal(
      result.stopped,
      testCase.expected_stopped,
      `try_stop case ${testCase.name}`,
    );
    assertStateClose(
      result.state,
      testCase.expected_state,
      `try_stop case ${testCase.name}`,
    );
  }
});

test("conformance trajectory vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.trajectory_cases.length > 0);
  for (const testCase of suite.trajectory_cases) {
    const precision = toPrecision(testCase.precision);
    let state = testCase.initial_state;
    for (let idx = 0; idx < testCase.steps.length; idx += 1) {
      const stepVec = testCase.steps[idx];
      state = kick(state, stepVec.delta_target, testCase.def);
      assertStateClose(
        state,
        stepVec.expected_after_kick,
        `trajectory ${testCase.name} step ${idx} kick`,
      );
      state = step(stepVec.input, state, testCase.def, stepVec.dt);
      assertStateClose(
        state,
        stepVec.expected_state,
        `trajectory ${testCase.name} step ${idx}`,
      );
      const stepResult = tryStop(state, testCase.stop_target, testCase.def, precision);
      assert.equal(
        stepResult.stopped,
        stepVec.expected_stopped,
        `trajectory ${testCase.name} step ${idx}`,
      );
    }
    const finalResult = tryStop(state, testCase.stop_target, testCase.def, precision);
    assert.equal(
      finalResult.stopped,
      testCase.expected_final_stopped,
      `trajectory ${testCase.name} final`,
    );
    assertStateClose(
      finalResult.state,
      testCase.expected_final_state,
      `trajectory ${testCase.name} final`,
    );
  }
});

test("non-finite def and precision validity", () => {
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
  for (const val of nonFinite) {
    assert.equal(isValidDef({ frequency: val, damping: 0.5, response: 0.0 }), false);
    assert.equal(isValidDef({ frequency: 1.0, damping: val, response: 0.0 }), false);
    assert.equal(isValidDef({ frequency: 1.0, damping: 0.5, response: val }), false);
    assert.equal(isValidPrecision({ maximumError: val }), false);
  }
  assert.equal(isValidDef({ frequency: -0.0, damping: -0.0, response: -0.0 }), true);
  assert.equal(isValidPrecision({ maximumError: -0.0 }), false);
});

test("non-finite tryStop inputs", () => {
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
  const validState: DynamicsState = { value: 1.0, velocity: 0.0 };
  const validDef: DynamicsDef = { frequency: 2.0, damping: 0.5, response: 1.0 };
  const validPrecision: DynamicsPrecision = { maximumError: 0.1 };

  for (const val of nonFinite) {
    const badPrec = tryStop(validState, 1.0, validDef, { maximumError: val });
    assert.equal(badPrec.stopped, false);
    assertSameState(badPrec.state, validState, "tryStop non-finite precision");

    const badFreq = tryStop(
      validState,
      1.0,
      { ...validDef, frequency: val },
      validPrecision,
    );
    assert.equal(badFreq.stopped, false);
    assertSameState(badFreq.state, validState, "tryStop non-finite frequency");

    const badDamp = tryStop(
      validState,
      1.0,
      { ...validDef, damping: val },
      validPrecision,
    );
    assert.equal(badDamp.stopped, false);
    assertSameState(badDamp.state, validState, "tryStop non-finite damping");

    const badResp = tryStop(
      validState,
      1.0,
      { ...validDef, response: val },
      validPrecision,
    );
    assert.equal(badResp.stopped, false);
    assertSameState(badResp.state, validState, "tryStop non-finite response");

    const badTarget = tryStop(validState, val, validDef, validPrecision);
    assert.equal(badTarget.stopped, false);
    assertSameState(badTarget.state, validState, "tryStop non-finite target");

    const badValState: DynamicsState = { value: val, velocity: 0.0 };
    const badStateVal = tryStop(badValState, 1.0, validDef, validPrecision);
    assert.equal(badStateVal.stopped, false);
    assertSameState(badStateVal.state, badValState, "tryStop non-finite state.value");

    const badVelState: DynamicsState = { value: 1.0, velocity: val };
    const badStateVel = tryStop(badVelState, 1.0, validDef, validPrecision);
    assert.equal(badStateVel.stopped, false);
    assertSameState(badStateVel.state, badVelState, "tryStop non-finite state.velocity");
  }
});

test("step semigroup invariance", () => {
  const cases: readonly {
    readonly name: string;
    readonly def: DynamicsDef;
    readonly input: DynamicsState;
    readonly state: DynamicsState;
    readonly dt: number;
    readonly substeps: number;
  }[] = [
    {
      name: "undamped_ramp",
      def: { frequency: 2.0, damping: 0.0, response: 1.5 },
      input: { value: 1.0, velocity: 4.0 },
      state: { value: -2.0, velocity: 3.0 },
      dt: 0.4,
      substeps: 16,
    },
    {
      name: "underdamped_step",
      def: { frequency: 2.0, damping: 0.5, response: 1.0 },
      input: { value: 5.0, velocity: 0.0 },
      state: { value: -1.0, velocity: 2.0 },
      dt: 0.5,
      substeps: 20,
    },
    {
      name: "underdamped_ramp",
      def: { frequency: 2.0, damping: 0.5, response: 0.5 },
      input: { value: 2.0, velocity: 3.0 },
      state: { value: 0.5, velocity: -1.0 },
      dt: 0.5,
      substeps: 20,
    },
    {
      name: "near_critical_underdamped_small",
      def: { frequency: 2.0, damping: 1.0 - 1e-9, response: 1.0 },
      input: { value: 10.0, velocity: 0.0 },
      state: { value: 0.0, velocity: 0.0 },
      dt: 0.1,
      substeps: 10,
    },
    {
      name: "near_critical_underdamped_ramp",
      def: { frequency: 2.0, damping: 1.0 - 1e-9, response: 1.0 },
      input: { value: 3.0, velocity: 1.5 },
      state: { value: -2.0, velocity: 0.5 },
      dt: 0.8,
      substeps: 8,
    },
    {
      name: "critical_step",
      def: { frequency: 1.5, damping: 1.0, response: 1.0 },
      input: { value: 4.0, velocity: 0.0 },
      state: { value: -1.0, velocity: 2.0 },
      dt: 0.5,
      substeps: 10,
    },
    {
      name: "critical_ramp",
      def: { frequency: 1.5, damping: 1.0, response: 1.0 },
      input: { value: 4.0, velocity: 2.5 },
      state: { value: 1.0, velocity: 0.5 },
      dt: 0.5,
      substeps: 10,
    },
    {
      name: "near_critical_overdamped_small",
      def: { frequency: 2.0, damping: 1.0 + 1e-9, response: 1.0 },
      input: { value: 10.0, velocity: 0.0 },
      state: { value: 0.0, velocity: 0.0 },
      dt: 0.1,
      substeps: 10,
    },
    {
      name: "near_critical_overdamped_ramp",
      def: { frequency: 2.0, damping: 1.0 + 1e-9, response: 0.5 },
      input: { value: 10.0, velocity: 2.0 },
      state: { value: -5.0, velocity: 3.0 },
      dt: 0.8,
      substeps: 8,
    },
    {
      name: "overdamped_step",
      def: { frequency: 1.5, damping: 2.0, response: 0.5 },
      input: { value: -2.0, velocity: 0.0 },
      state: { value: 1.0, velocity: 0.75 },
      dt: 0.5,
      substeps: 16,
    },
    {
      name: "overdamped_ramp",
      def: { frequency: 1.0, damping: 2.0, response: 1.0 },
      input: { value: -2.0, velocity: -1.5 },
      state: { value: 1.0, velocity: 0.75 },
      dt: 0.5,
      substeps: 16,
    },
    {
      name: "overdamped_thousand_ramp",
      def: { frequency: 1.0, damping: 1000.0, response: 1.0 },
      input: { value: 5.0, velocity: 2.0 },
      state: { value: 1.0, velocity: -1.0 },
      dt: 5.0,
      substeps: 25,
    },
    {
      name: "zero_lag_ramp",
      def: { frequency: 2.0, damping: 0.7, response: 2.0 },
      input: { value: -3.0, velocity: 6.0 },
      state: { value: 0.0, velocity: 0.0 },
      dt: 0.6,
      substeps: 12,
    },
    {
      name: "predictive_lead_ramp",
      def: { frequency: 2.0, damping: 0.8, response: 3.0 },
      input: { value: 1.0, velocity: -4.0 },
      state: { value: 2.0, velocity: 1.0 },
      dt: 0.5,
      substeps: 10,
    },
    {
      name: "negative_response_ramp",
      def: { frequency: 2.0, damping: 0.7, response: -1.5 },
      input: { value: 2.0, velocity: 3.0 },
      state: { value: -1.0, velocity: 0.5 },
      dt: 0.5,
      substeps: 10,
    },
  ];

  for (const testCase of cases) {
    const oneShot = step(testCase.input, testCase.state, testCase.def, testCase.dt);
    const subDt = testCase.dt / testCase.substeps;
    let curState = testCase.state;
    let curVal = testCase.input.value;
    for (let i = 0; i < testCase.substeps; i += 1) {
      curState = step(
        { value: curVal, velocity: testCase.input.velocity },
        curState,
        testCase.def,
        subDt,
      );
      curVal += testCase.input.velocity * subDt;
    }
    assertStateWithin(
      curState,
      oneShot,
      SEMIGROUP_TOLERANCE,
      `semigroup ${testCase.name}`,
    );
  }
});

test("non-finite and neg-zero kick and step", () => {
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
  const validInput: DynamicsState = { value: 3.0, velocity: 1.5 };
  const validDef: DynamicsDef = { frequency: 2.0, damping: 0.5, response: 1.0 };
  const validDt = 0.02;
  const probeStates: readonly DynamicsState[] = [
    { value: 1.25, velocity: -3.5 },
    { value: -0.0, velocity: -0.0 },
  ];

  assert.equal(Object.is(0.0, -0.0), false);

  for (const st of probeStates) {
    for (const val of nonFinite) {
      assertSameState(kick(st, val, validDef), st, "kick non-finite delta");
      assertSameState(kick(st, 2.0, { ...validDef, frequency: val }), st, "kick non-finite frequency");
      assertSameState(kick(st, 2.0, { ...validDef, damping: val }), st, "kick non-finite damping");
      assertSameState(kick(st, 2.0, { ...validDef, response: val }), st, "kick non-finite response");

      assertSameState(step(validInput, st, validDef, val), st, "step non-finite dt");
      assertSameState(step(validInput, st, { ...validDef, frequency: val }, validDt), st, "step non-finite frequency");
      assertSameState(step(validInput, st, { ...validDef, damping: val }, validDt), st, "step non-finite damping");
      assertSameState(step(validInput, st, { ...validDef, response: val }, validDt), st, "step non-finite response");
      assertSameState(step({ ...validInput, value: val }, st, validDef, validDt), st, "step non-finite input.value");
      assertSameState(step({ ...validInput, velocity: val }, st, validDef, validDt), st, "step non-finite input.velocity");
    }

    assertSameState(kick(st, -0.0, validDef), st, "kick neg-zero delta");
    assertSameState(kick(st, 2.0, { ...validDef, frequency: -0.0 }), st, "kick neg-zero frequency");
    assertSameState(kick(st, 2.0, { ...validDef, frequency: -1.0 }), st, "kick invalid def");
    assertSameState(step(validInput, st, validDef, -0.0), st, "step neg-zero dt");
    assertSameState(step(validInput, st, validDef, -0.016), st, "step negative dt");
    assertSameState(step(validInput, st, { ...validDef, damping: -0.1 }, validDt), st, "step invalid def");
  }

  for (const val of nonFinite) {
    const badVal: DynamicsState = { value: val, velocity: 0.5 };
    assertSameState(kick(badVal, 2.0, validDef), badVal, "kick non-finite state.value");
    assertSameState(step(validInput, badVal, validDef, validDt), badVal, "step non-finite state.value");

    const badVel: DynamicsState = { value: 0.5, velocity: val };
    assertSameState(kick(badVel, 2.0, validDef), badVel, "kick non-finite state.velocity");
    assertSameState(step(validInput, badVel, validDef, validDt), badVel, "step non-finite state.velocity");
  }

  const negZeroState: DynamicsState = { value: -0.0, velocity: -0.0 };
  assertSameState(
    step(validInput, negZeroState, { frequency: -0.0, damping: 0.5, response: 1.0 }, validDt),
    negZeroState,
    "step zero_freq neg_zero_state",
  );
  assertSameState(
    step(validInput, { value: 1.5, velocity: -0.0 }, { frequency: -0.0, damping: 0.5, response: 1.0 }, 0.25),
    { value: 1.5, velocity: -0.0 },
    "step zero_freq neg_zero_velocity",
  );
  assertSameState(
    step({ value: -0.0, velocity: -0.0 }, negZeroState, { frequency: 2.0, damping: 0.5, response: 2.0 }, validDt),
    negZeroState,
    "step equilibrium zero_lag neg_zero",
  );
  assertSameState(
    step({ value: 5.0, velocity: -0.0 }, { value: 5.0, velocity: -0.0 }, validDef, validDt),
    { value: 5.0, velocity: -0.0 },
    "step equilibrium nonzero_val neg_zero_vel",
  );
  const kickedNegZero = kick({ value: -0.0, velocity: 1.0 }, 2.0, validDef);
  assertSameNumber(kickedNegZero.value, -0.0, "kick preserves neg_zero value");
});
