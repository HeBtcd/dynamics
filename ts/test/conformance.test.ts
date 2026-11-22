import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  isValidDef,
  isValidPrecision,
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
  readonly input: DynamicsState;
  readonly dt: number;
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
  readonly step_cases: readonly StepCase[];
  readonly try_stop_cases: readonly TryStopCase[];
  readonly trajectory_cases: readonly TrajectoryCase[];
}

const TOLERANCE = 1e-12;

function loadSuite(): VectorSuite {
  const url = new URL("../../vectors.json", import.meta.url);
  const raw = readFileSync(url, "utf8");
  return JSON.parse(raw) as VectorSuite;
}

function toPrecision(dto: PrecisionDto): DynamicsPrecision {
  return { maximumError: dto.maximum_error };
}

function assertClose(actual: number, expected: number, context: string): void {
  const diff = Math.abs(actual - expected);
  assert.ok(
    Number.isFinite(actual) && diff <= TOLERANCE,
    `${context}: expected ${expected}, got ${actual} (diff=${diff})`,
  );
}

function assertStateClose(
  actual: DynamicsState,
  expected: DynamicsState,
  context: string,
): void {
  assertClose(actual.value, expected.value, `${context}.value`);
  assertClose(actual.velocity, expected.velocity, `${context}.velocity`);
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

test("non-finite step inputs", () => {
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
  const validInput: DynamicsState = { value: 3.0, velocity: 1.5 };
  const validState: DynamicsState = { value: 1.25, velocity: -0.75 };
  const validDef: DynamicsDef = { frequency: 2.0, damping: 0.5, response: 1.0 };
  const validDt = 0.02;

  for (const val of nonFinite) {
    assertSameState(
      step(validInput, validState, validDef, val),
      validState,
      "step non-finite dt",
    );
    assertSameState(
      step(validInput, validState, { ...validDef, frequency: val }, validDt),
      validState,
      "step non-finite frequency",
    );
    assertSameState(
      step(validInput, validState, { ...validDef, damping: val }, validDt),
      validState,
      "step non-finite damping",
    );
    assertSameState(
      step(validInput, validState, { ...validDef, response: val }, validDt),
      validState,
      "step non-finite response",
    );
    assertSameState(
      step({ ...validInput, value: val }, validState, validDef, validDt),
      validState,
      "step non-finite input.value",
    );
    assertSameState(
      step({ ...validInput, velocity: val }, validState, validDef, validDt),
      validState,
      "step non-finite input.velocity",
    );
    const badValState: DynamicsState = { value: val, velocity: 0.5 };
    assertSameState(
      step(validInput, badValState, validDef, validDt),
      badValState,
      "step non-finite state.value",
    );
    const badVelState: DynamicsState = { value: 0.5, velocity: val };
    assertSameState(
      step(validInput, badVelState, validDef, validDt),
      badVelState,
      "step non-finite state.velocity",
    );
  }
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
