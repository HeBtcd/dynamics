using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using System.Text.Json.Serialization;
using Dynamics;

namespace Dynamics.Tests
{
    public sealed class DefDto
    {
        [JsonPropertyName("frequency")]
        public double Frequency { get; set; }

        [JsonPropertyName("damping")]
        public double Damping { get; set; }

        [JsonPropertyName("response")]
        public double Response { get; set; }

        public DynamicsDef ToDynamicsDef() => new DynamicsDef(Frequency, Damping, Response);
    }

    public sealed class StateDto
    {
        [JsonPropertyName("value")]
        public double Value { get; set; }

        [JsonPropertyName("velocity")]
        public double Velocity { get; set; }

        public DynamicsState ToDynamicsState() => new DynamicsState(Value, Velocity);
    }

    public sealed class PrecisionDto
    {
        [JsonPropertyName("maximum_error")]
        public double MaximumError { get; set; }

        public DynamicsPrecision ToDynamicsPrecision() => new DynamicsPrecision(MaximumError);
    }

    public sealed class DefValidityCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("def")]
        public DefDto Def { get; set; } = new DefDto();

        [JsonPropertyName("expected_valid")]
        public bool ExpectedValid { get; set; }
    }

    public sealed class PrecisionValidityCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("precision")]
        public PrecisionDto Precision { get; set; } = new PrecisionDto();

        [JsonPropertyName("expected_valid")]
        public bool ExpectedValid { get; set; }
    }

    public sealed class KickCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("state")]
        public StateDto State { get; set; } = new StateDto();

        [JsonPropertyName("delta_target")]
        public double DeltaTarget { get; set; }

        [JsonPropertyName("def")]
        public DefDto Def { get; set; } = new DefDto();

        [JsonPropertyName("expected")]
        public StateDto Expected { get; set; } = new StateDto();
    }

    public sealed class StepCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("input")]
        public StateDto Input { get; set; } = new StateDto();

        [JsonPropertyName("state")]
        public StateDto State { get; set; } = new StateDto();

        [JsonPropertyName("def")]
        public DefDto Def { get; set; } = new DefDto();

        [JsonPropertyName("dt")]
        public double Dt { get; set; }

        [JsonPropertyName("expected")]
        public StateDto Expected { get; set; } = new StateDto();
    }

    public sealed class TryStopCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("state")]
        public StateDto State { get; set; } = new StateDto();

        [JsonPropertyName("target")]
        public double Target { get; set; }

        [JsonPropertyName("def")]
        public DefDto Def { get; set; } = new DefDto();

        [JsonPropertyName("precision")]
        public PrecisionDto Precision { get; set; } = new PrecisionDto();

        [JsonPropertyName("expected_stopped")]
        public bool ExpectedStopped { get; set; }

        [JsonPropertyName("expected_state")]
        public StateDto ExpectedState { get; set; } = new StateDto();
    }

    public sealed class TrajectoryStep
    {
        [JsonPropertyName("delta_target")]
        public double DeltaTarget { get; set; }

        [JsonPropertyName("input")]
        public StateDto Input { get; set; } = new StateDto();

        [JsonPropertyName("dt")]
        public double Dt { get; set; }

        [JsonPropertyName("expected_after_kick")]
        public StateDto ExpectedAfterKick { get; set; } = new StateDto();

        [JsonPropertyName("expected_state")]
        public StateDto ExpectedState { get; set; } = new StateDto();

        [JsonPropertyName("expected_stopped")]
        public bool ExpectedStopped { get; set; }
    }

    public sealed class TrajectoryCase
    {
        [JsonPropertyName("name")]
        public string Name { get; set; } = string.Empty;

        [JsonPropertyName("def")]
        public DefDto Def { get; set; } = new DefDto();

        [JsonPropertyName("initial_state")]
        public StateDto InitialState { get; set; } = new StateDto();

        [JsonPropertyName("precision")]
        public PrecisionDto Precision { get; set; } = new PrecisionDto();

        [JsonPropertyName("stop_target")]
        public double StopTarget { get; set; }

        [JsonPropertyName("steps")]
        public List<TrajectoryStep> Steps { get; set; } = new List<TrajectoryStep>();

        [JsonPropertyName("expected_final_stopped")]
        public bool ExpectedFinalStopped { get; set; }

        [JsonPropertyName("expected_final_state")]
        public StateDto ExpectedFinalState { get; set; } = new StateDto();
    }

    public sealed class VectorSuite
    {
        [JsonPropertyName("def_validity_cases")]
        public List<DefValidityCase> DefValidityCases { get; set; } = new List<DefValidityCase>();

        [JsonPropertyName("precision_validity_cases")]
        public List<PrecisionValidityCase> PrecisionValidityCases { get; set; } = new List<PrecisionValidityCase>();

        [JsonPropertyName("kick_cases")]
        public List<KickCase> KickCases { get; set; } = new List<KickCase>();

        [JsonPropertyName("step_cases")]
        public List<StepCase> StepCases { get; set; } = new List<StepCase>();

        [JsonPropertyName("try_stop_cases")]
        public List<TryStopCase> TryStopCases { get; set; } = new List<TryStopCase>();

        [JsonPropertyName("trajectory_cases")]
        public List<TrajectoryCase> TrajectoryCases { get; set; } = new List<TrajectoryCase>();
    }

    public static class Program
    {
        private const double Tolerance = 1e-12;
        private const double SemigroupTolerance = 1e-11;

        public static int Main()
        {
            try
            {
                string vectorsPath = LocateVectorsFile();
                string json = File.ReadAllText(vectorsPath);
                VectorSuite? suite = JsonSerializer.Deserialize<VectorSuite>(json);
                if (suite is null)
                {
                    throw new InvalidOperationException("Failed to deserialize vectors.json");
                }

                int defValidityTests = RunDefValidityVectors(suite);
                int precisionValidityTests = RunPrecisionValidityVectors(suite);
                int kickTests = RunKickVectors(suite);
                int stepTests = RunStepVectors(suite);
                int tryStopTests = RunTryStopVectors(suite);
                int trajectoryTests = RunTrajectoryVectors(suite);
                int semigroupTests = RunSemigroupInvarianceTests();
                int nonFiniteTests = RunNonFiniteTests() + RunKickAndStepEdgeTests();

                int totalTests =
                    defValidityTests
                    + precisionValidityTests
                    + kickTests
                    + stepTests
                    + tryStopTests
                    + trajectoryTests
                    + semigroupTests
                    + nonFiniteTests;

                Console.WriteLine(
                    $"C# conformance passed: total={totalTests} "
                    + $"(def_validity={defValidityTests}, "
                    + $"precision_validity={precisionValidityTests}, "
                    + $"kick={kickTests}, "
                    + $"step={stepTests}, "
                    + $"try_stop={tryStopTests}, "
                    + $"trajectory={trajectoryTests}, "
                    + $"semigroup={semigroupTests}, "
                    + $"non_finite={nonFiniteTests})");

                return 0;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"C# conformance failed: {ex.Message}");
                return 1;
            }
        }

        private static string LocateVectorsFile()
        {
            string? fromBase = WalkUpForFile(AppContext.BaseDirectory, "vectors.json");
            if (fromBase is not null)
            {
                return fromBase;
            }

            string? fromCwd = WalkUpForFile(Directory.GetCurrentDirectory(), "vectors.json");
            if (fromCwd is not null)
            {
                return fromCwd;
            }

            throw new FileNotFoundException("Unable to locate vectors.json");
        }

        private static string? WalkUpForFile(string startDirectory, string fileName)
        {
            if (string.IsNullOrWhiteSpace(startDirectory))
            {
                return null;
            }

            DirectoryInfo? dir = new DirectoryInfo(startDirectory);
            while (dir is not null)
            {
                string candidate = Path.Combine(dir.FullName, fileName);
                if (File.Exists(candidate))
                {
                    return candidate;
                }

                dir = dir.Parent;
            }

            return null;
        }

        private static void AssertTrue(bool condition, string message)
        {
            if (!condition)
            {
                throw new InvalidOperationException(message);
            }
        }

        private static void AssertCloseWithin(double actual, double expected, double tol, string context)
        {
            double diff = Math.Abs(actual - expected);
            if (!double.IsFinite(actual) || diff > tol)
            {
                throw new InvalidOperationException(
                    $"{context}: expected {expected}, got {actual} (diff={diff}, tol={tol})");
            }
        }

        private static void AssertStateWithin(in DynamicsState actual, in DynamicsState expected, double tol, string context)
        {
            AssertCloseWithin(actual.Value, expected.Value, tol, $"{context}.Value");
            AssertCloseWithin(actual.Velocity, expected.Velocity, tol, $"{context}.Velocity");
        }

        private static void AssertStateClose(in DynamicsState actual, in DynamicsState expected, string context)
        {
            AssertStateWithin(actual, expected, Tolerance, context);
        }

        private static void AssertSameDouble(double actual, double expected, string context)
        {
            if (double.IsNaN(expected))
            {
                AssertTrue(double.IsNaN(actual), $"{context}: expected NaN, got {actual}");
                return;
            }

            long actualBits = BitConverter.DoubleToInt64Bits(actual);
            long expectedBits = BitConverter.DoubleToInt64Bits(expected);
            AssertTrue(actualBits == expectedBits, $"{context}: expected {expected}, got {actual}");
        }

        private static void AssertSameState(in DynamicsState actual, in DynamicsState expected, string context)
        {
            AssertSameDouble(actual.Value, expected.Value, $"{context}.Value");
            AssertSameDouble(actual.Velocity, expected.Velocity, $"{context}.Velocity");
        }

        private static int RunDefValidityVectors(VectorSuite suite)
        {
            AssertTrue(suite.DefValidityCases.Count > 0, "def_validity_cases must not be empty");
            foreach (DefValidityCase testCase in suite.DefValidityCases)
            {
                DynamicsDef def = testCase.Def.ToDynamicsDef();
                AssertTrue(
                    def.IsValid() == testCase.ExpectedValid,
                    $"def_validity case {testCase.Name}: expected {testCase.ExpectedValid}, got {def.IsValid()}");
            }

            return suite.DefValidityCases.Count;
        }

        private static int RunPrecisionValidityVectors(VectorSuite suite)
        {
            AssertTrue(suite.PrecisionValidityCases.Count > 0, "precision_validity_cases must not be empty");
            foreach (PrecisionValidityCase testCase in suite.PrecisionValidityCases)
            {
                DynamicsPrecision precision = testCase.Precision.ToDynamicsPrecision();
                AssertTrue(
                    precision.IsValid() == testCase.ExpectedValid,
                    $"precision_validity case {testCase.Name}: expected {testCase.ExpectedValid}, got {precision.IsValid()}");
            }

            return suite.PrecisionValidityCases.Count;
        }

        private static int RunKickVectors(VectorSuite suite)
        {
            AssertTrue(suite.KickCases.Count > 0, "kick_cases must not be empty");
            foreach (KickCase testCase in suite.KickCases)
            {
                DynamicsState actual = DynamicsFilter.Kick(
                    testCase.State.ToDynamicsState(),
                    testCase.DeltaTarget,
                    testCase.Def.ToDynamicsDef());
                AssertStateClose(actual, testCase.Expected.ToDynamicsState(), $"kick case {testCase.Name}");
            }

            return suite.KickCases.Count;
        }

        private static int RunStepVectors(VectorSuite suite)
        {
            AssertTrue(suite.StepCases.Count > 0, "step_cases must not be empty");
            foreach (StepCase testCase in suite.StepCases)
            {
                DynamicsState actual = DynamicsFilter.Step(
                    testCase.Input.ToDynamicsState(),
                    testCase.State.ToDynamicsState(),
                    testCase.Def.ToDynamicsDef(),
                    testCase.Dt);
                AssertStateClose(actual, testCase.Expected.ToDynamicsState(), $"step case {testCase.Name}");
            }

            return suite.StepCases.Count;
        }

        private static int RunTryStopVectors(VectorSuite suite)
        {
            AssertTrue(suite.TryStopCases.Count > 0, "try_stop_cases must not be empty");
            foreach (TryStopCase testCase in suite.TryStopCases)
            {
                bool stopped = DynamicsRest.TryStop(
                    testCase.State.ToDynamicsState(),
                    testCase.Target,
                    testCase.Def.ToDynamicsDef(),
                    testCase.Precision.ToDynamicsPrecision(),
                    out DynamicsState nextState);

                AssertTrue(
                    stopped == testCase.ExpectedStopped,
                    $"try_stop case {testCase.Name}: expected stopped={testCase.ExpectedStopped}, got {stopped}");
                AssertStateClose(
                    nextState,
                    testCase.ExpectedState.ToDynamicsState(),
                    $"try_stop case {testCase.Name}");
            }

            return suite.TryStopCases.Count;
        }

        private static int RunTrajectoryVectors(VectorSuite suite)
        {
            AssertTrue(suite.TrajectoryCases.Count > 0, "trajectory_cases must not be empty");
            foreach (TrajectoryCase testCase in suite.TrajectoryCases)
            {
                DynamicsDef def = testCase.Def.ToDynamicsDef();
                DynamicsPrecision precision = testCase.Precision.ToDynamicsPrecision();
                DynamicsState state = testCase.InitialState.ToDynamicsState();

                for (int idx = 0; idx < testCase.Steps.Count; idx++)
                {
                    TrajectoryStep stepVec = testCase.Steps[idx];
                    state = DynamicsFilter.Kick(state, stepVec.DeltaTarget, def);
                    AssertStateClose(
                        state,
                        stepVec.ExpectedAfterKick.ToDynamicsState(),
                        $"trajectory {testCase.Name} step {idx} kick");
                    state = DynamicsFilter.Step(stepVec.Input.ToDynamicsState(), state, def, stepVec.Dt);
                    AssertStateClose(
                        state,
                        stepVec.ExpectedState.ToDynamicsState(),
                        $"trajectory {testCase.Name} step {idx}");
                    bool stepStopped = DynamicsRest.TryStop(state, testCase.StopTarget, def, precision, out _);
                    AssertTrue(
                        stepStopped == stepVec.ExpectedStopped,
                        $"trajectory {testCase.Name} step {idx}: expected stopped={stepVec.ExpectedStopped}, got {stepStopped}");
                }

                bool finalStopped = DynamicsRest.TryStop(
                    state,
                    testCase.StopTarget,
                    def,
                    precision,
                    out DynamicsState finalState);
                AssertTrue(
                    finalStopped == testCase.ExpectedFinalStopped,
                    $"trajectory {testCase.Name} final: expected stopped={testCase.ExpectedFinalStopped}, got {finalStopped}");
                AssertStateClose(
                    finalState,
                    testCase.ExpectedFinalState.ToDynamicsState(),
                    $"trajectory {testCase.Name} final");
            }

            return suite.TrajectoryCases.Count;
        }

        private static int RunNonFiniteTests()
        {
            double[] nonFinite = { double.NaN, double.PositiveInfinity, double.NegativeInfinity };
            DynamicsState validState = new DynamicsState(1.25, -0.75);
            DynamicsDef validDef = new DynamicsDef(2.0, 0.5, 1.0);
            DynamicsPrecision validPrecision = new DynamicsPrecision(0.1);
            int count = 0;

            AssertTrue(new DynamicsDef(-0.0, -0.0, -0.0).IsValid(), "negative zero def should be valid");
            count++;
            AssertTrue(!new DynamicsPrecision(-0.0).IsValid(), "negative zero precision should be invalid");
            count++;

            foreach (double val in nonFinite)
            {
                AssertTrue(!new DynamicsDef(val, 0.5, 0.0).IsValid(), "non-finite frequency invalid");
                count++;
                AssertTrue(!new DynamicsDef(1.0, val, 0.0).IsValid(), "non-finite damping invalid");
                count++;
                AssertTrue(!new DynamicsDef(1.0, 0.5, val).IsValid(), "non-finite response invalid");
                count++;
                AssertTrue(!new DynamicsPrecision(val).IsValid(), "non-finite precision invalid");
                count++;

                bool stopped = DynamicsRest.TryStop(validState, 1.25, validDef, new DynamicsPrecision(val), out DynamicsState outState);
                AssertTrue(!stopped, "try_stop non-finite precision");
                AssertSameState(outState, validState, "try_stop non-finite precision state");
                count++;

                stopped = DynamicsRest.TryStop(validState, 1.25, new DynamicsDef(val, 0.5, 1.0), validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite frequency");
                AssertSameState(outState, validState, "try_stop non-finite frequency state");
                count++;

                stopped = DynamicsRest.TryStop(validState, 1.25, new DynamicsDef(2.0, val, 1.0), validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite damping");
                AssertSameState(outState, validState, "try_stop non-finite damping state");
                count++;

                stopped = DynamicsRest.TryStop(validState, 1.25, new DynamicsDef(2.0, 0.5, val), validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite response");
                AssertSameState(outState, validState, "try_stop non-finite response state");
                count++;

                stopped = DynamicsRest.TryStop(validState, val, validDef, validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite target");
                AssertSameState(outState, validState, "try_stop non-finite target state");
                count++;

                DynamicsState badStopValState = new DynamicsState(val, 0.0);
                stopped = DynamicsRest.TryStop(badStopValState, 1.0, validDef, validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite state.Value");
                AssertSameState(outState, badStopValState, "try_stop non-finite state.Value state");
                count++;

                DynamicsState badStopVelState = new DynamicsState(1.0, val);
                stopped = DynamicsRest.TryStop(badStopVelState, 1.0, validDef, validPrecision, out outState);
                AssertTrue(!stopped, "try_stop non-finite state.Velocity");
                AssertSameState(outState, badStopVelState, "try_stop non-finite state.Velocity state");
                count++;
            }

            return count;
        }

        private static int RunSemigroupInvarianceTests()
        {
            (string Name, DynamicsDef Def, DynamicsState Input, DynamicsState State, double Dt, int Substeps)[] cases =
            {
                ("undamped_ramp", new DynamicsDef(2.0, 0.0, 1.5), new DynamicsState(1.0, 4.0), new DynamicsState(-2.0, 3.0), 0.4, 16),
                ("underdamped_step", new DynamicsDef(2.0, 0.5, 1.0), new DynamicsState(5.0, 0.0), new DynamicsState(-1.0, 2.0), 0.5, 20),
                ("underdamped_ramp", new DynamicsDef(2.0, 0.5, 0.5), new DynamicsState(2.0, 3.0), new DynamicsState(0.5, -1.0), 0.5, 20),
                ("near_critical_underdamped_small", new DynamicsDef(2.0, 1.0 - 1e-9, 1.0), new DynamicsState(10.0, 0.0), new DynamicsState(0.0, 0.0), 0.1, 10),
                ("near_critical_underdamped_ramp", new DynamicsDef(2.0, 1.0 - 1e-9, 1.0), new DynamicsState(3.0, 1.5), new DynamicsState(-2.0, 0.5), 0.8, 8),
                ("critical_step", new DynamicsDef(1.5, 1.0, 1.0), new DynamicsState(4.0, 0.0), new DynamicsState(-1.0, 2.0), 0.5, 10),
                ("critical_ramp", new DynamicsDef(1.5, 1.0, 1.0), new DynamicsState(4.0, 2.5), new DynamicsState(1.0, 0.5), 0.5, 10),
                ("near_critical_overdamped_small", new DynamicsDef(2.0, 1.0 + 1e-9, 1.0), new DynamicsState(10.0, 0.0), new DynamicsState(0.0, 0.0), 0.1, 10),
                ("near_critical_overdamped_ramp", new DynamicsDef(2.0, 1.0 + 1e-9, 0.5), new DynamicsState(10.0, 2.0), new DynamicsState(-5.0, 3.0), 0.8, 8),
                ("overdamped_step", new DynamicsDef(1.5, 2.0, 0.5), new DynamicsState(-2.0, 0.0), new DynamicsState(1.0, 0.75), 0.5, 16),
                ("overdamped_ramp", new DynamicsDef(1.0, 2.0, 1.0), new DynamicsState(-2.0, -1.5), new DynamicsState(1.0, 0.75), 0.5, 16),
                ("overdamped_thousand_ramp", new DynamicsDef(1.0, 1000.0, 1.0), new DynamicsState(5.0, 2.0), new DynamicsState(1.0, -1.0), 5.0, 25),
                ("zero_lag_ramp", new DynamicsDef(2.0, 0.7, 2.0), new DynamicsState(-3.0, 6.0), new DynamicsState(0.0, 0.0), 0.6, 12),
                ("predictive_lead_ramp", new DynamicsDef(2.0, 0.8, 3.0), new DynamicsState(1.0, -4.0), new DynamicsState(2.0, 1.0), 0.5, 10),
                ("negative_response_ramp", new DynamicsDef(2.0, 0.7, -1.5), new DynamicsState(2.0, 3.0), new DynamicsState(-1.0, 0.5), 0.5, 10)
            };

            foreach ((string name, DynamicsDef def, DynamicsState input, DynamicsState initialState, double dt, int substeps) in cases)
            {
                DynamicsState oneShot = DynamicsFilter.Step(input, initialState, def, dt);
                double subDt = dt / substeps;
                DynamicsState curState = initialState;
                double curVal = input.Value;
                for (int i = 0; i < substeps; i++)
                {
                    DynamicsState subInput = new DynamicsState(curVal, input.Velocity);
                    curState = DynamicsFilter.Step(subInput, curState, def, subDt);
                    curVal += input.Velocity * subDt;
                }

                AssertStateWithin(curState, oneShot, SemigroupTolerance, $"semigroup {name}");
            }

            return cases.Length;
        }

        private static int RunKickAndStepEdgeTests()
        {
            double[] nonFinite = { double.NaN, double.PositiveInfinity, double.NegativeInfinity };
            DynamicsState validInput = new DynamicsState(3.0, 1.5);
            DynamicsDef validDef = new DynamicsDef(2.0, 0.5, 1.0);
            double validDt = 0.02;
            DynamicsState[] probeStates =
            {
                new DynamicsState(1.25, -3.5),
                new DynamicsState(-0.0, -0.0)
            };
            int count = 0;

            AssertTrue(
                BitConverter.DoubleToInt64Bits(0.0) != BitConverter.DoubleToInt64Bits(-0.0),
                "signed zero representation check");
            count++;

            foreach (DynamicsState st in probeStates)
            {
                foreach (double val in nonFinite)
                {
                    AssertSameState(DynamicsFilter.Kick(st, val, validDef), st, "kick non-finite delta");
                    count++;
                    AssertSameState(DynamicsFilter.Kick(st, 2.0, new DynamicsDef(val, 0.5, 1.0)), st, "kick non-finite frequency");
                    count++;
                    AssertSameState(DynamicsFilter.Kick(st, 2.0, new DynamicsDef(2.0, val, 1.0)), st, "kick non-finite damping");
                    count++;
                    AssertSameState(DynamicsFilter.Kick(st, 2.0, new DynamicsDef(2.0, 0.5, val)), st, "kick non-finite response");
                    count++;

                    AssertSameState(DynamicsFilter.Step(validInput, st, validDef, val), st, "step non-finite dt");
                    count++;
                    AssertSameState(DynamicsFilter.Step(validInput, st, new DynamicsDef(val, 0.5, 1.0), validDt), st, "step non-finite frequency");
                    count++;
                    AssertSameState(DynamicsFilter.Step(validInput, st, new DynamicsDef(2.0, val, 1.0), validDt), st, "step non-finite damping");
                    count++;
                    AssertSameState(DynamicsFilter.Step(validInput, st, new DynamicsDef(2.0, 0.5, val), validDt), st, "step non-finite response");
                    count++;
                    AssertSameState(DynamicsFilter.Step(new DynamicsState(val, 1.5), st, validDef, validDt), st, "step non-finite input.Value");
                    count++;
                    AssertSameState(DynamicsFilter.Step(new DynamicsState(3.0, val), st, validDef, validDt), st, "step non-finite input.Velocity");
                    count++;
                }

                AssertSameState(DynamicsFilter.Kick(st, -0.0, validDef), st, "kick neg-zero delta");
                count++;
                AssertSameState(DynamicsFilter.Kick(st, 2.0, new DynamicsDef(-0.0, 0.5, 1.0)), st, "kick neg-zero frequency");
                count++;
                AssertSameState(DynamicsFilter.Kick(st, 2.0, new DynamicsDef(-1.0, 0.5, 1.0)), st, "kick invalid def");
                count++;
                AssertSameState(DynamicsFilter.Step(validInput, st, validDef, -0.0), st, "step neg-zero dt");
                count++;
                AssertSameState(DynamicsFilter.Step(validInput, st, validDef, -0.016), st, "step negative dt");
                count++;
                AssertSameState(DynamicsFilter.Step(validInput, st, new DynamicsDef(2.0, -0.1, 1.0), validDt), st, "step invalid def");
                count++;
            }

            foreach (double val in nonFinite)
            {
                DynamicsState badVal = new DynamicsState(val, 0.5);
                AssertSameState(DynamicsFilter.Kick(badVal, 2.0, validDef), badVal, "kick non-finite state.Value");
                count++;
                AssertSameState(DynamicsFilter.Step(validInput, badVal, validDef, validDt), badVal, "step non-finite state.Value");
                count++;

                DynamicsState badVel = new DynamicsState(0.5, val);
                AssertSameState(DynamicsFilter.Kick(badVel, 2.0, validDef), badVel, "kick non-finite state.Velocity");
                count++;
                AssertSameState(DynamicsFilter.Step(validInput, badVel, validDef, validDt), badVel, "step non-finite state.Velocity");
                count++;
            }

            DynamicsState negZeroState = new DynamicsState(-0.0, -0.0);
            AssertSameState(
                DynamicsFilter.Step(validInput, negZeroState, new DynamicsDef(-0.0, 0.5, 1.0), validDt),
                negZeroState,
                "step zero_freq neg_zero_state");
            count++;
            AssertSameState(
                DynamicsFilter.Step(validInput, new DynamicsState(1.5, -0.0), new DynamicsDef(-0.0, 0.5, 1.0), 0.25),
                new DynamicsState(1.5, -0.0),
                "step zero_freq neg_zero_velocity");
            count++;
            AssertSameState(
                DynamicsFilter.Step(new DynamicsState(-0.0, -0.0), negZeroState, new DynamicsDef(2.0, 0.5, 2.0), validDt),
                negZeroState,
                "step equilibrium zero_lag neg_zero");
            count++;
            AssertSameState(
                DynamicsFilter.Step(new DynamicsState(5.0, -0.0), new DynamicsState(5.0, -0.0), validDef, validDt),
                new DynamicsState(5.0, -0.0),
                "step equilibrium nonzero_val neg_zero_vel");
            count++;
            DynamicsState kickedNegZero = DynamicsFilter.Kick(new DynamicsState(-0.0, 1.0), 2.0, validDef);
            AssertSameDouble(kickedNegZero.Value, -0.0, "kick preserves neg_zero value");
            count++;

            return count;
        }
    }
}
