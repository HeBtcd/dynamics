using System;

namespace Dynamics
{
    public static class DynamicsFilter
    {
        private const double TwoPi = Math.PI * 2.0;

        public static DynamicsState Step(
            in DynamicsState input,
            in DynamicsState state,
            in DynamicsDef def,
            double dt)
        {
            if (!IsFinite(dt)
                || dt <= 0.0
                || !def.IsValid()
                || !IsFinite(input.Value)
                || !IsFinite(input.Velocity)
                || !IsFinite(state.Value)
                || !IsFinite(state.Velocity))
            {
                return state;
            }

            if (def.Frequency == 0.0)
            {
                return new DynamicsState(state.Value + state.Velocity * dt, state.Velocity);
            }

            if (input.Value == state.Value && input.Velocity == 0.0 && state.Velocity == 0.0)
            {
                return state;
            }

            double omega = TwoPi * def.Frequency;
            double k1 = 2.0 * def.Damping / omega;
            double k2 = 1.0 / (omega * omega);
            double k2Stable = Math.Max(k2, Math.Max(dt * (dt + k1) * 0.5, dt * k1));
            double k3 = def.Response * def.Damping / omega;

            double value = state.Value + dt * state.Velocity;
            double velocity = state.Velocity
                + dt * (input.Value + k3 * input.Velocity - value - k1 * state.Velocity) / k2Stable;

            return new DynamicsState(value, velocity);
        }

        private static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
