using System;

namespace KRF
{
    /// <summary>
    /// Turns a servo towards an angle that a turret's aiming code keeps changing.
    /// The aim depends on how the gun is moving. A joint that follows every change at once moves the gun, which changes the
    /// aim, which moves the joint back, so it shakes. This follows quickly but smoothly, and without falling behind a
    /// target that moves at a steady speed. Angles are in degrees.
    /// </summary>
    public class SmoothTurn
    {
        // Seconds to close most of the gap, to change speed, and to match a moving target's speed.
        private const double Close = 0.15, Ease = 0.05, Match = 0.5;
        // Only match the target's speed when this near, or a long turn would overshoot. In degrees.
        private const double Near = 3.0;

        private double rate, steady; // degrees per second

        /// <summary>Sets the speed it is turning at now, in degrees per second.</summary>
        public void Start(float speed) { rate = steady = speed; }

        /// <summary>Returns how far to turn in this step.</summary>
        public float Step(float gap, float maxSpeed, float dt)
        {
            if (Math.Abs(gap) < Near) steady += gap * dt / (Close * Match);
            else steady *= Math.Max(0.0, 1.0 - dt / Close);
            steady = Limit(steady, maxSpeed);
            rate += (Limit(gap / Close + steady, maxSpeed) - rate) * (1.0 - Math.Exp(-dt / Ease));
            return (float)(rate * dt);
        }

        private static double Limit(double value, double most) { return Math.Max(-most, Math.Min(most, value)); }
    }
}
