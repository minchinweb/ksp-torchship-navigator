using System;
using System.Collections.Generic;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Fast, near-optimal constant-thrust burn to a moving target under the gravity of several bodies.
    /// Works like the Space Shuttle's Powered Explicit Guidance: solve the burn without gravity, fly it
    /// through gravity, move the aim point by the miss, and repeat. Broyden's method learns from each miss
    /// how the aim point should move.
    /// </summary>
    /// <remarks>
    /// The thrust direction is unit(C − D·t), which is optimal without gravity and close to it when thrust
    /// is strong compared with the tides along the path. <see cref="NBodyBurnSolver"/> finds the optimum,
    /// but is much slower and fails when both ends are close to a planet. When this solver does not
    /// converge it returns the best burn so far, which is a usable first direction to steer in.
    /// </remarks>
    public static class GuidedBurnSolver
    {
        internal const int DefaultSteps = 1000;
        private const int MaxIterations = 40;

        // Weighs a velocity miss against a position miss: about the time spent close to a planet (s).
        private const double CoastTime = 300.0;

        /// <param name="start">Ship position and velocity in the integration frame at <paramref name="startTime"/>.</param>
        /// <param name="startTime">Burn start time (s).</param>
        /// <param name="target">Target trajectory in the same frame.</param>
        /// <param name="bodies">Gravity sources (may be empty).</param>
        /// <param name="accel">Thrust acceleration magnitude (m/s²).</param>
        /// <param name="positionTolerance">Position miss to stop at (m).</param>
        /// <param name="velocityTolerance">Velocity miss to stop at (m/s).</param>
        /// <param name="steps">Integration steps.</param>
        public static NBodyBurn Solve(
            State start,
            double startTime,
            ITrajectory target,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            double positionTolerance = 10.0,
            double velocityTolerance = 0.01,
            int steps = DefaultSteps)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (bodies == null) throw new ArgumentNullException(nameof(bodies));
            if (!(accel > 0.0)) throw new ArgumentOutOfRangeException(nameof(accel), "Acceleration must be positive.");

            var aim = new OffsetTrajectory(target);
            var correction = new BroydenStep(CoastTime);
            NBodyBurn best = null;
            double bestScore = double.PositiveInfinity;
            for (int i = 1; i <= MaxIterations; i++)
            {
                Burn3D burn = NBodyBurnSolver.GravityFreeSeed(start, startTime, aim, accel, out _, out _);
                if (!burn.Converged || !(burn.TotalTime > 0.0)) break;

                double arrival = startTime + burn.TotalTime;
                var times = new double[steps + 1];
                var path = new Vec3[steps + 1];
                var costates = new Vec3[steps + 1];
                State end = Fly(start, startTime, bodies, accel, burn, times, path, costates);
                Vec3 missR = end.Position - target.PositionAt(arrival);
                Vec3 missV = end.Velocity - target.VelocityAt(arrival);

                double score = Math.Max(missR.Length / positionTolerance, missV.Length / velocityTolerance);
                if (score < bestScore)
                {
                    bestScore = score;
                    best = new NBodyBurn(score <= 1.0, burn.TotalTime, burn.D, burn.C, startTime, times, path, costates, i,
                        missR.Length, missV.Length);
                }

                if (score <= 1.0) break;
                correction.Next(missR, missV, out Vec3 moveR, out Vec3 moveV);
                aim.Move(moveR, moveV);
            }

            return best ?? new NBodyBurn(false, double.NaN, Vec3.Zero, Vec3.Zero, startTime, new double[0], new Vec3[0], new Vec3[0],
                0, double.PositiveInfinity, double.PositiveInfinity);
        }

        /// <summary>
        /// Flies the burn through gravity: thrust in closed form within each step, gravity by RK4. Steps are
        /// shortest at both ends, where the planets are.
        /// </summary>
        private static State Fly(
            State start, double startTime, IReadOnlyList<GravitySource> bodies, double accel, Burn3D burn,
            double[] times, Vec3[] path, Vec3[] costates)
        {
            int steps = times.Length - 1;
            Vec3 r = start.Position;
            Vec3 v = start.Velocity;
            path[0] = r;
            costates[0] = burn.C;
            for (int i = 1; i <= steps; i++)
            {
                double x = (double)i / steps;
                double before = times[i - 1];
                double after = burn.TotalTime * (x <= 0.5 ? 2.0 * x * x : 1.0 - 2.0 * (1.0 - x) * (1.0 - x));
                double h = after - before;
                double t = startTime + before;
                Vec3 costate = burn.C - before * burn.D;
                ThrustArc.Integrate(costate, burn.D, accel, 0.5 * h, out Vec3 rHalf, out _);
                ThrustArc.Integrate(costate, burn.D, accel, h, out Vec3 rFull, out Vec3 vFull);

                Vec3 k1 = Gravity(r, t, bodies);
                Vec3 k2 = Gravity(r + rHalf + 0.5 * h * v, t + 0.5 * h, bodies);
                Vec3 k3 = Gravity(r + rHalf + 0.5 * h * v + 0.25 * h * h * k1, t + 0.5 * h, bodies);
                Vec3 k4 = Gravity(r + rFull + h * v + 0.5 * h * h * k2, t + h, bodies);
                r = r + h * v + rFull + (h * h / 6.0) * (k1 + k2 + k3);
                v = v + vFull + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

                times[i] = after;
                path[i] = r;
                costates[i] = burn.C - after * burn.D;
            }

            return new State(r, v);
        }

        private static Vec3 Gravity(Vec3 position, double time, IReadOnlyList<GravitySource> bodies)
        {
            Vec3 total = Vec3.Zero;
            for (int i = 0; i < bodies.Count; i++)
            {
                GravitySource body = bodies[i];
                Vec3 delta = position - body.Trajectory.PositionAt(time);
                double distance = Math.Max(delta.Length, body.Radius);
                if (distance > 0.0) total = total - (body.Mu / (distance * distance * distance)) * delta;
            }

            return total;
        }

        /// <summary>
        /// Chooses each move of the aim point. The first is minus the miss, as if the end moved exactly with
        /// the aim point. Later ones use Broyden's update of the inverse Jacobian.
        /// </summary>
        private sealed class BroydenStep
        {
            private readonly double _timeScale;
            private readonly double[,] _inverse = new double[6, 6];
            private double[] _miss;
            private double[] _move;

            public BroydenStep(double timeScale)
            {
                _timeScale = timeScale;
                Reset();
            }

            public void Next(Vec3 missPosition, Vec3 missVelocity, out Vec3 movePosition, out Vec3 moveVelocity)
            {
                Vec3 v = _timeScale * missVelocity;
                double[] miss = { missPosition.X, missPosition.Y, missPosition.Z, v.X, v.Y, v.Z };
                if (_miss != null)
                {
                    if (Norm(miss) > 10.0 * Norm(_miss)) Reset();
                    else Update(miss);
                }

                double[] move = Multiply(miss);
                for (int i = 0; i < 6; i++) move[i] = -move[i];
                _miss = miss;
                _move = move;
                movePosition = new Vec3(move[0], move[1], move[2]);
                moveVelocity = new Vec3(move[3], move[4], move[5]) / _timeScale;
            }

            private void Update(double[] miss)
            {
                var change = new double[6];
                for (int i = 0; i < 6; i++) change[i] = miss[i] - _miss[i];
                double[] predicted = Multiply(change);
                double denominator = 0.0;
                for (int i = 0; i < 6; i++) denominator += _move[i] * predicted[i];
                double moved = Norm(_move);
                if (Math.Abs(denominator) < 1e-3 * moved * moved) return; // The update would be close to singular.

                var row = new double[6];
                for (int j = 0; j < 6; j++)
                {
                    for (int i = 0; i < 6; i++) row[j] += _move[i] * _inverse[i, j];
                }

                for (int i = 0; i < 6; i++)
                {
                    for (int j = 0; j < 6; j++) _inverse[i, j] += (_move[i] - predicted[i]) * row[j] / denominator;
                }
            }

            private void Reset()
            {
                for (int i = 0; i < 6; i++)
                {
                    for (int j = 0; j < 6; j++) _inverse[i, j] = i == j ? 1.0 : 0.0;
                }
            }

            private double[] Multiply(double[] vector)
            {
                var result = new double[6];
                for (int i = 0; i < 6; i++)
                {
                    for (int j = 0; j < 6; j++) result[i] += _inverse[i, j] * vector[j];
                }

                return result;
            }

            private static double Norm(double[] vector)
            {
                double sum = 0.0;
                for (int i = 0; i < 6; i++) sum += vector[i] * vector[i];
                return Math.Sqrt(sum);
            }
        }

        /// <summary>The target moved to where the ship should aim, so that gravity carries the ship onto the real one.</summary>
        private sealed class OffsetTrajectory : ITrajectory
        {
            private readonly ITrajectory _target;
            private Vec3 _position = Vec3.Zero;
            private Vec3 _velocity = Vec3.Zero;

            public OffsetTrajectory(ITrajectory target)
            {
                _target = target;
            }

            public void Move(Vec3 position, Vec3 velocity)
            {
                _position = _position + position;
                _velocity = _velocity + velocity;
            }

            public Vec3 PositionAt(double time) => _target.PositionAt(time) + _position;

            public Vec3 VelocityAt(double time) => _target.VelocityAt(time) + _velocity;
        }
    }
}
