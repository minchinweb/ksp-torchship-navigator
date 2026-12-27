using System;
using System.Collections.Generic;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Time-optimal constant-thrust burn to a moving target under the gravity of several bodies.
    /// Unknowns are the initial costates λr(0), λv(0) and the burn time T. Equations are the end
    /// position and velocity matching the target at T, plus |λv(0)| = 1. Solved by Newton iteration
    /// over an RK4 integration of the 12-dimensional state-and-costate system.
    /// </summary>
    /// <remarks>
    /// The target's position and velocity are evaluated at the actual arrival time, so no separate
    /// arrival-time iteration is needed. Bodies are on rails. Gravity is ramped up in steps from
    /// almost zero (continuation), each solve starting from the previous answer, because Newton
    /// fails from the gravity-free seed at full gravity. The thrust law is the Pontryagin form for a
    /// norm-bounded control; optimality is not verified beyond matching the target.
    /// </remarks>
    public static class NBodyBurnSolver
    {
        private const int DefaultSteps = 2000;
        private const int MaxIterations = 60;
        private const double Tolerance = 1e-7;
        private static readonly double[] ContinuationSchedule = { 1e-3, 0.1, 0.3, 0.6, 1.0 };

        /// <summary>
        /// Solves the burn, seeded from the gravity-free solution in the target's frame.
        /// </summary>
        /// <param name="start">Ship position and velocity in the integration frame at <paramref name="startTime"/>.</param>
        /// <param name="startTime">Burn start time (s).</param>
        /// <param name="target">Target trajectory in the same frame.</param>
        /// <param name="bodies">Gravity sources (may be empty).</param>
        /// <param name="accel">Thrust acceleration magnitude (m/s²).</param>
        /// <param name="steps">RK4 steps for the integration.</param>
        public static NBodyBurn Solve(
            State start,
            double startTime,
            ITrajectory target,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            int steps = DefaultSteps)
        {
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (bodies == null) throw new ArgumentNullException(nameof(bodies));
            if (!(accel > 0.0)) throw new ArgumentOutOfRangeException(nameof(accel), "Acceleration must be positive.");

            Vec3 relativePosition = start.Position - target.PositionAt(startTime);
            double distance = relativePosition.Length;
            double firstTime = 2.0 * Math.Sqrt(distance / accel);
            Vec3 relativeVelocity = start.Velocity - target.VelocityAt(startTime + firstTime);

            // Seed with the gravity-free solution in the target's frame.
            Burn3D seed = Brachistochrone3D.Solve(relativePosition, relativeVelocity, accel);
            if (bodies.Count == 0 && seed.Converged)
            {
                // No gravity: the closed-form solution is exact, and Newton cannot improve on it
                // because of the thrust switch. Return it with the end-state errors from integration.
                Propagate(start, startTime, bodies, accel, seed.D, seed.C, seed.TotalTime, steps, 1.0,
                    out Vec3 rEnd, out Vec3 vEnd, out Vec3[] samples);
                double positionError = (rEnd - target.PositionAt(startTime + seed.TotalTime)).Length;
                double velocityError = (vEnd - target.VelocityAt(startTime + seed.TotalTime)).Length;
                return new NBodyBurn(true, seed.TotalTime, seed.D, seed.C, startTime,
                    seed.TotalTime / steps, samples, 0, positionError, velocityError);
            }

            double[] x0 = seed.Converged
                ? new[] { seed.D.X, seed.D.Y, seed.D.Z, seed.C.X, seed.C.Y, seed.C.Z, seed.TotalTime }
                : FallbackSeed(relativePosition, relativeVelocity, accel, distance);

            return SolveFrom(x0, start, startTime, target, bodies, accel, steps);
        }

        private static NBodyBurn SolveFrom(
            double[] x0,
            State start,
            double startTime,
            ITrajectory target,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            int steps)
        {
            Vec3 relativePosition = start.Position - target.PositionAt(startTime);
            double distance = relativePosition.Length;
            double lengthScale = Math.Max(distance, 1.0);
            double velocityScale = Math.Sqrt(accel * lengthScale);
            double timeScale = Math.Max(x0[6], 1.0);
            var scale = new[] { 1.0 / timeScale, 1.0 / timeScale, 1.0 / timeScale, 1.0, 1.0, 1.0, timeScale };

            double[] x = x0;
            int totalIterations = 0;
            double norm = double.PositiveInfinity;
            foreach (double gravityScale in ContinuationSchedule)
            {
                double stepScale = gravityScale;
                Func<double[], double[]> residual = unknowns => Residual(
                    unknowns, start, startTime, target, bodies, accel, steps, lengthScale, velocityScale, stepScale);

                x = NewtonSolver.Solve(residual, x, scale, MaxIterations, Tolerance, out int iterations, out norm);
                totalIterations += iterations;
            }

            Vec3 d = new Vec3(x[0], x[1], x[2]);
            Vec3 c = new Vec3(x[3], x[4], x[5]);
            double total = x[6];

            Propagate(start, startTime, bodies, accel, d, c, total, steps, 1.0, out Vec3 rEnd, out Vec3 vEnd, out Vec3[] samples);
            double positionError = (rEnd - target.PositionAt(startTime + total)).Length;
            double velocityError = (vEnd - target.VelocityAt(startTime + total)).Length;

            bool converged = norm <= 1e-6 && total > 0.0;
            return new NBodyBurn(converged, total, d, c, startTime, total / steps, samples, totalIterations, positionError, velocityError);
        }

        /// <summary>
        /// Integrates the burn forward with the given costates and returns the end state.
        /// Used to verify a solution at a different step count.
        /// </summary>
        public static void Propagate(
            State start,
            double startTime,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            Vec3 d,
            Vec3 c,
            double total,
            int steps,
            double gravityScale,
            out Vec3 rEnd,
            out Vec3 vEnd,
            out Vec3[] thrustSamples)
        {
            var y = new double[12];
            y[0] = start.Position.X; y[1] = start.Position.Y; y[2] = start.Position.Z;
            y[3] = start.Velocity.X; y[4] = start.Velocity.Y; y[5] = start.Velocity.Z;
            y[6] = d.X; y[7] = d.Y; y[8] = d.Z;
            y[9] = c.X; y[10] = c.Y; y[11] = c.Z;

            double h = total / steps;
            thrustSamples = new Vec3[steps + 1];
            thrustSamples[0] = Thrust(y, accel);

            var k1 = new double[12];
            var k2 = new double[12];
            var k3 = new double[12];
            var k4 = new double[12];
            var tmp = new double[12];

            for (int i = 0; i < steps; i++)
            {
                double t = i * h;
                Derivative(y, startTime + t, bodies, accel, gravityScale, k1);
                Offset(y, 0.5 * h, k1, tmp);
                Derivative(tmp, startTime + t + 0.5 * h, bodies, accel, gravityScale, k2);
                Offset(y, 0.5 * h, k2, tmp);
                Derivative(tmp, startTime + t + 0.5 * h, bodies, accel, gravityScale, k3);
                Offset(y, h, k3, tmp);
                Derivative(tmp, startTime + t + h, bodies, accel, gravityScale, k4);

                for (int j = 0; j < 12; j++)
                {
                    y[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
                }

                thrustSamples[i + 1] = Thrust(y, accel);
            }

            rEnd = new Vec3(y[0], y[1], y[2]);
            vEnd = new Vec3(y[3], y[4], y[5]);
        }

        private static double[] Residual(
            double[] x,
            State start,
            double startTime,
            ITrajectory target,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            int steps,
            double lengthScale,
            double velocityScale,
            double gravityScale)
        {
            // Reject non-positive times with a large residual so the line search backs off.
            if (x[6] <= 0.0)
            {
                return new[] { 1e6, 1e6, 1e6, 1e6, 1e6, 1e6, 1e6 };
            }

            Vec3 d = new Vec3(x[0], x[1], x[2]);
            Vec3 c = new Vec3(x[3], x[4], x[5]);
            double total = x[6];
            Propagate(start, startTime, bodies, accel, d, c, total, steps, gravityScale, out Vec3 rEnd, out Vec3 vEnd, out _);

            Vec3 pe = (rEnd - target.PositionAt(startTime + total)) / lengthScale;
            Vec3 ve = (vEnd - target.VelocityAt(startTime + total)) / velocityScale;
            return new[] { pe.X, pe.Y, pe.Z, ve.X, ve.Y, ve.Z, c.Length - 1.0 };
        }

        private static void Derivative(
            double[] y,
            double t,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            double gravityScale,
            double[] dy)
        {
            Vec3 r = new Vec3(y[0], y[1], y[2]);
            Vec3 lr = new Vec3(y[6], y[7], y[8]);
            Vec3 lv = new Vec3(y[9], y[10], y[11]);

            Vec3 gravity = Vec3.Zero;
            double[] gradient = new double[9];
            for (int b = 0; b < bodies.Count; b++)
            {
                GravitySource body = bodies[b];
                Vec3 delta = r - body.Trajectory.PositionAt(t);
                double dist2 = Vec3.Dot(delta, delta);
                double dist = Math.Sqrt(dist2);
                double mu = body.Mu * gravityScale;
                double inv3 = 1.0 / (dist2 * dist);
                double inv5 = inv3 / dist2;

                gravity = gravity - (mu * inv3) * delta;

                // ∂g/∂r = −μ·(I/|d|³ − 3·d·dᵀ/|d|⁵)
                double[] dv = { delta.X, delta.Y, delta.Z };
                for (int i = 0; i < 3; i++)
                {
                    for (int j = 0; j < 3; j++)
                    {
                        double identity = i == j ? inv3 : 0.0;
                        gradient[i * 3 + j] += -mu * (identity - 3.0 * dv[i] * dv[j] * inv5);
                    }
                }
            }

            Vec3 thrust = Thrust(y, accel);
            Vec3 velocityRate = thrust + gravity;

            // λr' = −Gᵀ·λv, with G symmetric
            Vec3 lrRate = new Vec3(
                -(gradient[0] * lv.X + gradient[1] * lv.Y + gradient[2] * lv.Z),
                -(gradient[3] * lv.X + gradient[4] * lv.Y + gradient[5] * lv.Z),
                -(gradient[6] * lv.X + gradient[7] * lv.Y + gradient[8] * lv.Z));

            dy[0] = y[3]; dy[1] = y[4]; dy[2] = y[5];
            dy[3] = velocityRate.X; dy[4] = velocityRate.Y; dy[5] = velocityRate.Z;
            dy[6] = lrRate.X; dy[7] = lrRate.Y; dy[8] = lrRate.Z;
            // λv' = −λr
            dy[9] = -lr.X; dy[10] = -lr.Y; dy[11] = -lr.Z;
        }

        private static Vec3 Thrust(double[] y, double accel)
        {
            Vec3 lv = new Vec3(y[9], y[10], y[11]);
            double length = lv.Length;
            return length > 0.0 ? (accel / length) * lv : Vec3.Zero;
        }

        private static void Offset(double[] y, double factor, double[] k, double[] result)
        {
            for (int j = 0; j < 12; j++)
            {
                result[j] = y[j] + factor * k[j];
            }
        }

        private static double[] FallbackSeed(Vec3 relativePosition, Vec3 relativeVelocity, double accel, double distance)
        {
            // Thrust toward the target for half the time, then away. A rough start for Newton.
            Vec3 towardTarget = distance > 0.0 ? (-1.0 / distance) * relativePosition : Vec3.UnitX;
            double total = 2.0 * Math.Sqrt(distance / accel) + relativeVelocity.Length / accel + 1.0;
            double switchTime = 0.5 * total;
            Vec3 c = towardTarget;
            Vec3 d = (1.0 / switchTime) * c;
            return new[] { d.X, d.Y, d.Z, c.X, c.Y, c.Z, total };
        }
    }
}
