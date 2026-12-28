using System;
using System.Collections.Generic;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Time-optimal constant-thrust burn to a moving target under the gravity of several bodies.
    /// Unknowns are the initial costates λr(0), λv(0) and the burn time T. Equations are the end
    /// position and velocity matching the target at T, plus |λv(0)| = 1. Solved by Newton iteration
    /// over an integration of the 12-dimensional state-and-costate system: thrust in closed form within
    /// each step (<see cref="ThrustArc"/>), gravity and the costates by RK4.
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
        private const double Tolerance = 1e-10;
        private const int MaxSeedIterations = 30;
        private const double SeedTimeTolerance = 1e-6;
        private const double RampTolerance = 1e-6;
        private const int RampIterations = 12;
        private const int EasyIterations = 4;
        private const double FirstRampStep = 0.1;
        private const double MinRampStep = 1e-3;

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

            // Seed with the gravity-free solution.
            Burn3D seed = GravityFreeSeed(start, startTime, target, accel, out Vec3 relativePosition, out Vec3 relativeVelocity);
            double distance = relativePosition.Length;
            if (bodies.Count == 0 && seed.Converged)
            {
                // No gravity: the seed is already the solution. Return it with the end-state errors
                // from integration.
                Sample(start, startTime, bodies, accel, seed.D, seed.C, seed.TotalTime, steps,
                    out double[] times, out Vec3[] path, out Vec3[] costates, out Vec3 rEnd, out Vec3 vEnd);
                double positionError = (rEnd - target.PositionAt(startTime + seed.TotalTime)).Length;
                double velocityError = (vEnd - target.VelocityAt(startTime + seed.TotalTime)).Length;
                return new NBodyBurn(true, seed.TotalTime, seed.D, seed.C, startTime,
                    times, path, costates, 0, positionError, velocityError);
            }

            double[] x0 = seed.Converged
                ? new[] { seed.D.X, seed.D.Y, seed.D.Z, seed.C.X, seed.C.Y, seed.C.Z, seed.TotalTime }
                : FallbackSeed(relativePosition, relativeVelocity, accel, distance);

            return SolveFrom(x0, start, startTime, target, bodies, accel, steps);
        }

        /// <summary>
        /// Gravity-free burn that meets the target's position and velocity at the arrival time, found by
        /// iterating that time. The burn is solved in the frame moving with the target's arrival velocity,
        /// so the target may turn during the burn.
        /// </summary>
        internal static Burn3D GravityFreeSeed(
            State start,
            double startTime,
            ITrajectory target,
            double accel,
            out Vec3 relativePosition,
            out Vec3 relativeVelocity)
        {
            double total = 2.0 * Math.Sqrt((start.Position - target.PositionAt(startTime)).Length / accel);
            for (int i = 1; ; i++)
            {
                Vec3 arrivalVelocity = target.VelocityAt(startTime + total);
                relativePosition = start.Position - (target.PositionAt(startTime + total) - total * arrivalVelocity);
                relativeVelocity = start.Velocity - arrivalVelocity;
                Burn3D seed = Brachistochrone3D.Solve(relativePosition, relativeVelocity, accel);
                if (!seed.Converged || Math.Abs(seed.TotalTime - total) < SeedTimeTolerance || i == MaxSeedIterations)
                {
                    return seed;
                }

                total = seed.TotalTime;
            }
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

            Func<double, Func<double[], double[]>> residualAt = gravityScale => unknowns => Residual(
                unknowns, start, startTime, target, bodies, accel, steps, lengthScale, velocityScale, gravityScale);

            // Continuation in gravity. Only a converged solution is used as the next starting point: a
            // failed step is retried at half the size, and the guess is extrapolated from the last two.
            double[] x = NewtonSolver.Solve(residualAt(0.0), x0, scale, MaxIterations, RampTolerance, out int totalIterations, out double norm);
            double[] previous = null;
            double reached = 0.0;
            double previousReached = 0.0;
            double step = FirstRampStep;
            while (reached < 1.0 && step >= MinRampStep)
            {
                double next = Math.Min(1.0, reached + step);
                double[] guess = previous == null ? x : Extrapolate(previous, previousReached, x, reached, next);
                double[] solution = NewtonSolver.Solve(residualAt(next), guess, scale, RampIterations, RampTolerance, out int iterations, out double rampNorm);
                totalIterations += iterations;
                if (rampNorm > RampTolerance)
                {
                    step *= 0.5;
                    continue;
                }

                previous = x;
                previousReached = reached;
                x = solution;
                reached = next;
                if (iterations <= EasyIterations) step *= 2.0;
            }

            // Full gravity, to full accuracy.
            x = NewtonSolver.Solve(residualAt(1.0), x, scale, MaxIterations, Tolerance, out int finalIterations, out norm);
            totalIterations += finalIterations;

            Vec3 d = new Vec3(x[0], x[1], x[2]);
            Vec3 c = new Vec3(x[3], x[4], x[5]);
            double total = x[6];

            Sample(start, startTime, bodies, accel, d, c, total, steps,
                out double[] times, out Vec3[] path, out Vec3[] costates, out Vec3 rEnd, out Vec3 vEnd);
            double positionError = (rEnd - target.PositionAt(startTime + total)).Length;
            double velocityError = (vEnd - target.VelocityAt(startTime + total)).Length;

            bool converged = norm <= 1e-6 && total > 0.0;
            return new NBodyBurn(converged, total, d, c, startTime, times, path, costates, totalIterations, positionError, velocityError);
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
            Propagate(start, startTime, bodies, accel, d, c, total, steps, gravityScale, null, null, out rEnd, out vEnd, out thrustSamples);
        }

        /// <summary>Flies the burn and records the time, position and velocity costate at every step.</summary>
        private static void Sample(
            State start, double startTime, IReadOnlyList<GravitySource> bodies, double accel, Vec3 d, Vec3 c, double total, int steps,
            out double[] times, out Vec3[] path, out Vec3[] costates, out Vec3 rEnd, out Vec3 vEnd)
        {
            times = new double[steps + 1];
            for (int i = 0; i <= steps; i++) times[i] = total * i / steps;
            path = new Vec3[steps + 1];
            costates = new Vec3[steps + 1];
            costates[0] = c;
            Propagate(start, startTime, bodies, accel, d, c, total, steps, 1.0, path, costates, out rEnd, out vEnd, out _);
        }

        private static void Propagate(
            State start,
            double startTime,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            Vec3 d,
            Vec3 c,
            double total,
            int steps,
            double gravityScale,
            Vec3[] positionSamples,
            Vec3[] costateSamples,
            out Vec3 rEnd,
            out Vec3 vEnd,
            out Vec3[] thrustSamples)
        {
            if (positionSamples != null) positionSamples[0] = start.Position;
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

                // Thrust along the straight-line costate λv − λr·τ is integrated exactly. RK4 carries the
                // rest: gravity, the costates, and the thrust change from the costate's curvature.
                Vec3 lr = new Vec3(y[6], y[7], y[8]);
                Vec3 lv = new Vec3(y[9], y[10], y[11]);
                Vec3 lvHalf = lv - 0.5 * h * lr;
                Vec3 lvFull = lv - h * lr;
                ThrustArc.Integrate(lv, lr, accel, 0.5 * h, out Vec3 rHalf, out _);
                ThrustArc.Integrate(lv, lr, accel, h, out Vec3 rFull, out Vec3 vFull);

                Derivative(y, Vec3.Zero, lv, startTime + t, bodies, accel, gravityScale, k1);
                Offset(y, 0.5 * h, k1, tmp);
                Derivative(tmp, rHalf, lvHalf, startTime + t + 0.5 * h, bodies, accel, gravityScale, k2);
                Offset(y, 0.5 * h, k2, tmp);
                Derivative(tmp, rHalf, lvHalf, startTime + t + 0.5 * h, bodies, accel, gravityScale, k3);
                Offset(y, h, k3, tmp);
                Derivative(tmp, rFull, lvFull, startTime + t + h, bodies, accel, gravityScale, k4);

                for (int j = 0; j < 12; j++)
                {
                    y[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
                }

                y[0] += rFull.X; y[1] += rFull.Y; y[2] += rFull.Z;
                y[3] += vFull.X; y[4] += vFull.Y; y[5] += vFull.Z;

                thrustSamples[i + 1] = Thrust(y, accel);
                if (positionSamples != null) positionSamples[i + 1] = new Vec3(y[0], y[1], y[2]);
                if (costateSamples != null) costateSamples[i + 1] = new Vec3(y[9], y[10], y[11]);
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

        /// <summary>
        /// Rates of the state with the closed-form thrust taken out. <paramref name="thrustOffset"/> is the
        /// position change from that thrust so far in the step, and <paramref name="straightLv"/> is the
        /// costate it assumed.
        /// </summary>
        private static void Derivative(
            double[] y,
            Vec3 thrustOffset,
            Vec3 straightLv,
            double t,
            IReadOnlyList<GravitySource> bodies,
            double accel,
            double gravityScale,
            double[] dy)
        {
            Vec3 r = new Vec3(y[0], y[1], y[2]) + thrustOffset;
            Vec3 lr = new Vec3(y[6], y[7], y[8]);
            Vec3 lv = new Vec3(y[9], y[10], y[11]);

            Vec3 gravity = Vec3.Zero;
            Vec3 lrRate = Vec3.Zero;
            for (int b = 0; b < bodies.Count; b++)
            {
                GravitySource body = bodies[b];
                Vec3 delta = r - body.Trajectory.PositionAt(t);
                double dist2 = Vec3.Dot(delta, delta);
                double dist = Math.Sqrt(dist2);
                double mu = body.Mu * gravityScale;
                bool inside = dist < body.Radius;
                double inv3 = inside ? 1.0 / (body.Radius * body.Radius * body.Radius) : 1.0 / (dist2 * dist);
                double inv5 = inside ? 0.0 : inv3 / dist2;

                gravity = gravity - (mu * inv3) * delta;

                // λr' = −G·λv, with G = ∂g/∂r = −μ·(I/|d|³ − 3·d·dᵀ/|d|⁵)
                lrRate = lrRate + mu * (inv3 * lv - (3.0 * inv5 * Vec3.Dot(delta, lv)) * delta);
            }

            Vec3 velocityRate = gravity + (Thrust(lv, accel) - Thrust(straightLv, accel));

            dy[0] = y[3]; dy[1] = y[4]; dy[2] = y[5];
            dy[3] = velocityRate.X; dy[4] = velocityRate.Y; dy[5] = velocityRate.Z;
            dy[6] = lrRate.X; dy[7] = lrRate.Y; dy[8] = lrRate.Z;
            // λv' = −λr
            dy[9] = -lr.X; dy[10] = -lr.Y; dy[11] = -lr.Z;
        }

        private static Vec3 Thrust(double[] y, double accel) => Thrust(new Vec3(y[9], y[10], y[11]), accel);

        private static Vec3 Thrust(Vec3 lv, double accel)
        {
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

        private static double[] Extrapolate(double[] from, double fromScale, double[] to, double toScale, double scale)
        {
            double factor = (scale - toScale) / (toScale - fromScale);
            var result = new double[to.Length];
            for (int i = 0; i < to.Length; i++) result[i] = to[i] + factor * (to[i] - from[i]);
            return result;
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
