using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Gravity-free, three-dimensional time-optimal burn to rest at a target.
    /// Thrust magnitude is fixed at <c>accel</c>; direction follows the Pontryagin form
    /// u(t) = a·unit(C − D·t). The unknowns C (unit), D, and the total time T are found by
    /// Newton iteration so the ship ends at rest at the target.
    /// </summary>
    /// <remarks>
    /// Limitations: the direction changes continuously, so there is no separate coast for a flip.
    /// Attitude rate limits are not modelled. Gravity is not modelled.
    /// </remarks>
    public static class Brachistochrone3D
    {
        private const int Unknowns = 7; // C (3), D (3), T (1)
        private const int DefaultSteps = 1000;
        private const int MaxIterations = 80;
        private const double ResidualTolerance = 1e-9;

        /// <param name="relativePosition">Ship position relative to the target at the start (m). The target is at the origin.</param>
        /// <param name="relativeVelocity">Ship velocity relative to the target at the start (m/s).</param>
        /// <param name="accel">Thrust acceleration magnitude (m/s²), greater than 0.</param>
        public static Burn3D Solve(Vec3 relativePosition, Vec3 relativeVelocity, double accel)
        {
            if (!(accel > 0.0)) throw new ArgumentOutOfRangeException(nameof(accel), "Acceleration must be positive.");

            double distance = relativePosition.Length;
            if (distance == 0.0 && relativeVelocity.Length == 0.0)
            {
                return new Burn3D(true, 0.0, Vec3.UnitX, Vec3.Zero, 0, 0.0, 0.0);
            }

            double lengthScale = Math.Max(distance, 1.0);
            double velocityScale = Math.Sqrt(accel * lengthScale);
            Vec3 towardTarget = distance > 0.0 ? -1.0 / distance * relativePosition : Vec3.UnitX;

            // Collinear motion: the thrust direction flips at a single switch time, which Newton and RK4
            // can't resolve. The 1-D solution is exact here, so use it directly.
            double speed = relativeVelocity.Length;
            Vec3 cross = Vec3.Cross(relativePosition, relativeVelocity);
            if (cross.Length <= 1e-9 * distance * speed)
            {
                return CollinearSolution(relativePosition, relativeVelocity, accel, towardTarget, distance);
            }

            double[] x = InitialGuess(relativePosition, relativeVelocity, accel, towardTarget, distance);
            double[] residual = Residual(x, relativePosition, relativeVelocity, accel, lengthScale, velocityScale, out _, out _);
            int iterations = 0;

            for (; iterations < MaxIterations && Norm(residual) > ResidualTolerance; iterations++)
            {
                double[,] jacobian = Jacobian(x, relativePosition, relativeVelocity, accel, lengthScale, velocityScale, residual, x[6]);
                double[] step = Gauss(jacobian, Negate(residual));
                if (step == null) break;

                // Backtracking line search: halve the step until the residual shrinks.
                double alpha = 1.0;
                double[] trial = null;
                double[] trialResidual = null;
                for (int k = 0; k < 30; k++)
                {
                    trial = Add(x, alpha, step);
                    if (trial[6] > 0.0)
                    {
                        trialResidual = Residual(trial, relativePosition, relativeVelocity, accel, lengthScale, velocityScale, out _, out _);
                        if (Norm(trialResidual) < Norm(residual)) break;
                    }
                    alpha *= 0.5;
                }

                if (trialResidual == null || Norm(trialResidual) >= Norm(residual)) break;
                x = trial;
                residual = trialResidual;
            }

            Residual(x, relativePosition, relativeVelocity, accel, lengthScale, velocityScale, out double posError, out double velError);
            bool converged = Norm(residual) <= 1e-6;
            Vec3 c = new Vec3(x[0], x[1], x[2]);
            Vec3 d = new Vec3(x[3], x[4], x[5]);
            return new Burn3D(converged, x[6], c, d, iterations, posError, velError);
        }

        /// <summary>
        /// Exact solution when the ship's motion is along the line to the target, from the 1-D solver.
        /// </summary>
        private static Burn3D CollinearSolution(Vec3 r0, Vec3 v0, double accel, Vec3 towardTarget, double distance)
        {
            double along = Vec3.Dot(v0, towardTarget);
            BurnPlan plan = Brachistochrone1D.Solve(distance, along, accel, 0.0);
            if (!plan.Feasible)
            {
                return new Burn3D(false, double.NaN, Vec3.Zero, Vec3.Zero, 0, double.NaN, double.NaN);
            }

            // Thrust toward the target until the switch, then away from it. With no switch, brake only.
            Vec3 c;
            Vec3 d;
            if (plan.FlipStart > 1e-12)
            {
                c = towardTarget;
                d = (1.0 / plan.FlipStart) * c;
            }
            else
            {
                c = -towardTarget;
                d = Vec3.Zero;
            }

            double[] x = { c.X, c.Y, c.Z, d.X, d.Y, d.Z, plan.TotalTime };
            double lengthScale = Math.Max(distance, 1.0);
            double velocityScale = Math.Sqrt(accel * lengthScale);
            Residual(x, r0, v0, accel, lengthScale, velocityScale, out double posError, out double velError);
            return new Burn3D(true, plan.TotalTime, c, d, 0, posError, velError);
        }

        /// <summary>
        /// Seed from the 1-D solution along the line to the target when it exists, otherwise a generic guess.
        /// </summary>
        private static double[] InitialGuess(Vec3 r0, Vec3 v0, double accel, Vec3 towardTarget, double distance)
        {
            double along = Vec3.Dot(v0, towardTarget);
            BurnPlan plan = Brachistochrone1D.Solve(distance, along, accel, 0.0);

            double total;
            double switchTime;
            if (plan.Feasible)
            {
                total = plan.TotalTime;
                switchTime = plan.FlipStart;
            }
            else
            {
                total = 2.0 * Math.Sqrt(distance / accel) + Math.Abs(along) / accel + 1.0;
                switchTime = 0.5 * total;
            }

            // Thrust toward the target until the switch time, then away from it.
            Vec3 c = towardTarget;
            Vec3 d = (1.0 / switchTime) * c;
            return new[] { c.X, c.Y, c.Z, d.X, d.Y, d.Z, total };
        }

        private static double[] Residual(
            double[] x,
            Vec3 r0,
            Vec3 v0,
            double accel,
            double lengthScale,
            double velocityScale,
            out double posError,
            out double velError)
        {
            Simulate(x, r0, v0, accel, out Vec3 rT, out Vec3 vT);
            posError = rT.Length;
            velError = vT.Length;

            double cNorm = Math.Sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
            return new[]
            {
                rT.X / lengthScale, rT.Y / lengthScale, rT.Z / lengthScale,
                vT.X / velocityScale, vT.Y / velocityScale, vT.Z / velocityScale,
                cNorm - 1.0,
            };
        }

        private static void Simulate(double[] x, Vec3 r0, Vec3 v0, double accel, out Vec3 rT, out Vec3 vT)
        {
            Vec3 c = new Vec3(x[0], x[1], x[2]);
            Vec3 d = new Vec3(x[3], x[4], x[5]);
            double total = x[6];
            int steps = DefaultSteps;
            double h = total / steps;

            Vec3 r = r0;
            Vec3 v = v0;
            double t = 0.0;
            for (int i = 0; i < steps; i++)
            {
                // Classic RK4 on (r, v) with thrust direction evaluated at each sub-time.
                Vec3 k1r = v;
                Vec3 k1v = Thrust(c, d, accel, t);

                Vec3 k2r = v + 0.5 * h * k1v;
                Vec3 k2v = Thrust(c, d, accel, t + 0.5 * h);

                Vec3 k3r = v + 0.5 * h * k2v;
                Vec3 k3v = Thrust(c, d, accel, t + 0.5 * h);

                Vec3 k4r = v + h * k3v;
                Vec3 k4v = Thrust(c, d, accel, t + h);

                r = r + (h / 6.0) * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
                v = v + (h / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
                t += h;
            }

            rT = r;
            vT = v;
        }

        private static Vec3 Thrust(Vec3 c, Vec3 d, double accel, double t)
        {
            Vec3 w = c - t * d;
            double length = w.Length;
            return length > 0.0 ? (accel / length) * w : Vec3.Zero;
        }

        private static double[,] Jacobian(
            double[] x,
            Vec3 r0,
            Vec3 v0,
            double accel,
            double lengthScale,
            double velocityScale,
            double[] residual,
            double total)
        {
            // Finite differences with a step scaled to each unknown.
            double[] scale = { 1.0, 1.0, 1.0, 1.0 / total, 1.0 / total, 1.0 / total, total };
            var jacobian = new double[Unknowns, Unknowns];

            for (int j = 0; j < Unknowns; j++)
            {
                double h = 1e-7 * Math.Max(Math.Abs(x[j]), scale[j]);
                double[] perturbed = (double[])x.Clone();
                perturbed[j] += h;
                double[] r = Residual(perturbed, r0, v0, accel, lengthScale, velocityScale, out _, out _);
                for (int i = 0; i < Unknowns; i++)
                {
                    jacobian[i, j] = (r[i] - residual[i]) / h;
                }
            }

            return jacobian;
        }

        private static double[] Gauss(double[,] a, double[] b)
        {
            int n = b.Length;
            var m = (double[,])a.Clone();
            var rhs = (double[])b.Clone();

            for (int col = 0; col < n; col++)
            {
                int pivot = col;
                for (int row = col + 1; row < n; row++)
                {
                    if (Math.Abs(m[row, col]) > Math.Abs(m[pivot, col])) pivot = row;
                }

                if (Math.Abs(m[pivot, col]) < 1e-300) return null;

                if (pivot != col)
                {
                    for (int k = 0; k < n; k++)
                    {
                        double tmp = m[col, k];
                        m[col, k] = m[pivot, k];
                        m[pivot, k] = tmp;
                    }

                    double tmpB = rhs[col];
                    rhs[col] = rhs[pivot];
                    rhs[pivot] = tmpB;
                }

                for (int row = col + 1; row < n; row++)
                {
                    double factor = m[row, col] / m[col, col];
                    for (int k = col; k < n; k++)
                    {
                        m[row, k] -= factor * m[col, k];
                    }

                    rhs[row] -= factor * rhs[col];
                }
            }

            var solution = new double[n];
            for (int row = n - 1; row >= 0; row--)
            {
                double sum = rhs[row];
                for (int k = row + 1; k < n; k++)
                {
                    sum -= m[row, k] * solution[k];
                }

                solution[row] = sum / m[row, row];
            }

            return solution;
        }

        private static double[] Negate(double[] v)
        {
            var result = new double[v.Length];
            for (int i = 0; i < v.Length; i++) result[i] = -v[i];
            return result;
        }

        private static double[] Add(double[] x, double alpha, double[] step)
        {
            var result = new double[x.Length];
            for (int i = 0; i < x.Length; i++) result[i] = x[i] + alpha * step[i];
            return result;
        }

        private static double Norm(double[] v)
        {
            double sum = 0.0;
            for (int i = 0; i < v.Length; i++) sum += v[i] * v[i];
            return Math.Sqrt(sum);
        }
    }
}
