using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Newton iteration with a finite-difference Jacobian and backtracking line search.
    /// Unknowns are scaled so that the finite-difference step is relative to each unknown's typical size.
    /// </summary>
    public static class NewtonSolver
    {
        /// <summary>
        /// Finds x where <paramref name="residual"/>(x) ≈ 0.
        /// </summary>
        /// <param name="residual">Residual function; its length must match <paramref name="x0"/>.</param>
        /// <param name="x0">Initial guess.</param>
        /// <param name="scale">Typical magnitude of each unknown, used for finite-difference steps.</param>
        /// <param name="maxIterations">Iteration limit.</param>
        /// <param name="tolerance">Stop when the residual's Euclidean norm falls below this.</param>
        /// <param name="iterations">Iterations used.</param>
        /// <param name="residualNorm">Final residual norm.</param>
        public static double[] Solve(
            Func<double[], double[]> residual,
            double[] x0,
            double[] scale,
            int maxIterations,
            double tolerance,
            out int iterations,
            out double residualNorm)
        {
            double[] x = (double[])x0.Clone();
            double[] r = residual(x);
            int n = x.Length;

            for (iterations = 0; iterations < maxIterations && Norm(r) > tolerance; iterations++)
            {
                double[,] jacobian = Jacobian(residual, x, scale);
                double[] step = Gauss(jacobian, Negate(r));
                if (step == null) break;

                double alpha = 1.0;
                double[] trial = null;
                double[] trialResidual = null;
                bool improved = false;
                for (int k = 0; k < 30; k++)
                {
                    trial = Add(x, alpha, step, n);
                    trialResidual = residual(trial);
                    if (Norm(trialResidual) < Norm(r))
                    {
                        improved = true;
                        break;
                    }

                    alpha *= 0.5;
                }

                if (!improved) break;
                x = trial;
                r = trialResidual;
            }

            residualNorm = Norm(r);
            return x;
        }

        private static double[,] Jacobian(Func<double[], double[]> residual, double[] x, double[] scale)
        {
            // Central differences: N-body shooting is badly conditioned, and the error of a one-sided
            // difference there is large enough to send Newton the wrong way.
            int n = x.Length;
            var jacobian = new double[n, n];
            for (int j = 0; j < n; j++)
            {
                double h = 1e-8 * Math.Max(Math.Abs(x[j]), scale[j]);
                double[] above = (double[])x.Clone();
                above[j] += h;
                double[] below = (double[])x.Clone();
                below[j] -= h;
                double[] ra = residual(above);
                double[] rb = residual(below);
                for (int i = 0; i < n; i++)
                {
                    jacobian[i, j] = (ra[i] - rb[i]) / (above[j] - below[j]);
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

        private static double[] Add(double[] x, double alpha, double[] step, int n)
        {
            var result = new double[n];
            for (int i = 0; i < n; i++) result[i] = x[i] + alpha * step[i];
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
