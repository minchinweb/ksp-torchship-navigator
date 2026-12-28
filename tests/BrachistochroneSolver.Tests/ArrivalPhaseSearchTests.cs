using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    /// <summary>The search uses most cores, so it must not run beside tests that have time limits.</summary>
    [CollectionDefinition("Arrival phase search", DisableParallelization = true)]
    public class ArrivalPhaseSearchCollection
    {
    }

    [Collection("Arrival phase search")]
    public class ArrivalPhaseSearchTests
    {
        private const double OneG = 9.80665;

        // KSP 1.12 gravitational parameters (m³/s²) and radii (m).
        private const double MuSun = 1.1723e18;
        private const double MuJool = 2.8253e14;
        private const double MuLaythe = 1.9620e12;
        private const double JoolOrbit = 68.773e9;
        private const double LaytheOrbit = 27.184e6;
        private const double LaytheParkingRadius = 1.1e6;
        private const double JoolKeepOut = 6.2e6; // 6000 km radius plus 200 km atmosphere.
        private const double LaytheKeepOut = 5.5e5; // 500 km radius plus 50 km atmosphere.

        private readonly ITestOutputHelper _output;
        private readonly ITrajectory _jool = Circle(JoolOrbit, MuSun, 2.0);

        public ArrivalPhaseSearchTests(ITestOutputHelper output)
        {
            _output = output;
        }

        private sealed class Fixed : ITrajectory
        {
            private readonly Vec3 _position;

            public Fixed(Vec3 position)
            {
                _position = position;
            }

            public Vec3 PositionAt(double time) => _position;

            public Vec3 VelocityAt(double time) => Vec3.Zero;
        }

        private static CircularOrbit Circle(double radius, double mu, double phase)
        {
            double rate = Math.Sqrt(mu / (radius * radius * radius));
            return new CircularOrbit(Vec3.Zero, radius, rate, phase, Vec3.UnitX, new Vec3(0.0, 1.0, 0.0));
        }

        private List<GravitySource> Bodies(ITrajectory laythe) => new List<GravitySource>
        {
            new GravitySource(new Fixed(Vec3.Zero), MuSun),
            new GravitySource(_jool, MuJool),
            new GravitySource(laythe, MuLaythe),
        };

        private State Start()
        {
            ITrajectory edge = new ChainedTrajectory(_jool, new Fixed(new Vec3(-2.4e9, 0.0, 0.0)));
            return new State(edge.PositionAt(0.0), edge.VelocityAt(0.0));
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1.6)]
        public void JoolToLaythe_FindsTheFastestClearPhase(double laythePhase)
        {
            ITrajectory laythe = new ChainedTrajectory(_jool, Circle(LaytheOrbit, MuJool, laythePhase));
            List<GravitySource> bodies = Bodies(laythe);
            State start = Start();
            Func<double, ITrajectory> target = phase => new ChainedTrajectory(laythe, Circle(LaytheParkingRadius, MuLaythe, phase));
            var keepOuts = new List<KeepOut> { new KeepOut(_jool, JoolKeepOut), new KeepOut(laythe, LaytheKeepOut) };

            var stopwatch = Stopwatch.StartNew();
            ArrivalPhaseCandidate best = ArrivalPhaseSearch.Solve(start, 0.0, target, bodies, keepOuts, OneG);
            stopwatch.Stop();

            Assert.NotNull(best);
            _output.WriteLine($"search best: phase {best.Phase:F4}, time {best.Burn.TotalTime:F3} s, " +
                              $"clearance {best.Clearance / 1000.0:F1} km, search took {stopwatch.ElapsedMilliseconds} ms");

            // Independent check of the clearance, from the last tenth of the burn at finer spacing.
            double clearance = FineClearance(start, best.Burn, bodies, laythe);
            Assert.True(clearance >= 0.0, $"path enters a keep-out sphere by {-clearance} m");
            Assert.InRange(best.Clearance, clearance - 2000.0, clearance + 2000.0);

            // Independent scan at phases the search did not use: none that is clear may be faster.
            var burns = new NBodyBurn[20];
            Parallel.For(0, burns.Length, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) },
                i => burns[i] = NBodyBurnSolver.Solve(start, 0.0, target(0.1 + i * 2.0 * Math.PI / burns.Length), bodies, OneG));
            int converged = 0;
            int clear = 0;
            for (int i = 0; i < burns.Length; i++)
            {
                if (!burns[i].Converged)
                {
                    _output.WriteLine($"search scan {0.1 + i * 2.0 * Math.PI / burns.Length:F3}: not converged");
                    continue;
                }

                converged++;
                double margin = FineClearance(start, burns[i], bodies, laythe);
                _output.WriteLine($"search scan {0.1 + i * 2.0 * Math.PI / burns.Length:F3}: time {burns[i].TotalTime:F2} s, clearance {margin / 1000.0:F0} km");
                if (margin < 0.0) continue;
                clear++;
                Assert.True(best.Burn.TotalTime <= burns[i].TotalTime + 0.1, $"scan found {burns[i].TotalTime} s, search {best.Burn.TotalTime} s");
            }

            _output.WriteLine($"search scan: {converged} of {burns.Length} converged, {clear} clear");
            Assert.True(clear > 0);
        }

        [Fact]
        public void NoClearPhase_ReturnsNull()
        {
            // The keep-out sphere holds the whole parking orbit, so every arrival is inside it.
            ITrajectory laythe = new ChainedTrajectory(_jool, Circle(LaytheOrbit, MuJool, 0.0));
            var keepOuts = new List<KeepOut> { new KeepOut(laythe, 1.2 * LaytheParkingRadius) };

            ArrivalPhaseCandidate best = ArrivalPhaseSearch.Solve(
                Start(), 0.0, phase => new ChainedTrajectory(laythe, Circle(LaytheParkingRadius, MuLaythe, phase)),
                Bodies(laythe), keepOuts, OneG, 4);

            Assert.Null(best);
        }

        private double FineClearance(State start, NBodyBurn burn, List<GravitySource> bodies, ITrajectory laythe)
        {
            double clearance = double.PositiveInfinity;
            for (int k = 0; k <= 200; k++)
            {
                double time = burn.TotalTime * (0.9 + 0.1 * k / 200.0);
                NBodyBurnSolver.Propagate(start, 0.0, bodies, OneG, burn.D, burn.C, time, 1000, 1.0, out Vec3 r, out _, out _);
                clearance = Math.Min(clearance, (r - _jool.PositionAt(time)).Length - JoolKeepOut);
                clearance = Math.Min(clearance, (r - laythe.PositionAt(time)).Length - LaytheKeepOut);
            }

            return clearance;
        }
    }
}
