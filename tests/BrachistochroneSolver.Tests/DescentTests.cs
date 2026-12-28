using System;
using BrachistochroneSolver;
using Xunit;
using Xunit.Abstractions;

namespace BrachistochroneSolver.Tests
{
    /// <summary>Flies descents over turning ground, with a limited turn rate and air where there is any.</summary>
    public class DescentTests
    {
        private const double OneG = 9.80665;

        // Fitted to the stand-off seen in KSP: 22° of lean at 64 m/s cancelled a thrust of 1 G (m²/kg).
        private const double SideForce = 2.0e-3;

        private readonly ITestOutputHelper _output;

        public DescentTests(ITestOutputHelper output)
        {
            _output = output;
        }

        // Hover: start height above the ground (m). Drift: starting level speed (m/s). Lean: starting angle from
        // upright (degrees). Drag: along the ship (m²/kg), in air with a 5.6 km scale height. Day: length (s).
        [Theory]
        [InlineData("Mun", 2.0e5, 138984.0, 1.0, 6000.0, 0.0, 90.0, 0.0, false)]
        [InlineData("Mun", 2.0e5, 138984.0, 1.0, 6000.0, 0.0, 30.0, 0.0, true)]
        [InlineData("Mun", 2.0e5, 138984.0, 10.0, 8000.0, 5.0, 180.0, 0.0, false)]
        [InlineData("Mun", 2.0e5, 138984.0, 10.0, 8000.0, 5.0, 60.0, 0.0, true)]
        [InlineData("Mun", 2.0e5, 138984.0, 0.4, 8000.0, 10.0, 90.0, 0.0, false)]
        [InlineData("Mun", 2.0e5, 138984.0, 0.4, 8000.0, 10.0, 30.0, 0.0, true)]
        [InlineData("Minmus", 6.0e4, 40400.0, 1.0, 6000.0, 5.0, 90.0, 0.0, false)]
        [InlineData("Minmus", 6.0e4, 40400.0, 1.0, 6000.0, 5.0, 30.0, 0.0, true)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 2.0, 71000.0, 5.0, 90.0, 0.0, false)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 2.0, 71000.0, 5.0, 30.0, 0.0, true)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 2.0, 71000.0, 5.0, 90.0, 6.0e-5, false)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 2.0, 71000.0, 5.0, 30.0, 6.0e-5, true)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 10.0, 71000.0, 5.0, 180.0, 6.0e-5, false)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 10.0, 71000.0, 5.0, 60.0, 6.0e-5, true)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 10.0, 71000.0, 20.0, 90.0, 6.0e-5, false)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 10.0, 71000.0, 20.0, 30.0, 6.0e-5, true)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 4.0, 71000.0, 20.0, 90.0, 6.0e-5, false)]
        [InlineData("Kerbin", 6.0e5, 21549.4, 4.0, 71000.0, 20.0, 30.0, 6.0e-5, true)]
        public void Descent_TouchesDownSoftlyAtTheSite(string name, double radius, double day, double gees, double hover, double drift, double lean, double drag, bool falling)
        {
            double mu = StockSystem.Create()[name].Mu;
            double full = gees * OneG;
            double spin = 2.0 * Math.PI / day;
            const double dt = 0.02;
            double turn = 20.0 * Math.PI / 180.0 * dt;
            var axis = new Vec3(0.0, 0.0, 1.0);

            // In axes that turn with the ground, so the site stands still.
            Vec3 site = radius * Vec3.UnitX;
            Vec3 position = (radius + hover) * Vec3.UnitX;
            Vec3 velocity = drift * new Vec3(0.0, 0.6, 0.8);
            if (falling) velocity = velocity - Descent.EntrySpeed(hover, mu / (radius * radius), full, drag > 0.0) * Vec3.UnitX;
            Vec3 attitude = Math.Cos(lean * Math.PI / 180.0) * Vec3.UnitX + Math.Sin(lean * Math.PI / 180.0) * new Vec3(0.0, 1.0, 0.0);
            double time = 0.0;
            double spent = 0.0;
            double fastest = 0.0;
            double pressure = 0.0;
            while (position.Length > radius && time < 3000.0)
            {
                Vec3 up = position / position.Length;
                double gravity = mu / Vec3.Dot(position, position);
                double density = drag > 0.0 ? 1.225 * Math.Exp(-(position.Length - radius) / 5600.0) : 0.0;
                pressure = Math.Max(pressure, 0.5 * density * Vec3.Dot(velocity, velocity));
                Vec3 wanted = Descent.Thrust(up, velocity, position.Length - radius, site - position, gravity, full, density);
                Vec3 aim = wanted.Length > 0.0 ? wanted / wanted.Length : up;
                double angle = Math.Atan2(Vec3.Cross(attitude, aim).Length, Vec3.Dot(attitude, aim));
                if (angle <= turn) attitude = aim;
                else
                {
                    Vec3 side = aim - Vec3.Dot(aim, attitude) * attitude;
                    if (side.Length < 1e-9) side = new Vec3(0.0, 1.0, 0.0);
                    attitude = Math.Cos(turn) * attitude + (Math.Sin(turn) / side.Length) * side;
                }

                double accel = angle < Descent.MostError ? wanted.Length : 0.0;
                Vec3 spinning = -2.0 * spin * Vec3.Cross(axis, velocity) - spin * spin * Vec3.Cross(axis, Vec3.Cross(axis, position));

                // Fins and hull push against sideways motion far more than against motion along the ship. A
                // ship that leans toward the site while falling is pushed away from it, as seen in KSP.
                Vec3 sideways = velocity - Vec3.Dot(velocity, attitude) * attitude;
                Vec3 air = -density * velocity.Length * (drag * velocity + SideForce * sideways);
                velocity = velocity + dt * (accel * attitude - gravity * up + spinning + air);
                position = position + dt * velocity;
                time += dt;
                spent += dt * accel;
                fastest = Math.Max(fastest, velocity.Length);
            }

            Vec3 end = position / position.Length;
            double down = -Vec3.Dot(velocity, end);
            double level = (velocity + down * end).Length;
            double miss = (position - site).Length;
            _output.WriteLine($"descent {name} {gees} G: {time:F0} s, down {down:F2} m/s, level {level:F2} m/s, miss {miss:F1} m, fastest {fastest:F0} m/s, up to {pressure / 1000.0:F0} kPa, spent {spent:F0} m/s");
            if (falling)
            {
                double estimate = Descent.Cost(
                    hover, Descent.EntrySpeed(hover, mu / (radius * radius), full, drag > 0.0), mu, radius, full,
                    r => drag > 0.0 ? 1.225 * Math.Exp((radius - r) / 5600.0) : 0.0);
                _output.WriteLine($"  estimated {estimate:F0} m/s");
                Assert.InRange(estimate, 0.95 * spent, 1.6 * spent);
            }

            Assert.InRange(down, 0.5, 2.5);
            Assert.InRange(pressure, 0.0, 25000.0);
            Assert.InRange(level, 0.0, 0.5);
            Assert.InRange(miss, 0.0, 25.0);
            Assert.True(Vec3.Dot(attitude, end) > 0.98, "not upright");
        }
    }
}
