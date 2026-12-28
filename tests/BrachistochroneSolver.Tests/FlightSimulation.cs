using System;
using System.Collections.Generic;
using System.Linq;
using BrachistochroneSolver;

namespace BrachistochroneSolver.Tests
{
    /// <summary>
    /// Flies a ship as KSP would, with errors the planner does not know about: gravity from one body at a
    /// time, switching at spheres of influence, thrust that grows as fuel burns, and a limited turn rate.
    /// </summary>
    internal sealed class FlightSimulation
    {
        private readonly List<SystemBody> _bodies;
        private readonly double _startAccel;
        private readonly double _exhaustSpeed;
        private readonly double _turnRate;
        private double _burned;
        private Vec3 _attitude;

        /// <param name="exhaustSpeed">Sets how fast the ship gets lighter (m/s). Infinite for constant thrust.</param>
        /// <param name="turnRate">Fastest turn (rad/s).</param>
        public FlightSimulation(
            IEnumerable<SystemBody> bodies, SystemBody body, State state, double time, double accel,
            double exhaustSpeed, double turnRate, Vec3 attitude)
        {
            _bodies = bodies.ToList();
            Body = body;
            State = state;
            Time = time;
            _startAccel = accel;
            _exhaustSpeed = exhaustSpeed;
            _turnRate = turnRate;
            _attitude = attitude;
        }

        /// <summary>Body whose sphere of influence the ship is in.</summary>
        public SystemBody Body { get; private set; }

        /// <summary>Relative to <see cref="Body"/>.</summary>
        public State State { get; private set; }

        public double Time { get; private set; }

        public bool Crashed { get; private set; }

        /// <summary>Speed change paid for with fuel so far (m/s).</summary>
        public double Spent { get; private set; }

        /// <summary>Full-throttle acceleration, which grows as mass falls (m/s²).</summary>
        public double FullAccel => _startAccel / (1.0 - _burned);

        /// <summary>Burns until <paramref name="until"/>, turning toward the wanted direction as fast as the ship can.</summary>
        /// <param name="wantedAccel">Acceleration to throttle to when pointing that way, as far as the engines can.</param>
        public void Burn(double until, Func<double, Vec3> direction, Func<double, Vec3, double> wantedAccel)
        {
            while (Time < until)
            {
                double distance = State.Position.Length;
                double orbitTime = Math.Sqrt(distance * distance * distance / Body.Mu);
                double h = Math.Min(until - Time, Math.Min(10.0, 0.005 * orbitTime));
                while (h > 1e-3 && Angle(direction(Time), direction(Time + h)) > 0.02) h *= 0.5;

                // Small steps through any real turn, also one that would fit in a single long step.
                if (Angle(_attitude, direction(Time + 0.5 * h)) > Math.Min(0.05, _turnRate * h) || Angle(_attitude, direction(Time + h)) > _turnRate * h)
                {
                    h = Math.Min(h, 0.05);
                }

                Turn(direction(Time + 0.5 * h), h);
                Step(h, wantedAccel(Time + 0.5 * h, _attitude));
                if (State.Position.Length < Body.KeepOutRadius) Crashed = true;
                SwitchBody();
            }
        }

        /// <summary>Changes the velocity at once, as an error after a burn.</summary>
        public void Push(Vec3 change) => State = new State(State.Position, State.Velocity + change);

        private static double Angle(Vec3 a, Vec3 b) => Math.Atan2(Vec3.Cross(a, b).Length, Vec3.Dot(a, b));

        private void Turn(Vec3 wanted, double h)
        {
            double angle = Angle(_attitude, wanted);
            double most = _turnRate * h;
            if (angle <= most)
            {
                _attitude = wanted;
                return;
            }

            Vec3 side = wanted - Vec3.Dot(wanted, _attitude) * _attitude;
            if (side.Length < 1e-9) side = Vec3.Cross(_attitude, Math.Abs(_attitude.Z) < 0.9 ? new Vec3(0.0, 0.0, 1.0) : Vec3.UnitX);
            _attitude = Math.Cos(most) * _attitude + (Math.Sin(most) / side.Length) * side;
            _attitude = _attitude / _attitude.Length;
        }

        private void Step(double h, double wantedAccel)
        {
            Vec3 r = State.Position;
            Vec3 v = State.Velocity;
            double accel = Math.Min(wantedAccel, FullAccel);
            Vec3 thrust = accel * _attitude;
            Spent += h * accel;
            _burned += h * accel * (1.0 - _burned) / _exhaustSpeed;
            Vec3 k1 = thrust + Gravity(r);
            Vec3 k2 = thrust + Gravity(r + 0.5 * h * v);
            Vec3 k3 = thrust + Gravity(r + 0.5 * h * v + 0.25 * h * h * k1);
            Vec3 k4 = thrust + Gravity(r + h * v + 0.5 * h * h * k2);
            State = new State(r + h * v + (h * h / 6.0) * (k1 + k2 + k3), v + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4));
            Time += h;
        }

        private Vec3 Gravity(Vec3 position)
        {
            double distance = position.Length;
            return -(Body.Mu / (distance * distance * distance)) * position;
        }

        private void SwitchBody()
        {
            if (State.Position.Length > StockSystem.SphereOfInfluence[Body.Name])
            {
                State = new State(State.Position + Body.Orbit.PositionAt(Time), State.Velocity + Body.Orbit.VelocityAt(Time));
                Body = Body.Parent;
                return;
            }

            foreach (SystemBody moon in _bodies.Where(b => b.Parent == Body))
            {
                Vec3 position = State.Position - moon.Orbit.PositionAt(Time);
                if (position.Length >= StockSystem.SphereOfInfluence[moon.Name]) continue;
                State = new State(position, State.Velocity - moon.Orbit.VelocityAt(Time));
                Body = moon;
                return;
            }
        }
    }
}
