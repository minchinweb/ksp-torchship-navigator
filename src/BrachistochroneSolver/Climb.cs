using System;

namespace BrachistochroneSolver
{
    /// <summary>A launch: how to climb, and the burn that takes over above the air.</summary>
    public sealed class Launch
    {
        internal Launch(TransferPlan plan, double liftOff, Vec3 lean, double coastAt, double climbCost)
        {
            Plan = plan;
            LiftOff = liftOff;
            Lean = lean;
            CoastAt = coastAt;
            DeltaV = climbCost + plan.DeltaV;
        }

        public TransferPlan Plan { get; }

        /// <summary>When to lift off. In the past for a ship on its way up (s).</summary>
        public double LiftOff { get; }

        /// <summary>Direction the climb leans over to.</summary>
        public Vec3 Lean { get; }

        /// <summary>The engines rest while the ship would coast up to this distance from the body's centre (m).</summary>
        public double CoastAt { get; }

        /// <summary>Speed change of the climb and the burn together (m/s).</summary>
        public double DeltaV { get; }
    }

    /// <summary>
    /// Works out where a climb by the rules in <see cref="Ascent"/> ends, and plans a burn from there. Without
    /// it a plan would start at rest above the air, and a weak ship would sink back.
    /// </summary>
    public sealed class Climb
    {
        private const double Step = 0.1;
        private const double Longest = 1500.0;

        // Drag of a usual rocket (m²/kg), for a rough climb.
        private const double Drag = 5.0e-5;

        private readonly double _mu;
        private readonly Vec3 _spin;
        private readonly double _ground;
        private readonly double _air;
        private readonly double _top;
        private readonly Func<double, double> _densityAt;
        private readonly double _fullAccel;

        /// <param name="mu">Gravitational parameter of the body (m³/s²).</param>
        /// <param name="spin">Its spin axis, with the spin rate as length (rad/s).</param>
        /// <param name="ground">Distance of the ground below the ship from the body's centre (m).</param>
        /// <param name="air">Distance of the top of the air, or of the highest terrain (m).</param>
        /// <param name="top">Distance at which the burn takes over (m).</param>
        /// <param name="densityAt">Air density at a distance from the centre (kg/m³). Called on any thread.</param>
        /// <param name="fullAccel">Full-throttle acceleration (m/s²).</param>
        public Climb(double mu, Vec3 spin, double ground, double air, double top, Func<double, double> densityAt, double fullAccel)
        {
            _mu = mu;
            _spin = spin;
            _ground = ground;
            _air = air;
            _top = top;
            _densityAt = densityAt;
            _fullAccel = fullAccel;
        }

        /// <summary>Climbs from <paramref name="start"/>. False when the ship does not get up there.</summary>
        /// <param name="start">Relative to the body's centre, in fixed axes.</param>
        /// <param name="lean">Direction to lean over to.</param>
        /// <param name="coastAt">See <see cref="Launch.CoastAt"/>. Infinite to keep the engines on.</param>
        public bool TryFly(State start, Vec3 lean, double coastAt, out State end, out double duration, out double cost)
        {
            cost = 0.0;
            Vec3 position = start.Position;
            Vec3 velocity = start.Velocity;
            double lowest = Math.Min(_ground, position.Length) - 1.0;
            for (duration = 0.0; duration < Longest; duration += Step)
            {
                double distance = position.Length;
                if (distance >= _top || distance < lowest) break;

                Vec3 up = position / distance;
                Vec3 airspeed = velocity - Vec3.Cross(_spin, position);
                double density = _densityAt(distance);
                double gravity = _mu / (distance * distance);
                Vec3 nose = Ascent.Nose(new State(position, velocity), airspeed, lean, _ground, _air, density, gravity, _fullAccel);
                bool coast = Ascent.Apoapsis(new State(position, velocity), _mu) >= coastAt;
                double accel = coast ? 0.0 : Ascent.Accel(airspeed.Length, density, gravity, _fullAccel);
                cost += Step * accel;
                velocity = velocity + Step * (accel * nose - gravity * up - (Drag * density * airspeed.Length) * airspeed);
                position = position + Step * velocity;
            }

            end = new State(position, velocity);
            return position.Length >= _top;
        }

        /// <summary>
        /// Plans a launch into orbit around the same body, or the rest of one. This is a usual launch and not
        /// the fastest: a burn that never rests would have to waste most of its fuel on such a short way.
        /// Null when there is no way.
        /// </summary>
        /// <param name="ship">Ship at <paramref name="time"/>, relative to the body's centre.</param>
        public Launch ToOrbit(State ship, double time, SystemBody body, double radius, double accel)
        {
            Vec3 along = Vec3.Cross(Normal(body, time), ship.Position);
            State end;
            double duration;
            double cost;
            if (!TryFly(ship, along, radius, out end, out duration, out cost)) return null;
            TransferPlan plan = TransferPlanner.Insert(end, time + duration, body, radius, accel);
            return plan != null ? new Launch(plan, time, along, radius, cost) : null;
        }

        /// <summary>Plans a launch to somewhere else, or the rest of one. Null when there is no way.</summary>
        /// <param name="ship">Ship at <paramref name="time"/>, relative to the body's centre.</param>
        /// <param name="maxWait">Longest wait on the ground (s). 0 for a ship on its way up.</param>
        /// <param name="lean">Lean of the climb under way, or null for none.</param>
        /// <param name="plan">Plans a burn from a path, an earliest start and a longest wait.</param>
        public Launch Away(
            State ship, double time, double maxWait, Vec3? lean, Func<ITrajectory, double, double, TransferPlan> plan)
        {
            Vec3 up = ship.Position / ship.Position.Length;
            Vec3 east = Vec3.Cross(_spin, up);
            Vec3[] tries = lean.HasValue ? new[] { lean.Value } : east.Length > 0.0 ? new[] { east, up } : new[] { up };
            Launch best = null;
            foreach (Vec3 first in tries)
            {
                State end;
                double duration;
                double cost;
                if (!TryFly(ship, first, double.PositiveInfinity, out end, out duration, out cost)) continue;
                TransferPlan found = plan(new TurningState(end, _spin, time + duration), time + duration, maxWait);
                if (found == null) continue;

                // The climb had better lean toward the burn. Now that this is known, climb again.
                double liftOff = found.StartTime - duration;
                Vec3 leaning = new TurningState(new State(first, Vec3.Zero), _spin, time).PositionAt(liftOff);
                for (int round = 0; round < 2; round++)
                {
                    var waiting = new TurningState(ship, _spin, time);
                    var from = new State(waiting.PositionAt(liftOff), waiting.VelocityAt(liftOff));
                    Vec3 toward = found.DirectionAt(found.StartTime, 0.0);
                    double again;
                    double costAgain;
                    if (!TryFly(from, toward, double.PositiveInfinity, out end, out again, out costAgain)) break;
                    TransferPlan closer = plan(new FixedState(end), liftOff + again, 0.0);
                    if (closer == null || (closer.IsRough && !found.IsRough)) break;
                    found = closer;
                    leaning = toward;
                    cost = costAgain;
                }

                bool better = best == null || (best.Plan.IsRough && !found.IsRough)
                    || (best.Plan.IsRough == found.IsRough && found.ArrivalTime < best.Plan.ArrivalTime);
                if (better) best = new Launch(found, liftOff, leaning, double.PositiveInfinity, cost);
            }

            return best;
        }

        private static Vec3 Normal(SystemBody body, double time)
        {
            Vec3 normal = Vec3.Cross(body.Orbit.PositionAt(time), body.Orbit.VelocityAt(time));
            return normal / normal.Length;
        }

        /// <summary>A state that turns with the body, as the end of a climb does while the ship waits to launch.</summary>
        private sealed class TurningState : ITrajectory
        {
            private readonly State _state;
            private readonly Vec3 _spin;
            private readonly double _time;

            public TurningState(State state, Vec3 spin, double time)
            {
                _state = state;
                _spin = spin;
                _time = time;
            }

            public Vec3 PositionAt(double time) => Turn(_state.Position, time);

            public Vec3 VelocityAt(double time) => Turn(_state.Velocity, time);

            private Vec3 Turn(Vec3 v, double time)
            {
                double rate = _spin.Length;
                if (rate == 0.0) return v;
                Vec3 axis = _spin / rate;
                double angle = rate * (time - _time);
                return Math.Cos(angle) * v + Math.Sin(angle) * Vec3.Cross(axis, v) + ((1.0 - Math.Cos(angle)) * Vec3.Dot(axis, v)) * axis;
            }
        }
    }
}
