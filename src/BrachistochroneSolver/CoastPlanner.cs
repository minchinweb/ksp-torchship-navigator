using System;
using System.Collections.Generic;
using System.Linq;

namespace BrachistochroneSolver
{
    /// <summary>One burn of a trip with coasts, in the frame of one body.</summary>
    public sealed class CoastLeg
    {
        internal CoastLeg(string name, SystemBody body, TransferPlan plan)
        {
            Name = name;
            Body = body;
            Plan = plan;
        }

        /// <summary>What the burn is for.</summary>
        public string Name { get; }

        /// <summary>Body in whose sphere of influence it takes place.</summary>
        public SystemBody Body { get; }

        public TransferPlan Plan { get; }
    }

    /// <summary>Where a trip with coasts is going. Corrections keep to it.</summary>
    public sealed class CoastGoal
    {
        internal CoastGoal(SystemBody body, double radius, Vec3 normal, double time, Vec3 place)
        {
            Body = body;
            Radius = radius;
            Normal = normal;
            Time = time;
            Place = place;
        }

        public SystemBody Body { get; }

        /// <summary>Radius of the final orbit (m).</summary>
        public double Radius { get; }

        /// <summary>The final orbit turns right-handed about this, as nearly as the approach allows.</summary>
        internal Vec3 Normal { get; }

        /// <summary>Planned arrival (s).</summary>
        public double Time { get; }

        /// <summary>Direction of the arrival point from the body, used when the trip ends at the parent.</summary>
        internal Vec3 Place { get; }
    }

    /// <summary>A trip of short burns with coasts between them.</summary>
    public sealed class CoastTrip
    {
        internal CoastTrip(CoastGoal goal, params CoastLeg[] legs)
        {
            Goal = goal;
            Legs = legs.Where(l => l != null).ToArray();
        }

        public CoastGoal Goal { get; }

        public IReadOnlyList<CoastLeg> Legs { get; }

        /// <summary>What is left after the first burn. Null after the last.</summary>
        public CoastTrip Rest() => Legs.Count > 1 ? new CoastTrip(Goal, Legs.Skip(1).ToArray()) : null;

        /// <summary>
        /// When to plan the rest again during a coast (s): after two thirds of it, because small errors only
        /// show later. Infinity when the next burn is near.
        /// </summary>
        public double NextLook(double now)
        {
            double left = Legs[0].Plan.StartTime - now;
            return left > ShortestLook ? now + 0.66 * left : double.PositiveInfinity;
        }

        private const double ShortestLook = 600.0;

        /// <summary>Speed change of all the burns (m/s).</summary>
        public double DeltaV => Legs.Sum(l => l.Plan.DeltaV);

        public double ArrivalTime => Legs[Legs.Count - 1].Plan.ArrivalTime;
    }

    /// <summary>
    /// Plans the usual cheap trips: a burn, a long coast and another burn. Follows KSP's rule that only one body
    /// pulls at a time. Works between orbits around a body, its moons, and moon to moon or planet to planet.
    /// </summary>
    public static class CoastPlanner
    {
        private const double FullThrustShare = 0.85;
        private const double CorrectionShare = 0.5;
        private const double ShortestBurn = 6.0;

        // Time from asking for a correction to its middle (s), for turning the ship.
        private const double CorrectionLead = 60.0;

        // Corrections smaller than this are not worth a burn (m/s).
        private const double LeastCorrection = 0.15;

        // Miss of the closest approach that the last burn can absorb, as a share of the orbit radius.
        private const double ApproachSlack = 0.01;

        private const int Finalists = 6;

        // A trip may cost this share more to leave one round of departure windows sooner.
        private const double WaitWorth = 0.05;

        // Longest search from an orbit nearly as high as a moon's, in turns of the ship.
        private const double MostTurns = 8.0;

        /// <summary>Cheapest trip, or null when none is found.</summary>
        /// <param name="ship">Ship's orbit relative to <paramref name="from"/>.</param>
        /// <param name="period">Time for one revolution of that orbit (s).</param>
        /// <param name="earliest">Earliest time for the first burn (s).</param>
        /// <param name="accel">Most acceleration to use (m/s²).</param>
        public static CoastTrip Plan(
            ITrajectory ship, double period, SystemBody from, double earliest, SystemBody to, double radius, IReadOnlyList<SystemBody> system, double accel)
        {
            SystemBody centre = Centre(from, to);
            if (centre == null) return null;

            var search = new Search(ship, period, from, to, centre, earliest, radius);
            foreach (Candidate candidate in search.Best(Finalists))
            {
                CoastTrip trip = search.Refine(candidate, system, accel);
                if (trip != null) return trip;
            }

            return null;
        }

        /// <summary>
        /// Plans the rest of a trip from where the ship is while coasting: a correction if it needs one, and the
        /// last burn. Null when that fails.
        /// </summary>
        /// <param name="ship">Relative to <paramref name="body"/> at <paramref name="time"/>.</param>
        public static CoastTrip Continue(State ship, SystemBody body, double time, CoastGoal goal, double accel)
        {
            var path = new Conic(ship, body.Mu, time);
            SystemBody centre = Centre(body, goal.Body);
            if (centre == null) return null;
            double kick = time + CorrectionLead;
            if (body == goal.Body && body.Parent != null && goal.Place.Length == 0.0) return Approach(path, body, time, kick, goal, accel);

            CoastTrip aimed = Aimed(path, body, centre, time, kick, goal, accel);
            CoastTrip drift = goal.Body != centre ? Drift(ship, body, centre, time, goal, accel) : null;

            // Close to the sphere of influence, aiming at a set time fails or costs far too much.
            return aimed == null || (drift != null && drift.DeltaV + LeastCorrection < aimed.DeltaV) ? drift : aimed;
        }

        /// <summary>The rest of a trip when the ship corrects now, if it needs to.</summary>
        private static CoastTrip Aimed(Conic path, SystemBody body, SystemBody centre, double time, double kick, CoastGoal goal, double accel)
        {
            // Aim at the arrival again from a little further on.
            var there = new State(path.PositionAt(kick), path.VelocityAt(kick));
            Vec3 velocity;
            CoastLeg last;
            CoastGoal reached;
            if (!TryAim(there, kick, body, centre, goal, accel, there.Velocity, out velocity, out last, out reached)) return null;
            double needed = (velocity - there.Velocity).Length;
            if (needed < LeastCorrection)
            {
                // Not worth a burn yet. Plan the last one from the path as it is.
                last = AsItIs(path, time, body, centre, reached, accel) ?? last;
                return new CoastTrip(reached, last);
            }

            CoastLeg correction = Kick("Correction", path, new Conic(new State(there.Position, velocity), body.Mu, kick), kick, needed, body, accel, CorrectionShare);
            return correction != null ? new CoastTrip(reached, correction, last) : null;
        }

        /// <summary>
        /// The rest of a trip when the ship coasts on into the sphere of influence and corrects there. Null when the
        /// present path does not lead into it.
        /// </summary>
        private static CoastTrip Drift(State ship, SystemBody body, SystemBody centre, double time, CoastGoal goal, double accel)
        {
            State start;
            double t;
            if (!TryLeave(ship, time, body, centre, out start, out t)) return null;
            var path = new Conic(start, centre.Mu, t);
            SystemBody to = goal.Body;
            double latest = goal.Time + 0.1 * (goal.Time - time);

            // Each step covers half of the gap, so it cannot jump over the edge.
            for (int i = 0; i < 200 && t < latest; i++)
            {
                var near = new State(path.PositionAt(t) - to.Orbit.PositionAt(t), path.VelocityAt(t) - to.Orbit.VelocityAt(t));
                double gap = near.Position.Length - to.SphereOfInfluence;
                if (gap < 1.0)
                {
                    var inside = new Conic(near, to.Mu, t);
                    var reached = new CoastGoal(to, goal.Radius, goal.Normal, inside.PeriapsisTime, goal.Place);
                    return inside.PeriapsisTime > t ? Approach(inside, to, t, t + CorrectionLead, reached, accel) : null;
                }

                t += 0.5 * gap / near.Velocity.Length;
            }

            return null;
        }

        /// <summary>The last burn, from where the present path leads.</summary>
        private static CoastLeg AsItIs(Conic path, double time, SystemBody body, SystemBody centre, CoastGoal goal, double accel)
        {
            State end;
            var now = new State(path.PositionAt(time), path.VelocityAt(time));
            if (goal.Body != centre)
            {
                // Well before the closest approach, but inside the sphere of influence.
                Conic there = null;
                double before = 0.0;
                Vec3 beside;
                if (!TryCoast(now, time, body, centre, goal.Time, out end)) return null;
                Vec3 excess = end.Velocity - goal.Body.Orbit.VelocityAt(goal.Time);
                if (!TryEntry(excess, goal.Body, goal.Radius, goal.Normal, out beside, out before)) return null;
                double entry = goal.Time - before;
                if (entry <= time || !TryCoast(now, time, body, centre, entry, out end)) return null;
                there = new Conic(
                    new State(end.Position - goal.Body.Orbit.PositionAt(entry), end.Velocity - goal.Body.Orbit.VelocityAt(entry)), goal.Body.Mu, entry);
                return there.Periapsis > goal.Body.KeepOutRadius ? Capture(there, goal.Body, there.PeriapsisTime, accel) : null;
            }

            if (!TryCoast(now, time, body, centre, goal.Time, out end)) return null;
            double radius = end.Position.Length;
            Vec3 x = end.Position / radius;
            Vec3 normal = goal.Normal - Vec3.Dot(goal.Normal, x) * x;
            normal = normal / normal.Length;
            double rate = Math.Sqrt(centre.Mu / radius) / radius;
            var ring = new CircularOrbit(Vec3.Zero, radius, rate, -rate * goal.Time, x, Vec3.Cross(normal, x));
            return Kick(
                "Into orbit", new Conic(end, centre.Mu, goal.Time), ring, goal.Time, (ring.VelocityAt(goal.Time) - end.Velocity).Length, centre, accel, FullThrustShare);
        }

        /// <summary>The rest of a trip once the ship is near the body it goes to.</summary>
        private static CoastTrip Approach(Conic path, SystemBody body, double time, double kick, CoastGoal goal, double accel)
        {
            double low = path.PeriapsisTime;
            if (Math.Abs(path.Periapsis - goal.Radius) > ApproachSlack * goal.Radius && kick + CorrectionLead < low)
            {
                // Raise or lower the closest approach by changing the sideways speed.
                var there = new State(path.PositionAt(kick), path.VelocityAt(kick));
                Vec3 up = there.Position / there.Position.Length;
                Vec3 side = there.Velocity - Vec3.Dot(there.Velocity, up) * up;
                side = side.Length > 1e-6 ? side / side.Length : Vec3.Cross(goal.Normal, up);

                // Pass on the side where the orbit turns the wanted way.
                if (Vec3.Dot(Vec3.Cross(up, side), goal.Normal) < 0.0) side = -side;
                double sideways = Vec3.Dot(there.Velocity, side);
                double falling = Vec3.Dot(there.Velocity, up);
                double r = there.Position.Length;

                // Energy and angular momentum give the sideways speed for the wanted periapsis directly.
                double wanted = Math.Sqrt(Math.Max(0.0, (falling * falling - 2.0 * body.Mu / r + 2.0 * body.Mu / goal.Radius) / (r * r / (goal.Radius * goal.Radius) - 1.0)));
                Vec3 velocity = there.Velocity + (wanted - sideways) * side;
                var better = new Conic(new State(there.Position, velocity), body.Mu, kick);
                CoastLeg correction = Kick("Correction", path, better, kick, Math.Abs(wanted - sideways), body, accel, CorrectionShare);
                CoastLeg then = Capture(better, body, better.PeriapsisTime, accel);
                return correction != null && then != null ? new CoastTrip(goal, correction, then) : null;
            }

            CoastLeg last = Capture(path, body, low, accel);
            return last != null && last.Plan.StartTime > time ? new CoastTrip(goal, last) : null;
        }

        /// <summary>Burn from the approach into a circular orbit at its lowest point.</summary>
        private static CoastLeg Capture(Conic path, SystemBody body, double low, double accel)
        {
            var end = new State(path.PositionAt(low), path.VelocityAt(low));
            Vec3 normal = Vec3.Cross(end.Position, end.Velocity);
            normal = normal / normal.Length;
            double radius = end.Position.Length;
            Vec3 x = end.Position / radius;
            double rate = Math.Sqrt(body.Mu / radius) / radius;
            var ring = new CircularOrbit(Vec3.Zero, radius, rate, -rate * low, x, Vec3.Cross(normal, x));
            return Kick("Into orbit", path, ring, low, (ring.VelocityAt(low) - end.Velocity).Length, body, accel, FullThrustShare);
        }

        /// <summary>Turns a sudden change from one path to another into a burn around the same time.</summary>
        private static CoastLeg Kick(
            string name, ITrajectory from, ITrajectory to, double middle, double deltaV, SystemBody body, double accel, double share)
        {
            var gravity = new[] { new GravitySource(TransferPlanner.AtOrigin.Instance, body.Mu) };
            var keepOut = new[] { new KeepOut(TransferPlanner.AtOrigin.Instance, body.KeepOutRadius) };
            double time = Math.Max(ShortestBurn, deltaV / (share * accel));
            for (int i = 0; i < 8; i++, time *= 1.12)
            {
                double start = middle - 0.5 * time;
                var state = new State(from.PositionAt(start), from.VelocityAt(start));
                NBodyBurn burn = GuidedBurnSolver.SolveBraking(state, start, to, gravity, time, fixedTime: true);
                if (burn == null || !burn.Converged) return null;
                double clearance = ArrivalPhaseSearch.Clearance(burn, keepOut);
                if (clearance < 0.0) return null;
                var plan = new TransferPlan(burn, 0.0, clearance, body, to, keepsTime: true);
                if (Math.Max(plan.AccelAt(start), plan.AccelAt(start + time)) <= accel) return new CoastLeg(name, body, plan);
            }

            return null;
        }

        /// <summary>
        /// Finds the velocity to leave a place with, to arrive as the goal says, and plans the last burn.
        /// </summary>
        /// <param name="guess">Rough velocity to start from.</param>
        private static bool TryAim(
            State there, double time, SystemBody body, SystemBody centre, CoastGoal goal, double accel, Vec3 guess,
            out Vec3 velocity, out CoastLeg last, out CoastGoal reached)
        {
            velocity = guess;
            last = null;
            reached = goal;
            SystemBody to = goal.Body;
            if (to == centre)
            {
                // To an orbit around the parent, or around the same body: a fixed place on that orbit.
                Vec3 place = goal.Radius * goal.Place;
                State end;
                if (!TryHit(there.Position, time, body, centre, place, goal.Time, ref velocity, out end)) return false;
                var path = new Conic(end, centre.Mu, goal.Time);
                if (path.Periapsis < centre.KeepOutRadius) return false;
                double rate = Math.Sqrt(centre.Mu / goal.Radius) / goal.Radius;
                var ring = new CircularOrbit(
                    Vec3.Zero, goal.Radius, rate, -rate * goal.Time, goal.Place, Vec3.Cross(goal.Normal, goal.Place));
                last = Kick("Into orbit", path, ring, goal.Time, (ring.VelocityAt(goal.Time) - end.Velocity).Length, centre, accel, FullThrustShare);
                return last != null;
            }

            // Aim beside the body, where its pull then leads to the right closest approach.
            Vec3 excess = Vec3.Zero;
            Vec3 previous = Vec3.Zero;
            Vec3 change = Vec3.Zero;
            double share = 0.6;
            bool known = false;
            for (int i = 0; i < 40; i++)
            {
                double entry = goal.Time;
                Vec3 aim = to.Orbit.PositionAt(goal.Time);
                if (known)
                {
                    double before;
                    Vec3 beside;
                    if (!TryEntry(excess, to, goal.Radius, goal.Normal, out beside, out before))
                    {
                        // Too slow to pass that high. Go back, and take a smaller step.
                        if (change.Length == 0.0) return false;
                        share *= 0.5;
                        excess = previous + share * change;
                        continue;
                    }
                    entry = goal.Time - before;
                    if (entry <= time) return false;
                    aim = to.Orbit.PositionAt(entry) + beside;
                }

                State end;
                if (!TryHit(there.Position, time, body, centre, aim, entry, ref velocity, out end)) return false;
                Vec3 found = end.Velocity - to.Orbit.VelocityAt(entry);

                // A full step overshoots, because aiming elsewhere changes the speed of arrival too. For a slow
                // arrival so does a smaller one, and then it swings back and forth.
                if (Vec3.Dot(found - excess, change) < 0.0) share *= 0.5;
                change = known ? found - excess : Vec3.Zero;
                previous = excess;
                excess = known ? excess + share * change : found;
                if (!known)
                {
                    // At the centre of the body there is no pull yet: this is the speed far from it.
                    known = true;
                    continue;
                }

                var path = new Conic(new State(end.Position - to.Orbit.PositionAt(entry), found), to.Mu, entry);
                double low = path.PeriapsisTime;
                if (Math.Abs(path.Periapsis - goal.Radius) > 0.2 * ApproachSlack * goal.Radius) continue;
                last = Capture(path, to, low, accel);
                reached = new CoastGoal(to, goal.Radius, goal.Normal, low, Vec3.Zero);
                return last != null;
            }

            return false;
        }

        /// <summary>
        /// Place and time of entering a sphere of influence for a wanted closest approach.
        /// </summary>
        /// <param name="excess">Velocity relative to the body at the entry.</param>
        /// <param name="before">Time from the entry to the closest approach (s).</param>
        private static bool TryEntry(Vec3 excess, SystemBody body, double radius, Vec3 normal, out Vec3 beside, out double before)
        {
            // Conserve energy and angular momentum between the edge and the closest approach.
            double edge = body.SphereOfInfluence;
            double speed = excess.Length;
            double fastest = Math.Sqrt(speed * speed + 2.0 * body.Mu * (1.0 / radius - 1.0 / edge));
            double sine = radius * fastest / (edge * speed);
            beside = Vec3.Zero;
            before = 0.0;
            if (!(sine < 1.0)) return false;

            Vec3 along = excess / speed;
            Vec3 plane = normal - Vec3.Dot(normal, along) * along;
            if (plane.Length < 1e-6) return false;
            plane = plane / plane.Length;

            // r × v must point along the plane's normal, and the ship must be coming in.
            Vec3 side = Vec3.Cross(along, plane);
            beside = edge * (sine * side - Math.Sqrt(1.0 - sine * sine) * along);
            before = new Conic(new State(beside, excess), body.Mu, 0.0).PeriapsisTime;
            return before > 0.0;
        }

        /// <summary>
        /// Adjusts the velocity until the path, ignoring the body it goes to, passes a place at a given time.
        /// </summary>
        /// <param name="aim">Relative to <paramref name="centre"/>.</param>
        /// <param name="end">State there, relative to <paramref name="centre"/>.</param>
        private static bool TryHit(
            Vec3 position, double time, SystemBody body, SystemBody centre, Vec3 aim, double arrival, ref Vec3 velocity, out State end)
        {
            end = default(State);
            double tolerance = Math.Max(1.0, 2e-9 * aim.Length);
            if (body == centre)
            {
                // With one body pulling all the way, the answer is known.
                Vec3 leave, arrive;
                Vec3 normal = Vec3.Cross(position, velocity);
                if (Lambert.TrySolve(position, aim, arrival - time, centre.Mu, normal, out leave, out arrive)) velocity = leave;
            }

            Vec3 v = velocity;
            State now;
            if (!TryCoast(new State(position, v), time, body, centre, arrival, out now)) return false;
            Vec3 miss = aim - now.Position;
            for (int i = 0; i < 40; i++)
            {
                if (miss.Length < tolerance)
                {
                    velocity = v;
                    end = now;
                    return true;
                }

                double step = 1e-6 * Math.Max(1.0, v.Length);
                var columns = new Vec3[3];
                var axes = new[] { Vec3.UnitX, new Vec3(0.0, 1.0, 0.0), new Vec3(0.0, 0.0, 1.0) };
                for (int k = 0; k < 3; k++)
                {
                    State plus, minus;
                    if (!TryCoast(new State(position, v + step * axes[k]), time, body, centre, arrival, out plus)) return false;
                    if (!TryCoast(new State(position, v - step * axes[k]), time, body, centre, arrival, out minus)) return false;
                    columns[k] = (plus.Position - minus.Position) / (2.0 * step);
                }

                double det = Vec3.Dot(columns[0], Vec3.Cross(columns[1], columns[2]));
                if (det == 0.0) return false;
                var change = new Vec3(
                    Vec3.Dot(miss, Vec3.Cross(columns[1], columns[2])) / det,
                    Vec3.Dot(columns[0], Vec3.Cross(miss, columns[2])) / det,
                    Vec3.Dot(columns[0], Vec3.Cross(columns[1], miss)) / det);
                if (change.Length > 0.1 * v.Length) change = (0.1 * v.Length / change.Length) * change;

                // Take a smaller step when a full one makes it worse.
                bool better = false;
                for (int half = 0; half < 12 && !better; half++, change = 0.5 * change)
                {
                    State next;
                    if (!TryCoast(new State(position, v + change), time, body, centre, arrival, out next)) continue;
                    if ((aim - next.Position).Length >= miss.Length) continue;
                    better = true;
                    v = v + change;
                    now = next;
                    miss = aim - next.Position;
                }

                if (!better) return false;
            }

            return false;
        }

        /// <summary>Coasts from near one body to a time when only the centre pulls.</summary>
        private static bool TryCoast(State ship, double time, SystemBody body, SystemBody centre, double until, out State end)
        {
            end = default(State);
            double leave;
            if (!TryLeave(ship, time, body, centre, out ship, out leave) || (body != centre && leave >= until)) return false;
            end = new Conic(ship, centre.Mu, leave).StateAt(until);
            return !double.IsNaN(end.Position.X);
        }

        /// <summary>State relative to the centre once only the centre pulls. That is at once when the ship is there already.</summary>
        private static bool TryLeave(State ship, double time, SystemBody body, SystemBody centre, out State outside, out double leave)
        {
            outside = ship;
            leave = time;
            if (body == centre) return true;
            var escape = new Conic(ship, body.Mu, time);
            double? edge = escape.TimeOutward(body.SphereOfInfluence);
            if (!edge.HasValue) return false;
            leave = edge.Value;
            outside = new State(escape.PositionAt(leave) + body.Orbit.PositionAt(leave), escape.VelocityAt(leave) + body.Orbit.VelocityAt(leave));
            return true;
        }

        /// <summary>Body that both orbit, directly or as one of its moons. Null when they are further apart.</summary>
        private static SystemBody Centre(SystemBody from, SystemBody to)
        {
            if (from == to || from.Parent == to) return to;
            if (to.Parent == from || (from.Parent != null && from.Parent == to.Parent)) return to.Parent;
            return null;
        }

        private struct Candidate
        {
            public double Leave;
            public double Time;
            public double Ahead;
            public double Cost;
        }

        /// <summary>Compares trips as sudden kicks between the bodies' centres.</summary>
        private sealed class Search
        {
            private readonly ITrajectory _ship;
            private readonly double _period;
            private readonly SystemBody _from;
            private readonly SystemBody _to;
            private readonly SystemBody _centre;
            private readonly double _earliest;
            private readonly double _radius;
            private readonly Vec3 _normal;
            private readonly double _parked;
            private readonly double _usual;

            public Search(ITrajectory ship, double period, SystemBody from, SystemBody to, SystemBody centre, double earliest, double radius)
            {
                _ship = ship;
                _period = period;
                _from = from;
                _to = to;
                _centre = centre;
                _earliest = earliest;
                _radius = radius;
                _parked = ship.PositionAt(earliest).Length;
                ITrajectory path = from == centre ? ship : from.Orbit;
                _normal = Vec3.Cross(path.PositionAt(earliest), path.VelocityAt(earliest));
                _normal = _normal / _normal.Length;
                double start = path.PositionAt(earliest).Length;
                double end = to == centre ? radius : to.Orbit.PositionAt(earliest).Length;
                double half = 0.5 * (start + end);
                _usual = Math.PI * Math.Sqrt(half * half * half / centre.Mu);
            }

            public IEnumerable<Candidate> Best(int count)
            {
                bool ends = _to == _centre;
                double wait = _from != _centre ? (ends ? 0.0 : Synodic(Turn(_from))) : ends ? _period : Math.Min(MostTurns * _period, Synodic(_period));
                int leaves = _from == _centre ? (int)Math.Ceiling(72.0 * Math.Max(1.0, wait / _period)) : ends ? 1 : 144;
                int aheads = ends ? 17 : 1;
                var all = new List<Candidate>();
                for (int i = 0; i < leaves; i++)
                {
                    for (int j = 0; j <= 28; j++)
                    {
                        for (int k = 0; k < aheads; k++)
                        {
                            all.Add(Rate(_earliest + wait * i / leaves, _usual * (0.35 + 0.05 * j), ends ? Math.PI * (0.62 + 0.05 * k) - 0.013 : 0.0));
                        }
                    }
                }

                var best = new List<Candidate>();
                foreach (Candidate start in all.Where(c => !double.IsInfinity(c.Cost)).OrderBy(c => c.Cost))
                {
                    // Not next to one already chosen.
                    double apart = Math.Max(1.0, wait / leaves * 3.0);
                    if (best.Any(b => Math.Abs(b.Leave - start.Leave) < apart && Math.Abs(b.Time - start.Time) < 0.2 * _usual && Math.Abs(b.Ahead - start.Ahead) < 0.4)) continue;
                    Candidate improved = Improve(start, wait / leaves, ends);
                    if (best.Any(b => Math.Abs(b.Leave - improved.Leave) < 0.3 * apart && Math.Abs(b.Time - improved.Time) < 0.05 * _usual)) continue;
                    best.Add(improved);
                    if (best.Count == count) break;
                }

                double worth = _from == _centre || ends ? 0.0 : WaitWorth / wait;
                return best.OrderBy(c => c.Cost * (1.0 + worth * (c.Leave - _earliest)));
            }

            /// <summary>Time until something with this period and the destination stand the same way again (s).</summary>
            private double Synodic(double a)
            {
                double b = Turn(_to);
                return a == b ? a : 1.0 / Math.Abs(1.0 / a - 1.0 / b);
            }

            private double Turn(SystemBody body)
            {
                var path = new Conic(new State(body.Orbit.PositionAt(_earliest), body.Orbit.VelocityAt(_earliest)), _centre.Mu, _earliest);
                return path.Period;
            }

            private Candidate Improve(Candidate best, double leave, bool ends)
            {
                double time = 0.05 * _usual;
                double ahead = ends ? 0.15 : 0.0;
                for (int round = 0; round < 60; round++)
                {
                    bool better = false;
                    foreach (int sign in new[] { -1, 1 })
                    {
                        foreach (Candidate next in new[]
                        {
                            Rate(Math.Max(_earliest, best.Leave + sign * leave), best.Time, best.Ahead),
                            Rate(best.Leave, best.Time + sign * time, best.Ahead),
                            Rate(best.Leave, best.Time, best.Ahead + sign * ahead),
                            Rate(Math.Max(_earliest, best.Leave + sign * leave), best.Time - sign * time, best.Ahead),
                        })
                        {
                            if (next.Cost >= best.Cost) continue;
                            best = next;
                            better = true;
                        }
                    }

                    if (better) continue;
                    leave *= 0.5;
                    time *= 0.5;
                    ahead *= 0.5;
                }

                return best;
            }

            private Candidate Rate(double leave, double time, double ahead)
            {
                var candidate = new Candidate { Leave = leave, Time = time, Ahead = ahead, Cost = double.PositiveInfinity };
                Vec3 from, to, start, end;
                if (!(time > 0.0) || !TryPath(candidate, out from, out to, out start, out end)) return candidate;

                double first;
                if (_from == _centre)
                {
                    first = (start - _ship.VelocityAt(leave)).Length;
                }
                else
                {
                    double excess = (start - _from.Orbit.VelocityAt(leave)).Length;
                    first = Math.Sqrt(excess * excess + 2.0 * _from.Mu / _parked) - Math.Sqrt(_from.Mu / _parked);
                }

                double last;
                if (_to == _centre)
                {
                    last = (Math.Sqrt(_centre.Mu / _radius) * Vec3.Cross(_normal, to / to.Length) - end).Length;
                }
                else
                {
                    double excess = (end - _to.Orbit.VelocityAt(leave + time)).Length;
                    last = Math.Sqrt(excess * excess + 2.0 * _to.Mu / _radius) - Math.Sqrt(_to.Mu / _radius);
                }

                if (new Conic(new State(from, start), _centre.Mu, leave).Periapsis < _centre.KeepOutRadius) return candidate;
                candidate.Cost = first + last;
                return candidate;
            }

            private bool TryPath(Candidate c, out Vec3 from, out Vec3 to, out Vec3 start, out Vec3 end)
            {
                from = _from == _centre ? _ship.PositionAt(c.Leave) : _from.Orbit.PositionAt(c.Leave);
                if (_to == _centre)
                {
                    Vec3 x = from / from.Length;
                    to = _radius * (Math.Cos(c.Ahead) * x + Math.Sin(c.Ahead) * Vec3.Cross(_normal, x));
                }
                else
                {
                    to = _to.Orbit.PositionAt(c.Leave + c.Time);
                }

                return Lambert.TrySolve(from, to, c.Time, _centre.Mu, _normal, out start, out end);
            }

            /// <summary>Makes a flyable trip of a candidate. Null when it does not work out.</summary>
            public CoastTrip Refine(Candidate c, IReadOnlyList<SystemBody> system, double accel)
            {
                Vec3 from, to, start, end;
                if (!TryPath(c, out from, out to, out start, out end)) return null;

                double kick = c.Leave;
                Vec3 guess = start;
                if (_from != _centre)
                {
                    // Leave where the parking orbit points the right way. Closest to the time wanted.
                    // The speed wanted is that at the edge of the sphere of influence, where the body still pulls.
                    Vec3 excess = start - _from.Orbit.VelocityAt(c.Leave);
                    double edge = Vec3.Dot(excess, excess) - 2.0 * _from.Mu / _from.SphereOfInfluence;
                    excess = (Math.Sqrt(Math.Max(0.01 * Vec3.Dot(excess, excess), edge)) / excess.Length) * excess;
                    kick = BestKick(excess, Math.Max(_earliest, c.Leave - 0.5 * _period), out guess);
                }

                SystemBody parent = _to.Parent;
                Vec3 normal = _normal;
                if (_to != _centre && parent != null)
                {
                    normal = Vec3.Cross(_to.Orbit.PositionAt(kick), _to.Orbit.VelocityAt(kick));
                    normal = normal / normal.Length;
                }

                var goal = new CoastGoal(_to, _radius, normal, c.Leave + c.Time, _to == _centre ? to / to.Length : Vec3.Zero);
                var there = new State(_ship.PositionAt(kick), _ship.VelocityAt(kick));
                if (_from != _centre)
                {
                    // Aim further and further along the way. Straight at the end, a rough guess does not settle.
                    var way = new Conic(new State(from, start), _centre.Mu, c.Leave);
                    foreach (double share in new[] { 0.3, 0.6, 0.85 })
                    {
                        double at = c.Leave + share * c.Time;
                        State there2;
                        if (!TryHit(there.Position, kick, _from, _centre, way.PositionAt(at), at, ref guess, out there2)) return null;
                    }
                }

                Vec3 velocity;
                CoastLeg last;
                CoastGoal reached;
                if (!TryAim(there, kick, _from, _centre, goal, accel, guess, out velocity, out last, out reached)) return null;
                var path = new Conic(new State(there.Position, velocity), _from.Mu, kick);
                if (path.Periapsis < _from.KeepOutRadius && Vec3.Dot(there.Position, velocity) < 0.0) return null;
                CoastLeg first = Kick(_from == _to ? "Leave orbit" : "Leave " + _from.Name, _ship, path, kick, (velocity - there.Velocity).Length, _from, accel, FullThrustShare);
                if (first == null || first.Plan.StartTime < _earliest - 1.0 || last.Plan.StartTime < first.Plan.ArrivalTime) return null;
                if (MeetsAnother(path, kick, last, system)) return null;
                return new CoastTrip(reached, first, last);
            }

            private double BestKick(Vec3 excess, double from, out Vec3 velocity)
            {
                double best = from;
                double cost = double.PositiveInfinity;
                double step = _period / 90.0;
                for (int i = 0; i < 90; i++)
                {
                    double time = from + i * step;
                    double c = KickCost(excess, time, out velocity);
                    if (c >= cost) continue;
                    cost = c;
                    best = time;
                }

                for (int i = 0; i < 40; i++, step *= 0.7)
                {
                    foreach (double time in new[] { best - step, best + step })
                    {
                        double c = KickCost(excess, time, out velocity);
                        if (time < from || c >= cost) continue;
                        cost = c;
                        best = time;
                    }
                }

                KickCost(excess, best, out velocity);
                return best;
            }

            /// <summary>Speed change to leave with a velocity far from the body, from where the ship is at a time.</summary>
            private double KickCost(Vec3 excess, double time, out Vec3 velocity)
            {
                Vec3 position = _ship.PositionAt(time);
                double r = position.Length;
                double speed = excess.Length;
                Vec3 up = position / r;
                Vec3 along = excess / speed;
                double cos = Vec3.Dot(up, along);
                double d = Math.Sqrt(_from.Mu / (r * Math.Max(1e-9, 1.0 + cos)) + 0.25 * speed * speed);
                velocity = (d + 0.5 * speed) * along + (d - 0.5 * speed) * up;

                // On the far side the path would first go down through the body.
                return Vec3.Dot(velocity, up) < -0.3 * velocity.Length ? double.PositiveInfinity : (velocity - _ship.VelocityAt(time)).Length;
            }

            /// <summary>Whether another moon or planet would bend the path on the way.</summary>
            private bool MeetsAnother(Conic path, double kick, CoastLeg last, IReadOnlyList<SystemBody> system)
            {
                SystemBody[] others = system.Where(b => b.Parent == _centre && b != _from && b != _to).ToArray();
                if (others.Length == 0) return false;
                double end = last.Plan.StartTime;
                const int checks = 400;
                for (int i = 1; i < checks; i++)
                {
                    double time = kick + (end - kick) * i / checks;
                    State state;
                    if (!TryCoast(new State(path.PositionAt(kick), path.VelocityAt(kick)), kick, _from, _centre, time, out state)) continue;
                    if (others.Any(b => (state.Position - b.Orbit.PositionAt(time)).Length < b.SphereOfInfluence)) return true;
                }

                return false;
            }
        }
    }
}
