using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace BrachistochroneSolver
{
    /// <summary>A burn from the ship's orbit to a target orbit.</summary>
    public sealed class TransferPlan
    {
        private const int DeltaVSteps = 32;

        /// <summary>Share of the thrust kept while flipping, so that a ship steering by its engine can still turn.</summary>
        public const double TurningShare = 0.05;

        /// <summary>Thrust comes back once the ship points this close to the new direction (rad).</summary>
        public const double TurnedAngle = 15.0 * Math.PI / 180.0;

        private readonly double _accel;

        // Short burn that brings the ship back to the spiral it is on, or null.
        private readonly NBodyBurn _tracking;

        /// <param name="accel">Thrust acceleration (m/s²), or 0 for a braking burn, which sets its own.</param>
        /// <param name="arrival">Path to arrive on, relative to the target body.</param>
        /// <param name="departure">Spiral flown before the burn, or null.</param>
        /// <param name="capture">Spiral flown after the burn, or null.</param>
        public TransferPlan(
            NBodyBurn burn, double accel, double clearance, SystemBody frame, ITrajectory arrival,
            Spiral departure = null, Spiral capture = null, bool keepsTime = false)
            : this(burn, accel, clearance, frame, arrival, departure, capture, null)
        {
            KeepsTime = keepsTime;
        }

        private TransferPlan(
            NBodyBurn burn, double accel, double clearance, SystemBody frame, ITrajectory arrival,
            Spiral departure, Spiral capture, NBodyBurn tracking)
        {
            _accel = accel;
            Burn = burn;
            Clearance = clearance;
            Frame = frame;
            Arrival = arrival;
            Departure = departure;
            Capture = capture;
            _tracking = tracking;
            double sum = 0.0;
            for (int i = 0; i < DeltaVSteps; i++) sum += BurnAccelAt(burn.StartTime + burn.TotalTime * (i + 0.5) / DeltaVSteps);
            DeltaV = sum / DeltaVSteps * burn.TotalTime
                + (departure != null ? departure.Accel * departure.Duration : 0.0)
                + (capture != null ? capture.Accel * capture.Duration : 0.0);
        }

        public NBodyBurn Burn { get; }

        /// <summary>
        /// True when the burn misses the target by <see cref="NBodyBurn.PositionError"/>. It still points
        /// the right way: start it, and plan again on the way.
        /// </summary>
        public bool IsRough => !Burn.Converged;

        /// <summary>Spiral away from the first body before <see cref="Burn"/>, for weak engines. Usually null.</summary>
        public Spiral Departure { get; }

        /// <summary>Spiral down to the final orbit after <see cref="Burn"/>, for weak engines. Usually null.</summary>
        public Spiral Capture { get; }

        /// <summary>
        /// True for a burn that joins a path at a set time, as before and after a coast. Corrections then
        /// change the thrust and not the time.
        /// </summary>
        public bool KeepsTime { get; }

        /// <summary>When the engines start.</summary>
        public double StartTime => Burn.StartTime - (Departure != null ? Departure.Duration : 0.0);

        /// <summary>When the main burn ends, and the last spiral starts if there is one.</summary>
        public double BurnEnd => Burn.StartTime + Burn.TotalTime;

        public double ArrivalTime => BurnEnd + (Capture != null ? Capture.Duration : 0.0);

        /// <summary>When the ship should be halfway through its flip, or null when no flip is left.</summary>
        public double? FlipTime => Burn.StartTime + Burn.FlipTime;

        /// <summary>Thrust is on for the whole burn, so this is acceleration times burn time (m/s).</summary>
        public double DeltaV { get; }

        /// <summary>Smallest height of the path above any body's keep-out radius (m).</summary>
        public double Clearance { get; }

        /// <summary>True after the flip, when corrections change the thrust instead of flipping again.</summary>
        public bool IsBraking => _accel == 0.0;

        /// <summary>Path to arrive on, relative to the target body. Corrections keep to it.</summary>
        public ITrajectory Arrival { get; }

        /// <summary>Acceleration the engines should give at <paramref name="time"/> (m/s²).</summary>
        public double AccelAt(double time)
        {
            double elapsed;
            Spiral spiral = SpiralAt(time, out elapsed);
            if (spiral == null) return BurnAccelAt(time);
            return IsTracking(time) ? (_tracking.C - (time - _tracking.StartTime) * _tracking.D).Length : spiral.Accel;
        }

        /// <summary>
        /// Same, but throttled down to <see cref="TurningShare"/> from the start of the flip until the ship
        /// points within <see cref="TurnedAngle"/> of the new direction, so that it does not push itself
        /// sideways. This costs no time: thrust during a turn does not change the speed along the path anyway.
        /// </summary>
        /// <param name="pointing">Where the ship points, any length.</param>
        /// <param name="turnTime">Time the ship takes to turn around (s).</param>
        public double AccelAt(double time, Vec3 pointing, double turnTime)
        {
            double accel = AccelAt(time);
            double elapsed;
            bool flipping = IsBraking || (FlipTime.HasValue && time >= FlipTime.Value - 0.5 * turnTime);
            if (!flipping || SpiralAt(time, out elapsed) != null) return accel;

            Vec3 wanted = DirectionAt(time, turnTime);
            double angle = Math.Atan2(Vec3.Cross(pointing, wanted).Length, Vec3.Dot(pointing, wanted));
            return angle > TurnedAngle ? TurningShare * accel : accel;
        }

        private double BurnAccelAt(double time)
        {
            if (!IsBraking) return _accel;
            double elapsed = Math.Max(0.0, Math.Min(Burn.TotalTime, time - Burn.StartTime));
            return (Burn.C - elapsed * Burn.D).Length;
        }

        /// <summary>
        /// Direction to point at <paramref name="time"/>. Starts the flip half of <paramref name="turnTime"/>
        /// early, so that the ship is halfway round when the plan is.
        /// </summary>
        /// <param name="turnTime">Time the ship takes to turn around (s).</param>
        public Vec3 DirectionAt(double time, double turnTime)
        {
            double elapsed;
            Spiral spiral = SpiralAt(time, out elapsed);
            if (spiral != null) return IsTracking(time) ? _tracking.ThrustDirectionAt(time - _tracking.StartTime) : spiral.DirectionAt(elapsed);

            elapsed = time - Burn.StartTime;
            double? flip = Burn.FlipTime;
            bool turning = flip.HasValue && elapsed < flip.Value + 0.5 * turnTime && elapsed > flip.Value - 0.5 * turnTime;
            return Burn.ThrustDirectionAt(turning ? flip.Value + 0.5 * turnTime : elapsed);
        }

        /// <summary>When to plan again after doing so at <paramref name="last"/>, or infinity for never.</summary>
        public double NextCorrection(double last)
        {
            double elapsed;
            Spiral spiral = SpiralAt(last, out elapsed);
            double next = last + CorrectionSchedule.Interval((spiral == null ? BurnEnd : ArrivalTime) - last);
            if (spiral != null) next = Math.Min(next, last + Math.Max(CorrectionSchedule.MinInterval, 0.25 * spiral.LookAhead(elapsed)));

            // Always correct on going from one part to the next.
            if (last < Burn.StartTime) return Math.Min(next, Burn.StartTime);
            if (Capture != null && last < BurnEnd - StageSlack) return next > BurnEnd - CorrectionSchedule.LastCorrection ? BurnEnd : next;
            return next < ArrivalTime - CorrectionSchedule.LastCorrection ? next : double.PositiveInfinity;
        }

        // Times this close to the end of a part count as the next part (s).
        private const double StageSlack = 1e-3;

        /// <summary>Spiral under way at <paramref name="time"/>, or null during the main burn.</summary>
        internal Spiral SpiralAt(double time, out double elapsed)
        {
            bool leaving = Departure != null && time < Burn.StartTime - StageSlack;
            bool arriving = Capture != null && time >= BurnEnd - StageSlack;
            elapsed = leaving ? time - StartTime : time - BurnEnd;
            return leaving ? Departure : arriving ? Capture : null;
        }

        internal TransferPlan WithTracking(NBodyBurn tracking) =>
            new TransferPlan(Burn, _accel, Clearance, Frame, Arrival, Departure, Capture, tracking);

        private bool IsTracking(double time) =>
            _tracking != null && time >= _tracking.StartTime && time <= _tracking.StartTime + _tracking.TotalTime;

        /// <summary>Everything needed to steer by the plan and correct it, as one line for a save file.</summary>
        public string ToText()
        {
            var arrival = new State(Arrival.PositionAt(BurnEnd), Arrival.VelocityAt(BurnEnd));
            var numbers = new List<double> { _accel, Clearance, Burn.StartTime, Burn.TotalTime, Burn.PositionError, Burn.VelocityError };
            var vectors = new List<Vec3> { Burn.C, Burn.D, arrival.Position, arrival.Velocity };
            foreach (Spiral spiral in new[] { Departure, Capture })
            {
                numbers.Add(spiral != null ? spiral.Mu : 0.0);
                numbers.Add(spiral != null ? spiral.Accel : 0.0);
                vectors.Add(spiral != null ? spiral.Orbit.Position : Vec3.Zero);
                vectors.Add(spiral != null ? spiral.Orbit.Velocity : Vec3.Zero);
            }

            foreach (Vec3 v in vectors) numbers.AddRange(new[] { v.X, v.Y, v.Z });
            return Burn.Converged + " " + string.Join(" ", numbers.Select(n => n.ToString("R", CultureInfo.InvariantCulture)))
                + (KeepsTime ? " T" : string.Empty);
        }

        /// <summary>
        /// Plan from <see cref="ToText"/>, or null when the text is damaged. It has no path samples and no
        /// <see cref="Frame"/>. Works for burns that steer along C − D·t, as all from <see cref="TransferPlanner"/> do.
        /// </summary>
        /// <param name="targetMu">Gravitational parameter of the body arrived at (m³/s²).</param>
        public static TransferPlan FromText(string text, double targetMu)
        {
            string[] parts = (text ?? string.Empty).Split(' ');
            bool converged;
            bool keepsTime = parts.Length == 36 && parts[35] == "T";
            if ((parts.Length != 35 && !keepsTime) || !bool.TryParse(parts[0], out converged)) return null;

            var n = new double[34];
            for (int i = 0; i < n.Length; i++)
            {
                if (!double.TryParse(parts[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out n[i])
                    || double.IsNaN(n[i]) || double.IsInfinity(n[i])) return null;
            }

            double total = n[3];
            if (!(total > 0.0)) return null;
            Func<int, Vec3> vector = i => new Vec3(n[10 + 3 * i], n[11 + 3 * i], n[12 + 3 * i]);
            Vec3 c = vector(0);
            Vec3 d = vector(1);
            var burn = new NBodyBurn(
                converged, total, d, c, n[2], new[] { 0.0, total }, new Vec3[0], new[] { c, c - total * d }, 0, n[4], n[5]);
            Spiral departure = n[6] > 0.0 ? Spiral.Create(new State(vector(4), vector(5)), n[6], n[7], false) : null;
            Spiral capture = n[8] > 0.0 ? Spiral.Create(new State(vector(6), vector(7)), n[8], n[9], true) : null;
            var end = new State(vector(2), vector(3));
            ITrajectory arrival = capture != null ? (ITrajectory)new FixedState(end) : new Conic(end, targetMu, n[2] + total);
            return new TransferPlan(burn, n[0], n[1], null, arrival, departure, capture, keepsTime);
        }

        /// <summary>Body at the origin of the frame the burn was solved in.</summary>
        public SystemBody Frame { get; }
    }

    /// <summary>
    /// Plans a constant-thrust burn between two orbits anywhere in a star system. Tries departure points
    /// around the ship's orbit and arrival points around the target orbit, and takes the earliest arrival
    /// that stays clear of every body.
    /// </summary>
    /// <remarks>
    /// The frame is centred on the nearest body that both ends orbit, directly or through moons and
    /// planets. Bodies outside it are left out, as KSP does inside a sphere of influence. Within it, the
    /// bodies on the way from each end pull all the time, whereas KSP switches between them.
    /// </remarks>
    public static class TransferPlanner
    {
        /// <summary>
        /// Share of full thrust to plan with. The rest is for corrections after the flip, which may need
        /// to brake harder than planned.
        /// </summary>
        public const double ThrustShare = 0.95;

        private const int Departures = 12;
        private const int Arrivals = 12;

        // Rounds of looking closer around the best arrival point: to 5°, then to less than 1°.
        private const int Refinements = 2;
        private const int CoastChecks = 360;

        // Burns into orbit at the end of a launch: shortest one tried (s), how far ahead or behind to look for
        // the place to join (rad), tries to each side, and rounds.
        private const double InsertShortest = 15.0;
        private const double InsertAhead = 0.4;
        private const int InsertTries = 7;
        private const int InsertRounds = 3;
        private const int TrackingSteps = 100;

        // Miss that a correction may leave, as a share of what the engines can still change.
        private const double MissShare = 1e-6;

        // Miss that a plan may leave (m), and the same as a share of the distance, up to TargetMissShare. Beyond a
        // light-year, doubles hold no more digits than the last one.
        private const double PlanMiss = 10.0;
        private const double PlanMissShare = 1e-9;
        private const double LeastMissShare = 1e-12;

        // Most that a plan may miss by, as a share of the target's size.
        private const double TargetMissShare = 0.01;

        // The search uses the default number of steps. Only the chosen burn is solved with this many.
        private const int FinalSteps = 4000;

        /// <summary>
        /// Burn into a circular orbit around <paramref name="target"/>, in the plane and direction of the
        /// target's own orbit. Null when every path found hits something.
        /// </summary>
        /// <param name="ship">Ship's orbit relative to <paramref name="shipBody"/>.</param>
        /// <param name="shipBody">Body the ship orbits.</param>
        /// <param name="earliestStart">Earliest burn start time (s).</param>
        /// <param name="maxWait">
        /// Longest coast before the burn (s), usually one revolution. 0 starts at <paramref name="earliestStart"/>.
        /// Cut short where the coast would enter the air or the ground.
        /// </param>
        /// <param name="target">Body to orbit. It must have a parent.</param>
        /// <param name="orbitRadius">Radius of the final orbit, from the target's centre (m).</param>
        /// <param name="system">Every body to stay clear of.</param>
        /// <param name="accel">Thrust acceleration (m/s²).</param>
        /// <param name="maxThreads">Most threads to use.</param>
        /// <param name="cancel">Stops the search with an <see cref="OperationCanceledException"/>.</param>
        public static TransferPlan ToOrbit(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody target,
            double orbitRadius,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel = default(CancellationToken))
        {
            if (target.Parent == null) throw new ArgumentException("The target must orbit another body.", nameof(target));
            if (!(orbitRadius > target.KeepOutRadius)) throw new ArgumentOutOfRangeException(nameof(orbitRadius), "The orbit is too low.");

            Vec3 axisX = target.Orbit.PositionAt(earliestStart);
            axisX = axisX / axisX.Length;
            Vec3 normal = Vec3.Cross(axisX, target.Orbit.VelocityAt(earliestStart));
            Vec3 axisY = Vec3.Cross(normal / normal.Length, axisX);
            double rate = Math.Sqrt(target.Mu / orbitRadius) / orbitRadius;
            Func<double, ITrajectory> orbitAt = angle =>
                new CircularOrbit(Vec3.Zero, orbitRadius, rate, angle - rate * earliestStart, axisX, axisY);
            double spacing = 2.0 * Math.PI / Arrivals;
            ITrajectory[] orbits = Enumerable.Range(0, Arrivals).Select(i => orbitAt(spacing * i)).ToArray();

            TransferPlan direct = Search(ship, shipBody, earliestStart, maxWait, target, orbits, null, system, accel, maxThreads, cancel);
            if (direct != null && !direct.IsRough)
            {
                // The points tried are far apart, and on a short trip the way to one of them can be a long
                // detour. Look closer around the best one, with the same start. On a trip longer than one turn
                // of the orbit there is nothing to gain.
                double best = spacing * Array.IndexOf(orbits, direct.Arrival);
                bool shortTrip = direct.Burn.TotalTime < 2.0 * Math.PI / rate;
                for (int round = 0; shortTrip && round < Refinements; round++)
                {
                    spacing /= Arrivals / 2;
                    double[] angles = Enumerable.Range(-Arrivals / 2, Arrivals + 1).Select(i => best + spacing * i).ToArray();
                    ITrajectory[] closer = angles.Select(orbitAt).ToArray();
                    TransferPlan found = Search(ship, shipBody, direct.StartTime, 0.0, target, closer, null, system, accel, maxThreads, cancel);
                    if (found == null || found.IsRough || found.ArrivalTime >= direct.ArrivalTime) break;
                    direct = found;
                    best = angles[Array.IndexOf(closer, found.Arrival)];
                }

                return direct;
            }

            // Too weak to go straight there: spiral out first, spiral in at the end, or both.
            var captures = new Spiral[Arrivals];
            for (int i = 0; i < Arrivals; i++)
            {
                var end = new State(orbits[i].PositionAt(earliestStart), orbits[i].VelocityAt(earliestStart));
                captures[i] = Spiral.Create(end, target.Mu, accel, true);
                if (captures[i] != null) orbits[i] = new FixedState(captures[i].At(0.0));
            }

            TransferPlan staged = Search(ship, shipBody, earliestStart, maxWait, target, orbits, captures, system, accel, maxThreads, cancel);
            bool better = staged != null && (direct == null || !staged.IsRough || staged.Burn.PositionError < direct.Burn.PositionError);
            return better ? staged : direct;
        }

        /// <summary>
        /// Cheapest single burn into a circular orbit around the body the ship is at, with direction and thrust
        /// free. For the end of a launch. Null when the ship is too weak, or would go too low.
        /// </summary>
        /// <param name="ship">Relative to the body's centre at <paramref name="start"/>.</param>
        /// <param name="accel">Most acceleration to use (m/s²).</param>
        public static TransferPlan Insert(State ship, double start, SystemBody body, double orbitRadius, double accel)
        {
            Vec3 normal = Vec3.Cross(body.Orbit.PositionAt(start), body.Orbit.VelocityAt(start));
            normal = normal / normal.Length;
            Vec3 axisX = ship.Position - Vec3.Dot(ship.Position, normal) * normal;
            axisX = axisX / axisX.Length;
            Vec3 axisY = Vec3.Cross(normal, axisX);
            double speed = Math.Sqrt(body.Mu / orbitRadius);
            double rate = speed / orbitRadius;
            double along = Vec3.Dot(ship.Velocity, axisY);
            var gravity = new[] { new GravitySource(AtOrigin.Instance, body.Mu) };
            var keepOut = new[] { new KeepOut(AtOrigin.Instance, body.KeepOutRadius) };

            // Try burn times, and places to join the orbit around where the mean speed leads. Then look closer.
            Func<double, double, TransferPlan> solve = (time, ahead) =>
            {
                double angle = 0.5 * (along + speed) * time / orbitRadius + ahead;
                var orbit = new CircularOrbit(Vec3.Zero, orbitRadius, rate, angle - rate * (start + time), axisX, axisY);
                NBodyBurn burn = GuidedBurnSolver.SolveBraking(ship, start, orbit, gravity, time, fixedTime: true);
                if (burn == null || !burn.Converged) return null;
                double clearance = ArrivalPhaseSearch.Clearance(burn, keepOut);
                if (clearance < 0.0) return null;
                var plan = new TransferPlan(burn, 0.0, clearance, body, orbit, keepsTime: true);
                return Math.Max(plan.AccelAt(start), plan.AccelAt(start + time)) <= accel ? plan : null;
            };

            TransferPlan best = null;
            double bestTime = Math.Sqrt(InsertShortest * Math.PI / rate);
            double timeSpan = Math.Sqrt(Math.PI / rate / InsertShortest);
            double bestAhead = 0.0;
            double aheadSpan = InsertAhead;
            for (int round = 0; round < InsertRounds; round++)
            {
                var tries = new List<Tuple<double, double>>();
                for (int i = -InsertTries; i <= InsertTries; i++)
                {
                    for (int j = -InsertTries; j <= InsertTries; j++)
                    {
                        tries.Add(Tuple.Create(bestTime * Math.Pow(timeSpan, (double)i / InsertTries), bestAhead + aheadSpan * j / InsertTries));
                    }
                }

                TransferPlan[] plans = tries.AsParallel().AsOrdered().WithDegreeOfParallelism(Math.Max(1, Environment.ProcessorCount / 2))
                    .Select(t => solve(t.Item1, t.Item2)).ToArray();
                for (int i = 0; i < plans.Length; i++)
                {
                    if (plans[i] == null || (best != null && plans[i].DeltaV >= best.DeltaV)) continue;
                    best = plans[i];
                    bestTime = tries[i].Item1;
                    bestAhead = tries[i].Item2;
                }

                if (best == null) return null;
                timeSpan = Math.Pow(timeSpan, 1.5 / InsertTries);
                aheadSpan *= 1.5 / InsertTries;
            }

            return best;
        }

        /// <summary>Burn that meets an object on a fixed orbit, matching its position and velocity.</summary>
        /// <param name="targetBody">Body the target orbits.</param>
        /// <param name="targetOrbit">Target's orbit relative to <paramref name="targetBody"/>.</param>
        public static TransferPlan ToRendezvous(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody targetBody,
            ITrajectory targetOrbit,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel = default(CancellationToken))
        {
            return Search(ship, shipBody, earliestStart, maxWait, targetBody, new[] { targetOrbit }, null, system, accel, maxThreads, cancel);
        }

        /// <summary>
        /// Plans again from where the ship is, keeping the arrival point of <paramref name="plan"/>. Before
        /// the flip the burn is as fast as possible. After it, only direction and thrust are adjusted.
        /// Null when that fails or would hit something. The old plan is then still the best guide.
        /// </summary>
        /// <param name="ship">Ship relative to <paramref name="shipBody"/> at <paramref name="time"/>.</param>
        /// <param name="target">Body the arrival path belongs to.</param>
        /// <param name="arrival">Fresh path of a moving target, or that of <paramref name="plan"/>.</param>
        /// <param name="turnTime">Time the ship takes to turn around (s).</param>
        /// <param name="anywhereOnOrbit">
        /// True when <paramref name="arrival"/> is an orbit that may be joined at any point. Far out, the point then
        /// stays in its place beside the target when the arrival time slips. If it went on around the target meanwhile,
        /// each try of the solver would aim at another point, and the way there would in the end go through the target.
        /// </param>
        public static TransferPlan Correct(
            TransferPlan plan,
            State ship,
            SystemBody shipBody,
            double time,
            SystemBody target,
            ITrajectory arrival,
            IReadOnlyList<SystemBody> system,
            double accel,
            double turnTime,
            bool anywhereOnOrbit = false)
        {
            bool blocked;
            double left = plan.BurnEnd - time;
            var end = new State(arrival.PositionAt(plan.BurnEnd), arrival.VelocityAt(plan.BurnEnd));
            double period = 2.0 * Math.PI * end.Position.Length / end.Velocity.Length;
            if (!anywhereOnOrbit || plan.KeepsTime || plan.Capture != null || !(left > period))
            {
                return CorrectTo(plan, ship, shipBody, time, target, arrival, null, system, accel, turnTime, out blocked);
            }

            // The planned point first, then the nearest ones on either side.
            for (int i = 0; i <= Arrivals; i++)
            {
                double phase = plan.BurnEnd + period / (2 * Arrivals) * ((i + 1) / 2) * (i % 2 == 1 ? 1.0 : -1.0);
                TransferPlan corrected = CorrectTo(plan, ship, shipBody, time, target, arrival, phase, system, accel, turnTime, out blocked);
                if (corrected != null || !blocked) return corrected;
            }

            return null;
        }

        /// <param name="phase">When <paramref name="arrival"/> passes the point to arrive at, or null to meet it there on time.</param>
        /// <param name="blocked">True when a body is in the way of the only burn found.</param>
        private static TransferPlan CorrectTo(
            TransferPlan plan, State ship, SystemBody shipBody, double time, SystemBody target, ITrajectory arrival,
            double? phase, IReadOnlyList<SystemBody> system, double accel, double turnTime, out bool blocked)
        {
            blocked = false;
            double elapsed;
            Spiral spiral = plan.SpiralAt(time, out elapsed);
            if (spiral != null && shipBody.Mu != spiral.Mu) return null; // Not yet, or no longer, at the spiral's body.
            if (spiral != null) return Track(plan, spiral, elapsed, ship, time);

            var frame = new PlanningFrame(shipBody, target, system);
            ITrajectory body = frame.TrajectoryOf(shipBody);
            var start = new State(ship.Position + body.PositionAt(time), ship.Velocity + body.VelocityAt(time));
            ITrajectory place = phase.HasValue ? new FixedState(new State(arrival.PositionAt(phase.Value), arrival.VelocityAt(phase.Value))) : arrival;
            var goal = new ChainedTrajectory(frame.TrajectoryOf(target), place);

            bool braking = plan.KeepsTime || !plan.FlipTime.HasValue || time >= plan.FlipTime.Value - 0.5 * turnTime;
            double left = plan.BurnEnd - time;

            // Far out, small misses cost nothing to correct later.
            double velocityTolerance = Math.Max(0.01, MissShare * accel * left);
            double positionTolerance = Math.Max(PlanMiss, MissShare * accel * left * left);

            // But not so large that a path past the target seems to hit it, or the planets near it.
            double most = MostMiss(target, (goal.PositionAt(time) - start.Position).Length);
            positionTolerance = Math.Min(positionTolerance, Math.Max(PlanMiss, most));
            NBodyBurn burn = plan.KeepsTime ? JoinPath(start, time, goal, frame.Gravity, left, positionTolerance, velocityTolerance, accel)
                : braking
                ? GuidedBurnSolver.SolveBraking(start, time, goal, frame.Gravity, left, positionTolerance, velocityTolerance, previous: plan)
                : GuidedBurnSolver.Solve(start, time, goal, frame.Gravity, accel, positionTolerance, velocityTolerance, previous: plan);

            if (burn == null || !burn.Converged) return null;

            double clearance = ArrivalPhaseSearch.Clearance(burn, frame.KeepOuts);
            blocked = !(clearance >= 0.0);
            if (blocked) return null;
            if (phase.HasValue) arrival = new ShiftedTrajectory(arrival, time + burn.TotalTime - phase.Value);
            return new TransferPlan(burn, braking ? 0.0 : accel, clearance, frame.Origin, arrival, null, plan.Capture, plan.KeepsTime);
        }

        /// <summary>Most that a path may miss by without seeming to hit the target when it does not (m).</summary>
        private static double MostMiss(SystemBody target, double distance) =>
            Math.Max(TargetMissShare * target.KeepOutRadius, LeastMissShare * distance);

        /// <summary>
        /// Burn that joins a path on time if the engines can, or else gets just its velocity as soon as they
        /// can. After a gap in the thrust, as for staging, the ship is a few hundred metres off the path. Making
        /// up for that at once takes far more thrust than correcting it later.
        /// </summary>
        private static NBodyBurn JoinPath(
            State start, double time, ITrajectory goal, IReadOnlyList<GravitySource> gravity, double left,
            double positionTolerance, double velocityTolerance, double accel)
        {
            NBodyBurn burn = GuidedBurnSolver.SolveBraking(start, time, goal, gravity, left, positionTolerance, velocityTolerance, fixedTime: true);
            bool possible = burn != null && burn.Converged
                && Math.Max(burn.C.Length, (burn.C - burn.TotalTime * burn.D).Length) <= accel;
            return possible ? burn : GuidedBurnSolver.SolveVelocity(start, time, goal, gravity, left, accel) ?? burn;
        }

        /// <summary>Steers back to a spiral, aiming at the point on it a little way ahead.</summary>
        private static TransferPlan Track(TransferPlan plan, Spiral spiral, double elapsed, State ship, double time)
        {
            double ahead = Math.Min(spiral.LookAhead(elapsed), spiral.Duration - elapsed);
            if (!(ahead > 0.0)) return null;
            var gravity = new[] { new GravitySource(AtOrigin.Instance, spiral.Mu) };
            NBodyBurn burn = GuidedBurnSolver.SolveBraking(
                ship, time, new FixedState(spiral.At(elapsed + ahead)), gravity, ahead, steps: TrackingSteps, fixedTime: true);
            return burn != null && burn.Converged ? plan.WithTracking(burn) : null;
        }

        private static TransferPlan Search(
            ITrajectory ship,
            SystemBody shipBody,
            double earliestStart,
            double maxWait,
            SystemBody targetBody,
            ITrajectory[] targetOrbits,
            Spiral[] captures,
            IReadOnlyList<SystemBody> system,
            double accel,
            int maxThreads,
            CancellationToken cancel)
        {
            var frame = new PlanningFrame(shipBody, targetBody, system);
            ITrajectory home = frame.TrajectoryOf(shipBody);
            maxWait = SafeWait(ship, earliestStart, maxWait, shipBody.KeepOutRadius);
            int departures = maxWait > 0.0 ? Departures : 1;
            var plans = new TransferPlan[departures * targetOrbits.Length];
            var options = new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, maxThreads), CancellationToken = cancel };
            var spirals = new Spiral[departures];
            for (int i = 0; captures != null && i < departures; i++)
            {
                double leave = earliestStart + maxWait * i / departures;
                spirals[i] = Spiral.Create(new State(ship.PositionAt(leave), ship.VelocityAt(leave)), shipBody.Mu, accel, false);
            }

            Func<int, int, TransferPlan> solve = (i, steps) =>
            {
                double startTime = earliestStart + maxWait * (i / targetOrbits.Length) / departures;
                Spiral departure = spirals[i / targetOrbits.Length];
                Spiral capture = captures != null ? captures[i % targetOrbits.Length] : null;
                if (departure != null && departure.LowestRadius < shipBody.KeepOutRadius) return null;
                if (capture != null && capture.LowestRadius < targetBody.KeepOutRadius) return null;
                State from = departure != null ? departure.At(departure.Duration) : new State(ship.PositionAt(startTime), ship.VelocityAt(startTime));
                if (departure != null) startTime += departure.Duration;
                var target = new ChainedTrajectory(frame.TrajectoryOf(targetBody), targetOrbits[i % targetOrbits.Length]);
                var start = new State(from.Position + home.PositionAt(startTime), from.Velocity + home.VelocityAt(startTime));
                double distance = (target.PositionAt(startTime) - start.Position).Length;
                double tolerance = Math.Min(PlanMissShare * distance, MostMiss(targetBody, distance));
                tolerance = Math.Max(PlanMiss, tolerance);
                NBodyBurn burn = GuidedBurnSolver.Solve(start, startTime, target, frame.Gravity, accel, tolerance, steps: steps);
                if (burn.PositionSamples.Length == 0) return null;

                double clearance = ArrivalPhaseSearch.Clearance(burn, frame.KeepOuts);
                return clearance >= 0.0 ? new TransferPlan(burn, accel, clearance, frame.Origin, targetOrbits[i % targetOrbits.Length],
                    departure, capture) : null;
            };
            Parallel.For(0, plans.Length, options, i => plans[i] = solve(i, GuidedBurnSolver.DefaultSteps));

            // Exact plans first, by arrival. With none, the rough one that misses by least.
            int[] ranked = Enumerable.Range(0, plans.Length)
                .Where(i => plans[i] != null)
                .OrderBy(i => plans[i].IsRough)
                .ThenBy(i => plans[i].IsRough ? plans[i].Burn.PositionError : plans[i].ArrivalTime)
                .ToArray();
            if (ranked.Length == 0) return null;

            TransferPlan best = plans[ranked[0]];
            if (best.IsRough) return best;

            TransferPlan final = solve(ranked[0], FinalSteps);
            return final != null && !final.IsRough ? final : best;
        }

        /// <summary>How much of the coast stays above the keep-out radius, checked at even intervals (s).</summary>
        private static double SafeWait(ITrajectory ship, double start, double maxWait, double keepOutRadius)
        {
            for (int i = 1; i <= CoastChecks; i++)
            {
                if (ship.PositionAt(start + maxWait * i / CoastChecks).Length < keepOutRadius)
                {
                    return maxWait * (i - 1) / CoastChecks;
                }
            }

            return maxWait;
        }

        /// <summary>Bodies that matter for a transfer, placed relative to the nearest common parent.</summary>
        private sealed class PlanningFrame
        {
            // One path for each body on the way, so that the solver can tell which ones hang together.
            private readonly Dictionary<SystemBody, ITrajectory> _paths = new Dictionary<SystemBody, ITrajectory>();

            public PlanningFrame(SystemBody from, SystemBody to, IReadOnlyList<SystemBody> system)
            {
                List<SystemBody> fromChain = Chain(from);
                List<SystemBody> toChain = Chain(to);
                Origin = fromChain.FirstOrDefault(toChain.Contains);
                if (Origin == null) throw new ArgumentException("The two bodies are not in the same system.");

                List<SystemBody> onTheWay = fromChain.TakeWhile(b => b != Origin)
                    .Concat(toChain.TakeWhile(b => b != Origin))
                    .Concat(new[] { Origin })
                    .ToList();
                foreach (SystemBody body in onTheWay.AsEnumerable().Reverse()) _paths[body] = PathOf(body);
                Gravity = onTheWay.Select(b => new GravitySource(TrajectoryOf(b), b.Mu, b.KeepOutRadius)).ToList();
                KeepOuts = onTheWay
                    .Union(system.Where(b => b.Parent != null && onTheWay.Contains(b.Parent)))
                    .Select(b => new KeepOut(TrajectoryOf(b), b.KeepOutRadius))
                    .ToList();
            }

            public SystemBody Origin { get; }

            public IReadOnlyList<GravitySource> Gravity { get; }

            public IReadOnlyList<KeepOut> KeepOuts { get; }

            public ITrajectory TrajectoryOf(SystemBody body)
            {
                ITrajectory path;
                return _paths.TryGetValue(body, out path) ? path : PathOf(body);
            }

            private ITrajectory PathOf(SystemBody body)
            {
                if (body == Origin) return AtOrigin.Instance;
                return body.Parent == Origin ? body.Orbit : new ChainedTrajectory(TrajectoryOf(body.Parent), body.Orbit);
            }

            private static List<SystemBody> Chain(SystemBody body)
            {
                var chain = new List<SystemBody>();
                for (SystemBody b = body; b != null; b = b.Parent) chain.Add(b);
                return chain;
            }
        }

        internal sealed class AtOrigin : ITrajectory
        {
            public static readonly AtOrigin Instance = new AtOrigin();

            public Vec3 PositionAt(double time) => Vec3.Zero;

            public Vec3 VelocityAt(double time) => Vec3.Zero;
        }
    }

    /// <summary>A path flown later by a given time (s).</summary>
    internal sealed class ShiftedTrajectory : ITrajectory
    {
        private readonly ITrajectory _path;
        private readonly double _later;

        public ShiftedTrajectory(ITrajectory path, double later)
        {
            // Not one around another: each correction may add a shift.
            var shifted = path as ShiftedTrajectory;
            _path = shifted != null ? shifted._path : path;
            _later = later + (shifted != null ? shifted._later : 0.0);
        }

        public Vec3 PositionAt(double time) => _path.PositionAt(time - _later);

        public Vec3 VelocityAt(double time) => _path.VelocityAt(time - _later);
    }

    /// <summary>The same position and velocity at any time.</summary>
    internal sealed class FixedState : ITrajectory
    {
        private readonly State _state;

        public FixedState(State state)
        {
            _state = state;
        }

        public Vec3 PositionAt(double time) => _state.Position;

        public Vec3 VelocityAt(double time) => _state.Velocity;
    }
}
