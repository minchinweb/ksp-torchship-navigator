using System;
using System.Collections;
using System.Linq;
using System.Reflection;

namespace BrachistochroneNavigator
{
    /// <summary>An alarm clock that can hold one flip alarm per ship.</summary>
    public interface IFlipAlarmClock
    {
        string Name { get; }

        /// <summary>False when the clock is not installed or not running.</summary>
        bool Available { get; }

        /// <summary>When this ship's flip alarm goes off (UT), or null without one.</summary>
        double? AlarmTime(Vessel vessel);

        void Add(Vessel vessel, double alarmTime, double flipTime);

        void Remove(Vessel vessel);
    }

    /// <summary>Keeps a ship's flip alarm in step with its plan. Alarms are found by title and ship.</summary>
    public static class FlipAlarms
    {
        public const string Title = "Brachistochrone flip";

        // Smaller changes than this are not worth moving an alarm for (s).
        private const double Tolerance = 1.0;

        /// <param name="flipTime">Time of the flip (UT), or null when none is left.</param>
        /// <param name="lead">How long before the flip to go off (s).</param>
        /// <param name="create">False only moves an alarm, so that one the user deleted stays deleted.</param>
        public static void Update(IFlipAlarmClock clock, Vessel vessel, double? flipTime, double lead, bool create)
        {
            if (!clock.Available) return;

            double now = Planetarium.GetUniversalTime();
            double? old = clock.AlarmTime(vessel);

            // One that has gone off belongs to the clock, which may still be showing it.
            if (old.HasValue && old.Value <= now && !create) return;

            double? wanted = flipTime - lead;
            if (wanted <= now) wanted = null;
            if (old.HasValue && wanted.HasValue && Math.Abs(old.Value - wanted.Value) < Tolerance) return;

            if (old.HasValue) clock.Remove(vessel);
            if (wanted.HasValue && (create || old.HasValue)) clock.Add(vessel, wanted.Value, flipTime.Value);
        }
    }

    /// <summary>The alarm clock built into KSP 1.12.</summary>
    public sealed class StockAlarmClock : IFlipAlarmClock
    {
        public string Name => "Stock alarm clock";

        public bool Available => AlarmClockScenario.Instance != null;

        public double? AlarmTime(Vessel vessel)
        {
            AlarmTypeBase alarm = Find(vessel);
            return alarm != null ? alarm.ut : (double?)null;
        }

        public void Add(Vessel vessel, double alarmTime, double flipTime)
        {
            AlarmClockScenario.AddAlarm(new AlarmTypeRaw
            {
                title = FlipAlarms.Title,
                description = "Turn the ship around soon and keep the engines burning.",
                ut = alarmTime,
                eventOffset = flipTime - alarmTime,
                vesselId = vessel.persistentId,
                vesselName = vessel.GetDisplayName(),
                actions = new AlarmActions(AlarmActions.WarpEnum.KillWarp, AlarmActions.MessageEnum.Yes, true, true)
            });
        }

        public void Remove(Vessel vessel)
        {
            AlarmTypeBase alarm = Find(vessel);
            if (alarm != null) AlarmClockScenario.DeleteAlarm(alarm);
        }

        private static AlarmTypeBase Find(Vessel vessel) =>
            AlarmClockScenario.Instance.alarms.Values.FirstOrDefault(
                alarm => alarm.title == FlipAlarms.Title && alarm.vesselId == vessel.persistentId);
    }

    /// <summary>
    /// The Kerbal Alarm Clock mod, version 3. Reached by reflection, so that it does not have to be installed.
    /// </summary>
    public sealed class KerbalAlarmClock : IFlipAlarmClock
    {
        private const int RawAlarm = 0;

        private readonly Type _clock = FindType("KerbalAlarmClock.KerbalAlarmClock");
        private readonly Type _alarm = FindType("KerbalAlarmClock.KACAlarm");

        public string Name => "Kerbal Alarm Clock";

        public bool Installed => _clock != null && _alarm != null;

        public bool Available => Installed && Static("APIReady") is bool ready && ready && Static("APIInstance") != null;

        public double? AlarmTime(Vessel vessel)
        {
            object alarm = Find(vessel);
            return alarm != null ? (double)_alarm.GetProperty("AlarmTimeUT").GetValue(alarm, null) : (double?)null;
        }

        public void Add(Vessel vessel, double alarmTime, double flipTime)
        {
            // By default it stops time warp and shows a message.
            object id = Call("CreateAlarm", RawAlarm, FlipAlarms.Title, alarmTime);
            object alarm = Alarms().Cast<object>().First(a => Equals(Field(a, "ID"), id));
            _alarm.GetField("VesselID").SetValue(alarm, vessel.id.ToString());
            _alarm.GetField("Notes").SetValue(alarm, "Turn the ship around soon and keep the engines burning.");
            _alarm.GetField("AlarmMarginSecs").SetValue(alarm, flipTime - alarmTime);
        }

        public void Remove(Vessel vessel)
        {
            object alarm = Find(vessel);
            if (alarm != null) Call("DeleteAlarm", Field(alarm, "ID"));
        }

        private object Find(Vessel vessel)
        {
            string ship = vessel.id.ToString();
            return Alarms().Cast<object>().FirstOrDefault(
                alarm => Equals(Field(alarm, "Name"), FlipAlarms.Title) && Equals(Field(alarm, "VesselID"), ship));
        }

        private IEnumerable Alarms() => (IEnumerable)Static("alarms");

        private object Field(object alarm, string name) => _alarm.GetField(name).GetValue(alarm);

        private object Static(string name)
        {
            FieldInfo field = _clock.GetField(name, BindingFlags.Public | BindingFlags.Static);
            return field != null ? field.GetValue(null) : null;
        }

        private object Call(string name, params object[] arguments)
        {
            MethodInfo method = _clock.GetMethod(name, BindingFlags.Public | BindingFlags.Instance);
            if (name == "CreateAlarm") arguments[0] = Enum.ToObject(method.GetParameters()[0].ParameterType, arguments[0]);
            return method.Invoke(Static("APIInstance"), arguments);
        }

        private static Type FindType(string name) =>
            AssemblyLoader.loadedAssemblies.Select(a => a.assembly.GetType(name)).FirstOrDefault(type => type != null);
    }
}
