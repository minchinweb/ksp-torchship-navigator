using System;
using System.Collections.Generic;
using BrachistochroneSolver;

namespace BrachistochroneNavigator
{
    /// <summary>Writes a trip with coasts to a save file, and reads it.</summary>
    public static class TripStore
    {
        public const string NodeName = "TRIP";

        public static void Save(ConfigNode parent, CoastTrip trip, bool started)
        {
            ConfigNode node = parent.AddNode(NodeName);
            node.AddValue("body", trip.Goal.Body.Name);
            node.AddValue("radius", trip.Goal.Radius.ToString("R"));
            node.AddValue("time", trip.Goal.Time.ToString("R"));
            node.AddValue("normal", Write(trip.Goal.Normal));
            node.AddValue("place", Write(trip.Goal.Place));
            node.AddValue("started", started);
            foreach (CoastLeg leg in trip.Legs)
            {
                ConfigNode part = node.AddNode("LEG");
                part.AddValue("name", leg.Name);
                part.AddValue("body", leg.Body.Name);
                part.AddValue("plan", leg.Plan.ToText());
            }
        }

        /// <summary>Null when there is none, or it is damaged.</summary>
        public static CoastTrip Load(ConfigNode parent, SystemSnapshot system, out bool started)
        {
            started = false;
            ConfigNode node = parent.GetNode(NodeName);
            if (node == null) return null;

            node.TryGetValue("started", ref started);
            SystemBody body = system.Named(node.GetValue("body"));
            double radius = 0.0;
            double time = 0.0;
            if (body == null || !node.TryGetValue("radius", ref radius) || !node.TryGetValue("time", ref time)) return null;

            var legs = new List<CoastLeg>();
            foreach (ConfigNode part in node.GetNodes("LEG"))
            {
                SystemBody around = system.Named(part.GetValue("body"));
                TransferPlan plan = around != null ? TransferPlan.FromText(part.GetValue("plan"), around.Mu) : null;
                if (plan == null) return null;
                legs.Add(new CoastLeg(part.GetValue("name"), around, plan));
            }

            var goal = new CoastGoal(body, radius, Read(node.GetValue("normal")), time, Read(node.GetValue("place")));
            return legs.Count > 0 ? new CoastTrip(goal, legs.ToArray()) : null;
        }

        private static string Write(Vec3 v) => v.X.ToString("R") + "," + v.Y.ToString("R") + "," + v.Z.ToString("R");

        private static Vec3 Read(string text)
        {
            string[] parts = (text ?? string.Empty).Split(',');
            return parts.Length == 3 ? new Vec3(double.Parse(parts[0]), double.Parse(parts[1]), double.Parse(parts[2])) : Vec3.Zero;
        }
    }
}
