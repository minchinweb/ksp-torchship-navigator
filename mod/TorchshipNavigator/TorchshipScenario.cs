namespace TorchshipNavigator
{
    /// <summary>Keeps the planner's settings and plan in the save file.</summary>
    [KSPScenario(ScenarioCreationOptions.AddToAllGames, GameScenes.FLIGHT)]
    public sealed class TorchshipScenario : ScenarioModule
    {
        private ConfigNode _loaded;

        public static TorchshipScenario Instance { get; private set; }

        /// <summary>The window to save. Set by the addon.</summary>
        public PlannerWindow Window { get; set; }

        public override void OnAwake()
        {
            Instance = this;
        }

        public override void OnLoad(ConfigNode node)
        {
            _loaded = node.CreateCopy();
        }

        public override void OnSave(ConfigNode node)
        {
            if (Window != null)
            {
                Window.Save(node);
            }
            else if (_loaded != null)
            {
                // Saved before the window took it over: pass on what was loaded.
                foreach (ConfigNode child in _loaded.GetNodes(PlannerWindow.NodeName)) node.AddNode(child.CreateCopy());
            }
        }

        /// <summary>What was in the save file, or null.</summary>
        public ConfigNode Loaded => _loaded;

        private void OnDestroy()
        {
            if (Instance == this) Instance = null;
        }
    }
}
