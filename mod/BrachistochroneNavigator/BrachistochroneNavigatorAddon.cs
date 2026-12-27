using UnityEngine;

namespace BrachistochroneNavigator
{
    /// <summary>
    /// Scaffold addon. Loads in flight scenes and logs once, so the build and deployment can be checked
    /// before any planner UI exists. Real behaviour is added in milestone 5.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class BrachistochroneNavigatorAddon : MonoBehaviour
    {
        private void Start()
        {
            Debug.Log("[BrachistochroneNavigator] loaded (scaffold)");
        }
    }
}
