using System.Collections.Generic;
using System.IO;
using System.Reflection;
using KSP.UI;
using KSPAssets.KSPedia;
using UnityEngine;
using UnityEngine.UI;

namespace TorchshipNavigator
{
    /// <summary>
    /// Adds a chapter to KSPedia. KSP reads its own pages from Unity asset bundles, which only the Unity editor can make.
    /// These pages are pictures instead, handed to KSPedia as slides that it has already loaded.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.EveryScene, false)]
    public class KSPediaPages : MonoBehaviour
    {
        /// <summary>Start of each page's name. Its picture has the rest of the name.</summary>
        public const string Prefix = "TorchshipNavigator_";

        private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
        private const string Chapter = "TorchshipNavigator";

        // In a folder that KSP does not load at the start, so that the pictures take no memory until they are read.
        private const string Folder = "GameData/TorchshipNavigator/PluginData/KSPedia/";

        // The size of KSP's own pages.
        private static readonly Vector2 PageSize = new Vector2(1024f, 768f);

        private static readonly KeyValuePair<string, string>[] Pages =
        {
            new KeyValuePair<string, string>("Intro", "Torchship Navigator"),
            new KeyValuePair<string, string>("FirstTrip", "Your first trip"),
            new KeyValuePair<string, string>("Landing", "Landing and meeting ships"),
            new KeyValuePair<string, string>("Tips", "Good to know"),
        };

        private KSPedia _pedia;
        private KSPediaDatabase _database;
        private Dictionary<string, GameObject> _slides;
        private string _shown;
        private bool _failed;

        private void Update()
        {
            if (_failed) return;
            try
            {
                if (_pedia == null)
                {
                    var found = KSPediaController.Instance as KSPedia;
                    var database = found != null ? Get<KSPediaDatabase>(found, "db") : null;

                    // KSPedia fills its contents list in the same frame as the database.
                    if (database == null || database.categories.Count == 0) return;
                    _pedia = found;
                    _database = database;
                    _slides = Get<Dictionary<string, GameObject>>(found, "loadedSlides");
                    _shown = null;
                    if (database.GetScreen(Prefix + Pages[0].Key) == null) AddChapter();
                }

                string shown = Get<string>(_pedia, "currentActiveSlideName");
                if (shown == _shown) return;
                _shown = shown;
                Show(shown);
            }
            catch (System.Exception problem)
            {
                // KSPedia works without these pages.
                _failed = true;
                Debug.LogException(problem);
            }
        }

        private void AddChapter()
        {
            var category = new KSPediaDatabase.Category
            {
                name = Chapter,
                title = Pages[0].Value,
                titleScreen = Prefix + Pages[0].Key,
                screens = new List<string>(),
                subcategories = new List<KSPediaDatabase.Category>(),
            };
            _database.categories.Add(category);
            UITreeView.Item chapter = (UITreeView.Item)Call("InstantiateCategoryItem", null, category);
            foreach (KeyValuePair<string, string> page in Pages)
            {
                var screen = new KSPediaDatabase.Screen
                {
                    name = Prefix + page.Key,
                    title = page.Value,
                    text = new List<KSPediaDatabase.ScreenText>(),
                    tooltips = new List<KSPediaDatabase.ScreenText>(),
                };
                _database.screens.Add(screen);
                category.screens.Add(screen.name);
                _slides[screen.name] = MakeSlide(screen.name);

                // As in KSP's own chapters, the title page is the chapter itself.
                if (screen.name != category.titleScreen) Call("InstantiateScreenItem", chapter, screen);
            }

            _pedia.treeViewController.Refresh();
        }

        private GameObject MakeSlide(string name)
        {
            var slide = new GameObject(name, typeof(RectTransform), typeof(CanvasRenderer), typeof(RawImage));
            slide.SetActive(false);
            var place = (RectTransform)slide.transform;
            place.SetParent(_pedia.contentPanel, false);
            place.anchorMin = place.anchorMax = new Vector2(0f, 1f);
            place.sizeDelta = PageSize;
            return slide;
        }

        /// <summary>Does what KSPedia leaves out for a slide that is already loaded: its size, title and buttons.</summary>
        private void Show(string name)
        {
            KSPediaDatabase.Screen screen = string.IsNullOrEmpty(name) ? null : _database.GetScreen(name);
            GameObject slide;
            if (screen == null || !_slides.TryGetValue(name, out slide) || slide == null) return;
            if (name.StartsWith(Prefix))
            {
                var picture = slide.GetComponent<RawImage>();
                if (picture.texture == null)
                {
                    var texture = new Texture2D(2, 2, TextureFormat.RGB24, false);
                    texture.LoadImage(File.ReadAllBytes(KSPUtil.ApplicationRootPath + Folder + name.Substring(Prefix.Length) + ".png"), true);
                    picture.texture = texture;
                }
            }

            Call("SetupScale", slide, true);
            Call("OnShowScreen", screen);
        }

        private void OnDestroy()
        {
            if (_slides == null) return;
            foreach (KeyValuePair<string, GameObject> slide in _slides)
            {
                if (slide.Key.StartsWith(Prefix) && slide.Value != null) Destroy(slide.Value.GetComponent<RawImage>().texture);
            }
        }

        private object Call(string method, params object[] arguments) => typeof(KSPedia).GetMethod(method, Hidden).Invoke(_pedia, arguments);

        private static T Get<T>(KSPedia pedia, string field) => (T)typeof(KSPediaController).GetField(field, Hidden).GetValue(pedia);
    }
}
