using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using BepInEx;
using BepInEx.Configuration;
using BepInEx.Logging;
using HarmonyLib;
using KKAPI.Chara;
using UnityEngine;

namespace SkirtGuard
{
    [BepInPlugin(Guid, "KK SkirtGuard", Version)]
    [BepInDependency("marco.kkapi")]
    [BepInProcess("Koikatu.exe")]
    [BepInProcess("CharaStudio.exe")]
    [DefaultExecutionOrder(30000)]
    public sealed class Plugin : BaseUnityPlugin
    {
        public const string Guid = "hkk.koikatsu.skirtguard";
        public const string Version = "0.6.0";
        public static Plugin Instance;
        internal static ManualLogSource Log;
        internal static ConfigEntry<bool> EnabledSetting, ShowColliders;
        internal static ConfigEntry<float> MarginSetting, StrengthSetting;
        ConfigEntry<KeyboardShortcut> hotkey;
        Harmony harmony;
        ControlPanel panel;
        public double LastMilliseconds, AverageMilliseconds;
        readonly Stopwatch timer = new Stopwatch();

        void Awake()
        {
            Instance = this; Log = Logger;
            EnabledSetting = Config.Bind("Protection", "Enabled", true, "Enable skirt collision protection.");
            MarginSetting = Config.Bind("Protection", "Collision margin", 0.004f, new ConfigDescription("Extra distance from the body in world units.", new AcceptableValueRange<float>(0, 0.05f)));
            StrengthSetting = Config.Bind("Protection", "Shape strength", 1f, new ConfigDescription("Strength of the links between skirt bones. Body collision remains active.", new AcceptableValueRange<float>(0.1f, 1f)));
            ShowColliders = Config.Bind("Display", "Show colliders", false, "Draw the collision proxies for the selected character.");
            hotkey = Config.Bind("Display", "Panel shortcut", new KeyboardShortcut(KeyCode.P, KeyCode.LeftControl), "Open skirt controls.");
            Tuning.Bind(Config);
            Tuning.Refresh(); Coordinator.UsePort = Tuning.Active.UsePort;
            harmony = new Harmony(Guid);
            Patch(typeof(DynamicBone)); Patch(typeof(DynamicBone_Ver01));
            CharacterApi.RegisterExtraBehaviour<GuardController>(Guid);
            panel = new ControlPanel();
            EnabledSetting.SettingChanged += OnEnableChanged;
            Logger.LogInfo("SkirtGuard " + Version + " loaded. Ctrl+P opens skirt controls.");
        }
        void Patch(Type type)
        {
            harmony.Patch(AccessTools.Method(type, "LateUpdate"), new HarmonyMethod(typeof(Coordinator), "BeforeLate"));
            harmony.Patch(AccessTools.Method(type, "ApplyParticlesToTransforms"), new HarmonyMethod(typeof(Coordinator), "BeforeApply"));
            harmony.Patch(AccessTools.Method(type, "SetupParticles"), null, new HarmonyMethod(typeof(Coordinator), "AfterSetup"));
            harmony.Patch(AccessTools.Method(type, "UpdateParticles1"), null, new HarmonyMethod(typeof(Coordinator), "AfterIntegration"));
        }
        void OnEnableChanged(object sender, EventArgs args)
        { foreach (GuardController c in Coordinator.Controllers) if (c != null) { c.Release(); c.Dirty = true; } }
        void Update() { if (hotkey.Value.IsDown()) panel.Visible = !panel.Visible; }
        void LateUpdate()
        {
            Tuning.Refresh();
            timer.Reset(); timer.Start();
            for (int i = Coordinator.Controllers.Count - 1; i >= 0; i--)
            {
                GuardController controller = Coordinator.Controllers[i];
                if (controller == null) { Coordinator.Controllers.RemoveAt(i); continue; }
                try { controller.Tick(); }
                catch (Exception e)
                {
                    controller.Release(); controller.Profile.Enabled = false;
                    Logger.LogError("Protection stopped for " + controller.DisplayName + ": " + e);
                }
            }
            timer.Stop(); LastMilliseconds = timer.Elapsed.TotalMilliseconds;
            AverageMilliseconds += (LastMilliseconds - AverageMilliseconds) * 0.02;
        }
        void OnGUI() { if (panel != null) panel.Draw(); }
        void OnRenderObject() { if (panel != null && ShowColliders.Value) panel.DrawColliders(); }
        void OnDestroy()
        {
            if (EnabledSetting != null) EnabledSetting.SettingChanged -= OnEnableChanged;
            foreach (GuardController c in Coordinator.Controllers.ToArray()) if (c != null) { c.Release(); UnityEngine.Object.Destroy(c); }
            Coordinator.Controllers.Clear(); Coordinator.Managed.Clear(); Coordinator.Aliases.Clear();
            if (harmony != null) harmony.UnpatchSelf();
            // KKAPI has no public unregister method. Remove only our own registration on unload.
            FieldInfo registrationsField = typeof(CharacterApi).GetField("_registeredHandlers", BindingFlags.Static | BindingFlags.NonPublic);
            if (registrationsField != null)
            {
                System.Collections.IDictionary registrations = registrationsField.GetValue(null) as System.Collections.IDictionary;
                if (registrations != null)
                {
                    List<object> remove = new List<object>();
                    foreach (System.Collections.DictionaryEntry entry in registrations)
                    {
                        CharacterApi.ControllerRegistration registration = entry.Value as CharacterApi.ControllerRegistration;
                        if (registration != null && registration.ControllerType == typeof(GuardController)) remove.Add(entry.Key);
                    }
                    foreach (object key in remove) registrations.Remove(key);
                }
            }
            if (panel != null) panel.Dispose();
            if (Instance == this) Instance = null;
        }
        public static void LoadForDevelopment()
        {
            if (Instance != null) return;
            GameObject host = new GameObject("KK SkirtGuard"); UnityEngine.Object.DontDestroyOnLoad(host); host.AddComponent<Plugin>();
            CharacterApi.ControllerRegistration registration = CharacterApi.GetRegisteredBehaviour(typeof(GuardController));
            MethodInfo create = typeof(CharacterApi.ControllerRegistration).GetMethod("CreateInstance", BindingFlags.NonPublic | BindingFlags.Instance);
            foreach (ChaControl cc in UnityEngine.Object.FindObjectsOfType(typeof(ChaControl)))
                if (cc.GetComponent<GuardController>() == null) create.Invoke(registration, new object[] { cc });
        }
        public static string Diagnostics()
        {
            System.Text.StringBuilder text = new System.Text.StringBuilder();
            text.AppendLine("loaded=" + (Instance != null));
            if (Instance != null) text.AppendLine("average_ms=" + Instance.AverageMilliseconds.ToString("F4", System.Globalization.CultureInfo.InvariantCulture));
            foreach (GuardController c in Coordinator.Controllers)
            {
                if (c == null) continue;
                text.AppendLine(c.DisplayName + " garments=" + c.GarmentCount + " chains=" + c.ChainCount + " enabled=" + c.ProtectionEnabled);
                foreach (Garment g in c.Garments)
                {
                    float deviation = 0; foreach (BoneAdapter b in g.Bones) deviation = Math.Max(deviation, b.PortDeviation);
                    text.AppendLine("  " + g.Label + " nodes=" + g.Solver.Nodes.Length + " panels=" + g.Solver.Panels.Length + " colliders=" + g.Colliders.Count + " surface=" + g.SurfaceSampled + "/" + g.SurfaceSelected + " contacts=" + g.Solver.Contacts + " recoveries=" + g.Solver.Recoveries + "/" + g.Recoveries + " port=" + (Coordinator.UsePort ? "live" : Coordinator.ShadowPort ? "shadow" : "off") + " port_deviation_mm=" + (deviation * 1000).ToString("F3", System.Globalization.CultureInfo.InvariantCulture)
                        + " ms lay=" + g.LayMs.ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + " port=" + g.PortMs.ToString("F3", System.Globalization.CultureInfo.InvariantCulture)
                        + " solve=" + g.SolveMs.ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + " surface=" + g.SurfaceSampleMs.ToString("F3", System.Globalization.CultureInfo.InvariantCulture));
                }
                if (c.Cloth != null) text.AppendLine((c.Cloth == null ? "" : "  cloth=" + c.Cloth.Ms.ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + " under=" + c.Cloth.Under + " deepest_mm=" + (c.Cloth.Deepest * 1000).ToString("F1", System.Globalization.CultureInfo.InvariantCulture)));
                foreach(Candidate candidate in c.Candidates)
                    text.AppendLine("  " + (candidate.Automatic ? "auto " : "skip ") + candidate.Name + " length=" + candidate.DetectedLength.ToString("F3",System.Globalization.CultureInfo.InvariantCulture) + " vertices=" + candidate.OwnedVertices + "/" + candidate.TotalVertices + " closed=" + candidate.DetectedClosed + " (" + candidate.Reason + ")");
            }
            return text.ToString();
        }
    }
    internal static class Coordinator
    {
        public static readonly List<GuardController> Controllers = new List<GuardController>();
        public static readonly Dictionary<Behaviour, GuardController> Managed = new Dictionary<Behaviour, GuardController>();
        public static readonly Dictionary<Behaviour, GuardController> Aliases = new Dictionary<Behaviour, GuardController>();
        public static bool Invoking, SuppressWrite;
        // UsePort: the ported integrator drives protected skirts and native
        // never steps them. ShadowPort: native steps, the port runs beside it
        // on the same input and Diagnostics reports how far the two differ.
        public static bool UsePort = true, ShadowPort = false;
        public static BoneAdapter CurrentBone;
        public static void AfterIntegration(Behaviour __instance)
        { if (CurrentBone != null && CurrentBone.Component == __instance) CurrentBone.MarkIntegrated(); }
        public static bool BeforeLate(Behaviour __instance)
        {
            if (Invoking) return true;
            GuardController controller;
            if (!Managed.TryGetValue(__instance, out controller) && !Aliases.TryGetValue(__instance, out controller)) return true;
            return controller == null || !controller.ProtectionEnabled || Time.deltaTime <= 0;
        }
        public static bool BeforeApply(Behaviour __instance) { return !SuppressWrite || !Managed.ContainsKey(__instance); }
        public static void AfterSetup(Behaviour __instance)
        { foreach (GuardController c in Controllers) if (c != null) c.Dirty = true; }
    }
}
