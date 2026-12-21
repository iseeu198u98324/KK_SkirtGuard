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
#if KKS
    [BepInPlugin(Guid, "KKS SkirtGuard", Version)]
    [BepInDependency("marco.kkapi")]
    [BepInProcess("KoikatsuSunshine.exe")]
    [BepInProcess("KoikatsuSunshine_VR.exe")]
    [BepInProcess("CharaStudio.exe")]
#else
    [BepInPlugin(Guid, "KK SkirtGuard", Version)]
    [BepInDependency("marco.kkapi")]
    [BepInProcess("Koikatu.exe")]
    [BepInProcess("CharaStudio.exe")]
#endif
    [DefaultExecutionOrder(30000)]
    public sealed class Plugin : BaseUnityPlugin
    {
        public const string Guid = "hkk.koikatsu.skirtguard";
        public const string Version = "0.7.3";
        public static Plugin Instance;
        internal static ManualLogSource Log;
        internal static ConfigEntry<bool> EnabledSetting, ShowColliders;
        internal static ConfigEntry<float> MarginSetting, StrengthSetting;
        ConfigEntry<KeyboardShortcut> hotkey;
        Harmony harmony;
        ControlPanel panel;
        WorkPool pool;
        readonly List<Garment> frameGarments = new List<Garment>();
        readonly List<GuardController> frameBodyControllers = new List<GuardController>();
        readonly List<GuardController> frameClothControllers = new List<GuardController>();
        readonly List<ClothPass> frameClothPasses = new List<ClothPass>();
        IntPtr[] phase2GarmentHandles = new IntPtr[16];
        IntPtr[] phase2BodyHandles = new IntPtr[16];
        Action<int> computePhase2Action;
        int phase2GarmentCount;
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
            // Cap worker threads at physical P-core count (max 8 total = 7 workers) to avoid E-core stragglers
            // and contention with Unity's render/worker threads.
            bool nativeOk = NativeAccel.TryInit(-1, 24000);
            int workers = nativeOk
                ? Math.Min(Math.Max(NativeAccel.ThreadCount - 1, 0), 7)
                : Math.Min(Math.Max(Environment.ProcessorCount - 1, 0), 7);
            pool = new WorkPool(workers);
            computePhase2Action = delegate(int idx)
            {
                if (idx < phase2GarmentCount) frameGarments[idx].ComputeStep();
                else frameBodyControllers[idx - phase2GarmentCount].Cloth.ComputeBody();
            };
            harmony = new Harmony(Guid);
            Patch(typeof(DynamicBone)); Patch(typeof(DynamicBone_Ver01));
            PatchCamera(typeof(Studio.CameraControl));
            PatchCamera(typeof(BaseCameraControl));
            PatchCamera(typeof(BaseCameraControl_Ver2));
            CharacterApi.RegisterExtraBehaviour<GuardController>(Guid);
            panel = new ControlPanel();
            EnabledSetting.SettingChanged += OnEnableChanged;
#if KKS
            Logger.LogInfo("KKS SkirtGuard " + Version + " loaded (" + (nativeOk ? NativeAccel.ThreadCount + " native AVX2 ClothPass threads, " + (workers + 1) + " exact C# solver threads" : (workers + 1) + " C# threads, native off: " + NativeAccel.LoadError) + "). Ctrl+P opens skirt controls.");
#else
            Logger.LogInfo("SkirtGuard " + Version + " loaded (" + (nativeOk ? NativeAccel.ThreadCount + " native AVX2 ClothPass threads, " + (workers + 1) + " exact C# solver threads" : (workers + 1) + " C# threads, native off: " + NativeAccel.LoadError) + "). Ctrl+P opens skirt controls.");
#endif
        }
        void Patch(Type type)
        {
            harmony.Patch(AccessTools.Method(type, "LateUpdate"), new HarmonyMethod(typeof(Coordinator), "BeforeLate"));
            harmony.Patch(AccessTools.Method(type, "ApplyParticlesToTransforms"), new HarmonyMethod(typeof(Coordinator), "BeforeApply"));
            harmony.Patch(AccessTools.Method(type, "SetupParticles"), null, new HarmonyMethod(typeof(Coordinator), "AfterSetup"));
            harmony.Patch(AccessTools.Method(type, "UpdateParticles1"), null, new HarmonyMethod(typeof(Coordinator), "AfterIntegration"));
        }
        void PatchCamera(Type type)
        {
            MethodInfo mouse = AccessTools.Method(type, "InputMouseProc");
            if (mouse != null && mouse.DeclaringType == type)
                harmony.Patch(mouse, new HarmonyMethod(typeof(Coordinator), "BeforeCameraMouse"));
            MethodInfo wheel = AccessTools.Method(type, "InputMouseWheelZoomProc");
            if (wheel != null && wheel.DeclaringType == type)
                harmony.Patch(wheel, new HarmonyMethod(typeof(Coordinator), "BeforeCameraWheel"));
        }
        internal bool PanelCapturesMouse(bool cameraDragging) { return panel != null && panel.CapturesMouse(cameraDragging); }
        void OnEnableChanged(object sender, EventArgs args)
        { foreach (GuardController c in Coordinator.Controllers) if (c != null) { c.Release(); c.Dirty = true; } }
        void Update() { if (hotkey.Value.IsDown() && panel != null) panel.Toggle(); }
        void OnApplicationFocus(bool focused) { if (!focused && panel != null) panel.ClearPointer(); }
        void LateUpdate()
        {
            Tuning.Refresh();
            timer.Reset(); timer.Start();
            float dt = Time.deltaTime;
            frameGarments.Clear();
            frameBodyControllers.Clear();
            frameClothControllers.Clear();
            frameClothPasses.Clear();

            // Phase 1 (Main thread): prepare garments AND ClothPass body bones (independent of skirt bones).
            for (int i = Coordinator.Controllers.Count - 1; i >= 0; i--)
            {
                GuardController controller = Coordinator.Controllers[i];
                if (controller == null) { Coordinator.Controllers.RemoveAt(i); continue; }
                try
                {
                    controller.PrepareGarments(frameGarments, dt);
                    if (controller.PrepareClothBody(dt)) frameBodyControllers.Add(controller);
                }
                catch (Exception e)
                {
                    controller.Release(); controller.Profile.Enabled = false;
                    Logger.LogError("Protection stopped for " + controller.DisplayName + ": " + e);
                }
            }
            // Phase 2 (Parallel workers): garment physics + ClothPass body skinning/grid overlapped across cores.
            phase2GarmentCount = frameGarments.Count;
            int bodyCtrlCount = frameBodyControllers.Count;
            int phase2Total = phase2GarmentCount + bodyCtrlCount;
            if (phase2Total > 0)
            {
                bool allNativeP2 = NativeAccel.Available;
                if (allNativeP2)
                {
                    if (phase2GarmentHandles.Length < phase2GarmentCount) phase2GarmentHandles = new IntPtr[phase2GarmentCount * 2];
                    if (phase2BodyHandles.Length < bodyCtrlCount) phase2BodyHandles = new IntPtr[bodyCtrlCount * 2];
                    for (int i = 0; i < phase2GarmentCount; i++)
                    {
                        Garment g = frameGarments[i];
                        if (!g.PendingNative) { allNativeP2 = false; break; }
                        phase2GarmentHandles[i] = g.NativeHandle;
                    }
                    int nbCount = 0;
                    if (allNativeP2)
                    {
                        for (int i = 0; i < bodyCtrlCount; i++)
                        {
                            ClothPass cp = frameBodyControllers[i].Cloth;
                            if (cp.NativeBodyHandle == IntPtr.Zero) { allNativeP2 = false; break; }
                            if (!cp.BodySkinnedOnMain) phase2BodyHandles[nbCount++] = cp.NativeBodyHandle;
                        }
                    }
                    if (allNativeP2)
                    {
                        NativeAccel.RunPhase2(phase2GarmentHandles, phase2GarmentCount, phase2BodyHandles, nbCount, bodyCtrlCount > 0);
                    }
                }
                if (!allNativeP2)
                {
                    if (pool == null) pool = new WorkPool(Math.Min(Math.Max(Environment.ProcessorCount - 1, 0), 7));
                    pool.Run(phase2Total, computePhase2Action, bodyCtrlCount > 0 && !NativeAccel.Available);
                }
                // Phase 3 (Main thread): apply solved particles to Unity transforms + ClearDrawn.
                for (int i = 0; i < phase2GarmentCount; i++) frameGarments[i].ApplyStep();
            }

            // Phase 4 (Main thread): read only used cloth bone matrices AFTER skirt bones have been applied.
            for (int i = 0; i < frameBodyControllers.Count; i++)
            {
                GuardController controller = frameBodyControllers[i];
                if (controller == null || controller.Cloth == null) continue;
                try
                {
                    if (controller.Cloth.PrepareCloths())
                    {
                        frameClothControllers.Add(controller);
                        frameClothPasses.Add(controller.Cloth);
                    }
                }
                catch (Exception e) { controller.HandleClothError(e); }
            }
            // Phase 5 (Parallel workers): fine-grained chunked ClothPass (skin, carry, push, middles, smooth, write).
            if (frameClothPasses.Count > 0)
            {
                if (!NativeAccel.Available && pool == null) pool = new WorkPool(Math.Min(Math.Max(Environment.ProcessorCount - 1, 0), 7));
                ClothPass.RunBatch(frameClothPasses, pool);
                // Phase 6 (Main thread): upload modified vertex buffers to Unity meshes.
                for (int i = 0; i < frameClothControllers.Count; i++)
                {
                    GuardController controller = frameClothControllers[i];
                    try { controller.Cloth.ApplyFrame(); }
                    catch (Exception e) { controller.HandleClothError(e); }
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
            if (pool != null) { pool.Dispose(); pool = null; }
            NativeAccel.Shutdown();
            if (panel != null) panel.Dispose();
            if (Instance == this) Instance = null;
        }
        public static void LoadForDevelopment()
        {
            if (Instance != null) return;
#if KKS
            GameObject host = new GameObject("KKS SkirtGuard"); UnityEngine.Object.DontDestroyOnLoad(host); host.AddComponent<Plugin>();
#else
            GameObject host = new GameObject("KK SkirtGuard"); UnityEngine.Object.DontDestroyOnLoad(host); host.AddComponent<Plugin>();
#endif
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
    internal sealed class RefComparer<T> : IEqualityComparer<T> where T : class
    {
        public static readonly RefComparer<T> Instance = new RefComparer<T>();
        public bool Equals(T x, T y) { return object.ReferenceEquals(x, y); }
        public int GetHashCode(T obj) { return System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(obj); }
    }
    internal static class Coordinator
    {
        public static readonly List<GuardController> Controllers = new List<GuardController>();
        public static readonly Dictionary<Behaviour, GuardController> Managed = new Dictionary<Behaviour, GuardController>(RefComparer<Behaviour>.Instance);
        public static readonly Dictionary<Behaviour, GuardController> Aliases = new Dictionary<Behaviour, GuardController>(RefComparer<Behaviour>.Instance);
        public static bool Invoking, SuppressWrite;
        // UsePort: the ported integrator drives protected skirts and native
        // never steps them. ShadowPort: native steps, the port runs beside it
        // on the same input and Diagnostics reports how far the two differ.
        public static bool UsePort = true, ShadowPort = false;
        public static BoneAdapter CurrentBone;
        public static void AfterIntegration(Behaviour __instance)
        { if (CurrentBone != null && object.ReferenceEquals(CurrentBone.Component, __instance)) CurrentBone.MarkIntegrated(); }
        public static bool BeforeLate(Behaviour __instance)
        {
            if (Invoking || (Managed.Count == 0 && Aliases.Count == 0)) return true;
            GuardController controller;
            if (!Managed.TryGetValue(__instance, out controller) && (Aliases.Count == 0 || !Aliases.TryGetValue(__instance, out controller))) return true;
            return controller == null || !controller.ProtectionEnabled || Time.deltaTime <= 0;
        }
        public static bool BeforeApply(Behaviour __instance) { return !SuppressWrite || Managed.Count == 0 || !Managed.ContainsKey(__instance); }
        static readonly FieldInfo studioCamDragging = AccessTools.Field(typeof(Studio.CameraControl), "dragging");
        static readonly FieldInfo baseCamDrags = AccessTools.Field(typeof(BaseCameraControl), "isDrags");
        static readonly FieldInfo baseCam2Drags = AccessTools.Field(typeof(BaseCameraControl_Ver2), "isDrags");
        static bool CameraIsDragging(object cam)
        {
            if (cam is Studio.CameraControl && studioCamDragging != null)
                return (bool)studioCamDragging.GetValue(cam);
            bool[] arr = cam is BaseCameraControl_Ver2 && baseCam2Drags != null
                ? (bool[])baseCam2Drags.GetValue(cam)
                : cam is BaseCameraControl && baseCamDrags != null
                    ? (bool[])baseCamDrags.GetValue(cam)
                    : null;
            if (arr != null)
                for (int i = 0; i < arr.Length; i++) if (arr[i]) return true;
            return false;
        }
        public static bool BeforeCameraMouse(object __instance, ref bool __result)
        {
            if (Plugin.Instance == null || !Plugin.Instance.PanelCapturesMouse(CameraIsDragging(__instance))) return true;
            __result = false;
            return false;
        }
        public static bool BeforeCameraWheel(object __instance, ref bool __result)
        {
            if (Plugin.Instance == null || !Plugin.Instance.PanelCapturesMouse(false)) return true;
            __result = false;
            return false;
        }
        public static void AfterSetup(Behaviour __instance)
        { foreach (GuardController c in Controllers) if (c != null) c.Dirty = true; }
    }
}
