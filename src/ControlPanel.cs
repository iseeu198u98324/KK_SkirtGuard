using UnityEngine;
using SkirtGuard.Core;

namespace SkirtGuard
{
    // One card: protection on or off, Medium or High, the cloth settings, and a button that
    // puts a tangled skirt back. The bone solver itself is fixed by the mode.
    internal sealed class ControlPanel
    {
        public bool Visible;
        Rect window = new Rect(40, 60, 400, 720);
        int heldButtons;
        Material lines;
        static readonly string[] Explain = {
            "Everyday use. No jiggle when sitting. Lowest cost.",
            "Also keeps the skirt out of the legs in fast, high and upside-down moves. Upside down the skirt falls over the body. Costs a little more."
        };

        public void Toggle()
        {
            Visible = !Visible;
            ClearPointer();
        }
        public void ClearPointer()
        {
            heldButtons = 0;
            Theme.ResetSliderId();
        }
        static Vector2 MouseGui() { return new Vector2(Input.mousePosition.x, Screen.height - Input.mousePosition.y); }
        public bool CapturesMouse(bool cameraDragging)
        {
            if (!Visible) return false;
            if (heldButtons != 0) return true;
            if (cameraDragging) return false;
            return window.Contains(MouseGui());
        }
        void ClampWindow()
        {
            float keep = Theme.S(70);
            window.x = Mathf.Clamp(window.x, keep - window.width, Screen.width - keep);
            window.y = Mathf.Clamp(window.y, 0, Screen.height - keep);
        }
        static bool AnyMouseDownOrScroll()
        {
            return Input.GetMouseButtonDown(0) || Input.GetMouseButtonDown(1) || Input.GetMouseButtonDown(2)
                || Input.mouseScrollDelta.sqrMagnitude > 0f || Input.GetAxisRaw("Mouse ScrollWheel") != 0f;
        }
        public void Draw()
        {
            if (!Visible) { if (heldButtons != 0) ClearPointer(); return; }
            Theme.Scale = Mathf.Clamp(Tuning.PanelScale.Value, .7f, 2f) * Mathf.Min(1f, Screen.height / 900f);
            window.width = Theme.S(400); window.height = Theme.S(Tuning.StopClipping.Value ? 720 : 400);
            ClampWindow();
            Event e = Event.current;
            if (e.type == EventType.MouseDown && e.button >= 0 && e.button <= 2 && window.Contains(e.mousePosition))
                heldButtons |= 1 << e.button;
            else if (e.rawType == EventType.MouseUp && e.button >= 0 && e.button <= 2)
            {
                heldButtons &= ~(1 << e.button);
                if (e.button == 0) Theme.ReleaseSlider();
            }
            GUISkin previous = GUI.skin;
            GUI.skin = Theme.Skin;
            try
            {
                window = GUI.Window(0x534B47, window, Contents, GUIContent.none, GUIStyle.none);
            }
            finally { GUI.skin = previous; }
            ClampWindow();
            if (Visible && (heldButtons != 0 || (window.Contains(MouseGui()) && AnyMouseDownOrScroll())))
                Input.ResetInputAxes();
        }

        void Contents(int id)
        {
            GUI.Box(new Rect(0, 0, window.width, window.height), GUIContent.none, Theme.CardStyle);
            float pad = Theme.S(20);
            GUILayout.BeginArea(new Rect(pad, Theme.S(14), window.width - 2 * pad, window.height - Theme.S(28)));
            GUILayout.BeginHorizontal();
            GUILayout.Label("SkirtGuard", Theme.Title);
            GUILayout.FlexibleSpace();
            if (GUILayout.Button("Close", Theme.Tab, GUILayout.Width(Theme.S(64)))) { Visible = false; ClearPointer(); }
            GUILayout.EndHorizontal();
            GUILayout.Space(Theme.S(10));

            bool on = Theme.Switch(Plugin.EnabledSetting.Value, "Skirt protection", "");
            if (on != Plugin.EnabledSetting.Value)
            {
                Plugin.EnabledSetting.Value = on;
                // A card saved with protection off would otherwise stay off with
                // no switch left to turn it back on.
                if (on) foreach (GuardController c in Coordinator.Controllers)
                        if (c != null && !c.Profile.Enabled) { c.Profile.Enabled = true; c.SaveProfile(); c.Release(); c.Rescan(); }
            }

            GUILayout.Space(Theme.S(12));
            GUILayout.Label("Mode", Theme.Label);
            GUILayout.BeginHorizontal();
            foreach (ProtectionLevel level in new[] { ProtectionLevel.Medium, ProtectionLevel.High })
                if (GUILayout.Button(level.ToString(), level == Tuning.Level.Value ? Theme.TabOn : Theme.Tab, GUILayout.Height(Theme.S(34))))
                    Tuning.Level.Value = level;
            GUILayout.EndHorizontal();
            GUILayout.Label(Explain[(int)Tuning.Level.Value], Theme.Help);

            GUILayout.Space(Theme.S(12));
            Set(Tuning.StopClipping, Theme.Switch(Tuning.StopClipping.Value, "Stop clipping", "Pushes the skirt out of the legs and hips."));
            if (Tuning.StopClipping.Value)
            {
                GUILayout.Space(Theme.S(6));
                float gap = Mathf.Round(Theme.Slider(Tuning.SkinGap.Value, 0, 20, "Gap from skin", Tuning.SkinGap.Value.ToString("0") + " mm", "Still see skin? Raise it. Skirt too puffy? Lower it."));
                if (gap != Mathf.Round(Tuning.SkinGap.Value)) Tuning.SkinGap.Value = gap;
                Set(Tuning.Softness, Mathf.RoundToInt(Theme.Slider(Tuning.Softness.Value, 1, 10, "Softness", Tuning.Softness.Value.ToString(), "Low = tight on the leg. High = round, smooth folds.")));
                Set(Tuning.DropSpeed, Mathf.RoundToInt(Theme.Slider(Tuning.DropSpeed.Value, 1, 10, "Drop speed", Tuning.DropSpeed.Value.ToString(), "How fast the skirt falls back after a leg moves away.")));
                Set(Tuning.CoverLegs, Theme.Switch(Tuning.CoverLegs.Value, "Cover the legs", "Lifts the skirt back over a leg that went through it. Turn off if the cloth wraps in a strange way."));
                Set(Tuning.FastMode, Theme.Switch(Tuning.FastMode.Value, "Fast mode", "For a slow PC or many girls. Long skirts will clip more."));
                GUILayout.Space(Theme.S(4));
                if (GUILayout.Button("Reset these settings", GUILayout.Height(Theme.S(28)))) Tuning.ResetLook();
            }

            GUILayout.FlexibleSpace();
            if (GUILayout.Button("Fix tangled skirt", GUILayout.Height(Theme.S(32))))
                foreach (GuardController c in Coordinator.Controllers) if (c != null) c.RecoverSkirts();
            GUILayout.Label("Ctrl+P to show or hide", Theme.Small);
            GUILayout.EndArea();
            GUI.DragWindow(new Rect(0, 0, window.width, window.height));
        }

        // Writing a config entry saves the file, so only write a real change.
        static void Set<T>(BepInEx.Configuration.ConfigEntry<T> entry, T value) { if (!entry.Value.Equals(value)) entry.Value = value; }

        // Debug drawing of the body capsules, from the config file's Show colliders.
        public void DrawColliders()
        {
            if (Coordinator.Controllers.Count == 0 || Camera.current == null) return;
            GuardController current = Coordinator.Controllers[0];
            if (current == null) return;
            if (lines == null)
            {
                Shader shader = Shader.Find("Hidden/Internal-Colored"); if (shader == null) return;
                lines = new Material(shader); lines.hideFlags = HideFlags.HideAndDontSave;
                lines.SetInt("_SrcBlend", 5); lines.SetInt("_DstBlend", 10); lines.SetInt("_Cull", 0); lines.SetInt("_ZWrite", 0);
            }
            lines.SetPass(0); GL.PushMatrix(); GL.MultMatrix(Matrix4x4.identity); GL.Begin(GL.LINES); GL.Color(new Color(0.2f, 1, 0.5f, 0.8f));
            foreach (Garment garment in current.Garments)
                foreach (Capsule cap in garment.Solver.Colliders)
                {
                    if (cap.Radius <= 0) continue;
                    Vector3 a = Convert.ToUnity(cap.A), b = Convert.ToUnity(cap.B);
                    Circle(a, Vector3.right, Vector3.up, cap.Radius); Circle(a, Vector3.right, Vector3.forward, cap.Radius);
                    Circle(b, Vector3.right, Vector3.up, cap.Radius); Circle(b, Vector3.right, Vector3.forward, cap.Radius);
                    GL.Vertex(a + Vector3.right * cap.Radius); GL.Vertex(b + Vector3.right * cap.Radius);
                    GL.Vertex(a - Vector3.right * cap.Radius); GL.Vertex(b - Vector3.right * cap.Radius);
                }
            GL.End(); GL.PopMatrix();
        }
        static void Circle(Vector3 center, Vector3 x, Vector3 y, float radius)
        {
            for (int i = 0; i < 24; i++)
            {
                float a = i * Mathf.PI / 12, b = (i + 1) * Mathf.PI / 12;
                GL.Vertex(center + (x * Mathf.Cos(a) + y * Mathf.Sin(a)) * radius);
                GL.Vertex(center + (x * Mathf.Cos(b) + y * Mathf.Sin(b)) * radius);
            }
        }
        public void Dispose() { if (lines != null) UnityEngine.Object.Destroy(lines); Theme.Dispose(); }
    }
}
