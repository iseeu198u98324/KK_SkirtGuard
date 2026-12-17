using System.Collections.Generic;
using UnityEngine;

namespace SkirtGuard
{
    // The panel's look: a dark green rounded card, white round knobs and pills,
    // pale mint text. Every texture is generated, nothing is loaded from disk.
    internal static class Theme
    {
        public static float Scale = 1f;
        public static float S(float v) { return v * Scale; }

        public static readonly Color Card = Hex(0x1E4D33);
        public static readonly Color CardEdge = Hex(0x2E6B47);
        public static readonly Color Inset = Hex(0x173D28);
        public static readonly Color Knob = Hex(0xF2F7F3);
        public static readonly Color KnobOff = Hex(0x8FB79E);
        public static readonly Color Track = Hex(0x123020);
        public static readonly Color TrackOn = Hex(0x5FD08A);
        public static readonly Color Text = Hex(0xEAF5EE);
        public static readonly Color Dim = Hex(0xA9CDB6);
        public static readonly Color Accent = Hex(0x8CF0B0);
        public static readonly Color Warn = Hex(0xF0C070);
        public static readonly Color Bad = Hex(0xF07A7A);

        static readonly Dictionary<string, Texture2D> textures = new Dictionary<string, Texture2D>();
        static GUISkin skin;
        static float builtScale = -1;
        static int activeSliderId;

        static Color Hex(int rgb) { return new Color(((rgb >> 16) & 0xFF) / 255f, ((rgb >> 8) & 0xFF) / 255f, (rgb & 0xFF) / 255f, 1f); }

        public static Texture2D Rounded(int w, int h, int radius, Color fill, Color edge)
        {
            string key = "r" + w + "x" + h + "x" + radius + fill + edge;
            Texture2D t;
            if (textures.TryGetValue(key, out t) && t != null) return t;
            t = new Texture2D(w, h, TextureFormat.ARGB32, false);
            t.wrapMode = TextureWrapMode.Clamp; t.hideFlags = HideFlags.HideAndDontSave;
            Color clear = new Color(0, 0, 0, 0);
            for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++)
                {
                    float d = CornerDistance(x + .5f, y + .5f, w, h, radius);
                    Color c = d > 0.5f ? clear : d > -0.5f ? Lerp(edge, clear, d + .5f) : d > -1.5f ? edge : fill;
                    t.SetPixel(x, y, c);
                }
            t.Apply();
            textures[key] = t;
            return t;
        }
        static Color Lerp(Color a, Color b, float t) { return new Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t); }
        // Signed distance to a rounded rectangle's edge, positive outside.
        static float CornerDistance(float x, float y, int w, int h, int r)
        {
            float qx = Mathf.Abs(x - w / 2f) - (w / 2f - r), qy = Mathf.Abs(y - h / 2f) - (h / 2f - r);
            float ox = Mathf.Max(qx, 0), oy = Mathf.Max(qy, 0);
            return Mathf.Sqrt(ox * ox + oy * oy) + Mathf.Min(Mathf.Max(qx, qy), 0) - r;
        }
        public static Texture2D Circle(int size, Color fill)
        {
            string key = "c" + size + fill;
            Texture2D t;
            if (textures.TryGetValue(key, out t) && t != null) return t;
            t = new Texture2D(size, size, TextureFormat.ARGB32, false);
            t.wrapMode = TextureWrapMode.Clamp; t.hideFlags = HideFlags.HideAndDontSave;
            float r = size / 2f;
            for (int y = 0; y < size; y++)
                for (int x = 0; x < size; x++)
                {
                    float d = Mathf.Sqrt((x + .5f - r) * (x + .5f - r) + (y + .5f - r) * (y + .5f - r)) - r + 1;
                    t.SetPixel(x, y, new Color(fill.r, fill.g, fill.b, Mathf.Clamp01(1 - d)));
                }
            t.Apply();
            textures[key] = t;
            return t;
        }
        public static Texture2D Solid(Color c)
        {
            string key = "s" + c;
            Texture2D t;
            if (textures.TryGetValue(key, out t) && t != null) return t;
            t = new Texture2D(1, 1, TextureFormat.ARGB32, false); t.hideFlags = HideFlags.HideAndDontSave;
            t.SetPixel(0, 0, c); t.Apply();
            textures[key] = t;
            return t;
        }

        public static GUIStyle Label, Small, Head, Title, Value, Help, Button, ButtonOn, Tab, TabOn, Field, Toggle, CardStyle;

        public static GUISkin Skin
        {
            get
            {
                if (skin != null && Mathf.Abs(builtScale - Scale) < 0.001f) return skin;
                Build();
                return skin;
            }
        }
        static void Build()
        {
            builtScale = Scale;
            skin = ScriptableObject.CreateInstance<GUISkin>(); skin.hideFlags = HideFlags.HideAndDontSave;
            skin.font = GUI.skin.font;
            int f = Mathf.RoundToInt(S(14)), fs = Mathf.RoundToInt(S(12)), fh = Mathf.RoundToInt(S(12)), ft = Mathf.RoundToInt(S(18));
            Label = new GUIStyle(GUI.skin.label) { fontSize = f, normal = { textColor = Text }, wordWrap = true, richText = true };
            Small = new GUIStyle(Label) { fontSize = fs, normal = { textColor = Dim } };
            Help = new GUIStyle(Small) { wordWrap = true, padding = new RectOffset(Mathf.RoundToInt(S(8)), 0, 0, Mathf.RoundToInt(S(4))) };
            Head = new GUIStyle(Label) { fontSize = fh, fontStyle = FontStyle.Bold, normal = { textColor = Accent } };
            Title = new GUIStyle(Label) { fontSize = ft, fontStyle = FontStyle.Bold, normal = { textColor = Text } };
            Value = new GUIStyle(Label) { alignment = TextAnchor.MiddleRight, normal = { textColor = Accent } };
            int pillH = Mathf.RoundToInt(S(30));
            Button = new GUIStyle(GUI.skin.button)
            {
                fontSize = f, fixedHeight = pillH, alignment = TextAnchor.MiddleCenter, border = new RectOffset(15, 15, 15, 15),
                normal = { background = Rounded(64, 32, 15, Inset, CardEdge), textColor = Text },
                hover = { background = Rounded(64, 32, 15, CardEdge, Accent), textColor = Text },
                active = { background = Rounded(64, 32, 15, TrackOn, TrackOn), textColor = Card },
            };
            ButtonOn = new GUIStyle(Button) { normal = { background = Rounded(64, 32, 15, TrackOn, TrackOn), textColor = Card }, hover = { background = Rounded(64, 32, 15, TrackOn, Knob), textColor = Card } };
            Tab = new GUIStyle(Button) { fontSize = fs, fixedHeight = Mathf.RoundToInt(S(26)) };
            TabOn = new GUIStyle(ButtonOn) { fontSize = fs, fixedHeight = Mathf.RoundToInt(S(26)) };
            Field = new GUIStyle(GUI.skin.textField) { fontSize = f, normal = { background = Rounded(64, 32, 8, Inset, CardEdge), textColor = Text }, focused = { background = Rounded(64, 32, 8, Inset, Accent), textColor = Text }, border = new RectOffset(8, 8, 8, 8), fixedHeight = pillH };
            Toggle = new GUIStyle(GUI.skin.toggle) { fontSize = f, normal = { textColor = Text } };
            // Nine-sliced, so the corners stay their own size however tall the card is.
            CardStyle = new GUIStyle(GUIStyle.none) { normal = { background = Rounded(96, 96, 28, Card, CardEdge) }, border = new RectOffset(30, 30, 30, 30) };
            skin.label = Label; skin.button = Button; skin.textField = Field;
            skin.horizontalSlider = new GUIStyle(GUI.skin.horizontalSlider) { normal = { background = Rounded(64, 12, 6, Track, Track) }, fixedHeight = Mathf.RoundToInt(S(12)), border = new RectOffset(6, 6, 6, 6), padding = new RectOffset(0, 0, 0, 0), overflow = new RectOffset(0, 0, 0, 0) };
            skin.horizontalSliderThumb = new GUIStyle(GUI.skin.horizontalSliderThumb) { normal = { background = Circle(32, Knob) }, hover = { background = Circle(32, Accent) }, active = { background = Circle(32, Accent) }, fixedWidth = Mathf.RoundToInt(S(20)), fixedHeight = Mathf.RoundToInt(S(20)), padding = new RectOffset(0, 0, 0, 0), overflow = new RectOffset(0, 0, 0, 0) };
            skin.verticalScrollbar = new GUIStyle(GUI.skin.verticalScrollbar) { normal = { background = Solid(Inset) }, fixedWidth = Mathf.RoundToInt(S(8)) };
            skin.verticalScrollbarThumb = new GUIStyle(GUI.skin.verticalScrollbarThumb) { normal = { background = Rounded(16, 32, 7, KnobOff, KnobOff) }, fixedWidth = Mathf.RoundToInt(S(8)) };
            skin.verticalScrollbarUpButton = GUIStyle.none; skin.verticalScrollbarDownButton = GUIStyle.none;
            skin.window = new GUIStyle(GUI.skin.window) { normal = { background = null } };
        }

        // A switch drawn as a pill with a round knob, the image's own control.
        public static bool Switch(bool value, string label, string help)
        {
            GUILayout.BeginHorizontal();
            Rect r = GUILayoutUtility.GetRect(S(52), S(26), GUILayout.Width(S(52)), GUILayout.Height(S(26)));
            bool hit = Event.current.type == EventType.MouseDown && r.Contains(Event.current.mousePosition);
            GUI.DrawTexture(r, Rounded(52, 26, 13, value ? TrackOn : Track, value ? TrackOn : CardEdge));
            float k = S(20);
            GUI.DrawTexture(new Rect(value ? r.xMax - k - S(3) : r.x + S(3), r.y + S(3), k, k), Circle(32, value ? Knob : KnobOff));
            GUILayout.Space(S(10));
            GUILayout.Label(label, Label);
            GUILayout.EndHorizontal();
            if (!string.IsNullOrEmpty(help)) GUILayout.Label(help, Help);
            if (hit) { Event.current.Use(); return !value; }
            return value;
        }
        public static void ReleaseSlider()
        {
            if (activeSliderId != 0 && GUIUtility.hotControl == activeSliderId) GUIUtility.hotControl = 0;
            activeSliderId = 0;
        }
        public static void ResetSliderId() { activeSliderId = 0; }
        public static float Slider(float value, float min, float max, string label, string shown, string help)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, Label);
            GUILayout.FlexibleSpace();
            GUILayout.Label(shown, Value, GUILayout.Width(S(90)));
            GUILayout.EndHorizontal();
            float rowH = S(24), knob = S(20), trackH = S(10);
            Rect r = GUILayoutUtility.GetRect(S(100), rowH, GUILayout.ExpandWidth(true));
            int id = GUIUtility.GetControlID(FocusType.Passive, r);
            Event e = Event.current;
            float usable = Mathf.Max(1f, r.width - knob);
            float left = r.x + knob * 0.5f;
            float v = Mathf.Clamp(value, min, max);
            if (e.type == EventType.MouseDown && e.button == 0 && r.Contains(e.mousePosition))
            {
                GUIUtility.hotControl = id;
                activeSliderId = id;
                v = min + Mathf.Clamp01((e.mousePosition.x - left) / usable) * (max - min);
                e.Use();
            }
            else if (e.type == EventType.MouseDrag && GUIUtility.hotControl == id)
            {
                v = min + Mathf.Clamp01((e.mousePosition.x - left) / usable) * (max - min);
                e.Use();
            }
            else if (e.rawType == EventType.MouseUp && GUIUtility.hotControl == id)
            {
                GUIUtility.hotControl = 0;
                if (activeSliderId == id) activeSliderId = 0;
                if (e.type == EventType.MouseUp) e.Use();
            }
            if (e.type == EventType.Repaint)
            {
                float t = max > min ? Mathf.Clamp01((v - min) / (max - min)) : 0f;
                float ty = r.y + (rowH - trackH) * 0.5f;
                GUI.DrawTexture(new Rect(r.x, ty, r.width, trackH), Rounded(64, 12, 6, Track, Track));
                float fillW = knob * 0.5f + t * usable;
                if (fillW > trackH)
                    GUI.DrawTexture(new Rect(r.x, ty, fillW, trackH), Rounded(64, 12, 6, TrackOn, TrackOn));
                bool hot = GUIUtility.hotControl == id || r.Contains(e.mousePosition);
                GUI.DrawTexture(new Rect(left + t * usable - knob * 0.5f, r.y + (rowH - knob) * 0.5f, knob, knob), Circle(32, hot ? Accent : Knob));
            }
            if (!string.IsNullOrEmpty(help)) GUILayout.Label(help, Help);
            return v;
        }
        public static void Section(string name)
        {
            GUILayout.Space(S(8));
            GUILayout.Label(name.ToUpperInvariant(), Head);
            Rect r = GUILayoutUtility.GetRect(10, S(2)); GUI.DrawTexture(new Rect(r.x, r.y, r.width, S(1)), Solid(CardEdge));
            GUILayout.Space(S(4));
        }
        public static void Meter(string label, float value, float max, string shown, Color color)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, Label, GUILayout.Width(S(150)));
            Rect r = GUILayoutUtility.GetRect(S(100), S(14), GUILayout.ExpandWidth(true));
            GUI.DrawTexture(r, Rounded(64, 14, 7, Track, Track));
            float w = Mathf.Clamp01(max > 0 ? value / max : 0) * r.width;
            if (w > S(14)) GUI.DrawTexture(new Rect(r.x, r.y, w, r.height), Rounded(64, 14, 7, color, color));
            GUILayout.Label(shown, Value, GUILayout.Width(S(90)));
            GUILayout.EndHorizontal();
        }
        public static void Dispose()
        {
            foreach (KeyValuePair<string, Texture2D> kv in textures) if (kv.Value != null) Object.Destroy(kv.Value);
            textures.Clear();
            if (skin != null) { Object.Destroy(skin); skin = null; }
        }
    }
}
