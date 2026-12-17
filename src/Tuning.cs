using BepInEx.Configuration;

namespace SkirtGuard
{
    // Two fixed modes. Every solver setting lives in Values, in code, so a mode
    // means the same thing on every machine and there is nothing to mistune.
    internal enum ProtectionLevel { Medium, High }

    // One complete set of solver settings.
    internal sealed class Values
    {
        public bool Drape = true, OneSide = true, HeldRelax = true, UsePort = true, Settle = true, NodeCollision = true, PanelCollision = true,
            ParentSide = true, SidePlanes = true, LegProxies = true, SurfaceClearance = true, Bending = true, Seams = true, AllowDeficit = true,
            RigidFinish = false, Hang = false,
            // The hem past the last simulated bone falls where it rests on the
            // body instead of carrying on up a leg (Garment.ClearDrawn).
            HemFall = true,
            // Push the drawn cloth out of the drawn body (ClothPass).
            ClothPass = true;
        public int Iterations = 0, MaxSteps = 3, SurfaceRate = 30;
        public float DrapeSlack = 10, ContactCap = 8, SweepCap = 20, SurfaceCap = 25, SurfaceBlend = 35, HemSmoothing = 0,
            StuckDepth = 12, StuckSeconds = 2.5f, RecoveryCooldown = 5;

        // 0.3.0 as shipped: no seated jiggle, 0.5 ms a frame on the reference scene.
        public static Values Medium() { return new Values(); }
        // Medium's physics, plus the drawn skirt bones turned out of the legs
        // (Garment.ClearDrawn) and a skirt that falls with gravity where it would
        // point upward (Drape.Hang). See docs/high-level.md.
        public static Values High()
        {
            Values v = new Values();
            v.RigidFinish = true;
            v.Hang = true;
            return v;
        }
    }

    internal static class Tuning
    {
        public static ConfigEntry<ProtectionLevel> Level;
        public static ConfigEntry<float> PanelScale;
        // What the user tunes, in the panel and in the config file, under the same names. They only shape ClothPass.
        public static ConfigEntry<bool> StopClipping, CoverLegs, FastMode;
        public static ConfigEntry<float> SkinGap;
        public static ConfigEntry<int> Softness, DropSpeed;
        public static void ResetLook()
        {
            StopClipping.Value = CoverLegs.Value = true; FastMode.Value = false;
            SkinGap.Value = (float)SkinGap.DefaultValue; Softness.Value = (int)Softness.DefaultValue; DropSpeed.Value = (int)DropSpeed.DefaultValue;
        }
        // What the solver uses this frame.
        public static Values Active = Values.Medium();
        static readonly Values medium = Values.Medium(), high = Values.High();
        public static void Refresh()
        {
            Active = Level != null && Level.Value == ProtectionLevel.High ? high : medium;
        }

        public static void Bind(ConfigFile config)
        {
            const string look = "Skirt settings";
            StopClipping = config.Bind(look, "Stop clipping", true, "Pushes the skirt out of the legs and hips.");
            SkinGap = config.Bind(look, "Gap from skin", 4f, new ConfigDescription("Space between skirt and skin, in millimetres. Higher = looser. Raise it if you still see skin.", new AcceptableValueRange<float>(0f, 20f)));
            Softness = config.Bind(look, "Softness", 5, new ConfigDescription("Low = the skirt hugs the leg tightly. High = big, round, smooth folds.", new AcceptableValueRange<int>(1, 10)));
            DropSpeed = config.Bind(look, "Drop speed", 5, new ConfigDescription("How fast the skirt falls back after a leg moves away. Low = slow. High = quick.", new AcceptableValueRange<int>(1, 10)));
            CoverLegs = config.Bind(look, "Cover the legs", true, "Lifts the skirt back over a leg that went right through it. Turn it off if the cloth wraps in a strange way.");
            FastMode = config.Bind(look, "Fast mode", false, "Costs less on a slow PC or with many girls, but long skirts will clip more.");
            PanelScale = config.Bind("Display", "Panel scale", 1.0f, new ConfigDescription("Size of the control panel.", new AcceptableValueRange<float>(0.7f, 2f)));
            Level = config.Bind("Protection", "Protection level", ProtectionLevel.Medium,
                "Medium: everyday use - no jiggle when sitting, lowest cost. High: also keeps the skirt out of the legs in fast, high and upside-down moves (pole dance, kicks); upside down the skirt falls over the body. Costs a little more.");
        }
    }
}
