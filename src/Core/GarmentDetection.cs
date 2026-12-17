using System;

namespace SkirtGuard.Core
{
    public struct ChainEvidence
    {
        public V3 Anchor, Root, Tip;
        public int Particles, OwnedVertices;
    }

    public static class GarmentDetection
    {
        public static bool Automatic(ChainEvidence[] chains, int ownedVertices, int totalVertices)
        {
            if (chains == null || chains.Length < 3 || ownedVertices < 24 || totalVertices <= 0) return false;
            if (ownedVertices / (float)totalVertices < .05f) return false;
            int descending = 0, usable = 0;
            float rootY = 0, tipY = 0;
            V3 center = new V3();
            for (int i = 0; i < chains.Length; i++)
            {
                ChainEvidence chain = chains[i];
                if (chain.Particles < 3 || chain.OwnedVertices <= 0 || !chain.Anchor.Finite || !chain.Root.Finite || !chain.Tip.Finite) continue;
                usable++; rootY += chain.Root.Y; tipY += chain.Tip.Y; center += chain.Anchor;
                if (chain.Root.Y - chain.Tip.Y >= .04f) descending++;
            }
            if (usable < 3 || descending * 3 < usable * 2) return false;
            rootY /= usable; tipY /= usable; center /= usable;
            if (rootY < -.35f || rootY > .45f || tipY >= rootY - .04f || tipY > .25f) return false;
            float radius = 0;
            for (int i = 0; i < chains.Length; i++)
            {
                V3 d = chains[i].Anchor - center;
                radius = Math.Max(radius, (float)Math.Sqrt(d.X * d.X + d.Z * d.Z));
            }
            return radius >= .035f;
        }

        // Diagnostics only. Names the first condition a rejected group failed, so a
        // skirt that does not enroll can be explained instead of guessed about.
        public static string Reject(ChainEvidence[] chains, int ownedVertices, int totalVertices)
        {
            if (Automatic(chains, ownedVertices, totalVertices)) return "detected";
            if (chains == null || chains.Length < 3) return "fewer than three chains";
            if (totalVertices <= 0) return "no garment mesh";
            if (ownedVertices < 24) return "only " + ownedVertices + " weighted vertices";
            if (ownedVertices / (float)totalVertices < .05f) return "chains hold " + Percent(ownedVertices, totalVertices) + " of the mesh";
            int descending = 0, usable = 0;
            float rootY = 0, tipY = 0;
            V3 center = new V3();
            for (int i = 0; i < chains.Length; i++)
            {
                ChainEvidence chain = chains[i];
                if (chain.Particles < 3 || chain.OwnedVertices <= 0 || !chain.Anchor.Finite || !chain.Root.Finite || !chain.Tip.Finite) continue;
                usable++; rootY += chain.Root.Y; tipY += chain.Tip.Y; center += chain.Anchor;
                if (chain.Root.Y - chain.Tip.Y >= .04f) descending++;
            }
            if (usable < 3) return "only " + usable + " usable chains";
            if (descending * 3 < usable * 2) return "only " + descending + " of " + usable + " chains descend";
            rootY /= usable; tipY /= usable; center /= usable;
            if (rootY < -.35f || rootY > .45f) return "chain roots sit at " + rootY.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + " of body height";
            if (tipY >= rootY - .04f || tipY > .25f) return "chain tips sit at " + tipY.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + " of body height";
            return "chains span too narrow a ring";
        }
        static string Percent(int part, int whole) { return (100f * part / whole).ToString("F1", System.Globalization.CultureInfo.InvariantCulture) + "%"; }

        public static float Length(ChainEvidence[] chains)
        {
            if (chains == null || chains.Length == 0) return 0;
            float length = 0;
            for (int i = 0; i < chains.Length; i++) length = Math.Max(length, chains[i].Root.Y - chains[i].Tip.Y);
            return length;
        }

        public static int[] Order(ChainEvidence[] chains)
        {
            if (chains == null) return new int[0];
            int[] order = new int[chains.Length];
            V3 center = new V3();
            for (int i = 0; i < chains.Length; i++) order[i] = i;
            for (int i = 1; i < order.Length; i++)
            {
                int value = order[i], j = i - 1;
                double angle = Angle(chains[value].Anchor, center);
                while (j >= 0 && (Angle(chains[order[j]].Anchor, center) > angle ||
                    (Angle(chains[order[j]].Anchor, center) == angle && order[j] > value)))
                { order[j + 1] = order[j]; j--; }
                order[j + 1] = value;
            }
            return order;
        }

        public static bool Closed(ChainEvidence[] chains)
        {
            if (chains == null || chains.Length < 3) return false;
            int[] order = Order(chains); V3 center = new V3();
            double largest = 0;
            for (int i = 0; i < order.Length; i++)
            {
                double a = Angle(chains[order[i]].Anchor, center);
                double b = Angle(chains[order[(i + 1) % order.Length]].Anchor, center);
                double gap = b - a; if (gap <= 0) gap += Math.PI * 2;
                largest = Math.Max(largest, gap);
            }
            double average = Math.PI * 2 / chains.Length;
            return largest <= Math.Min(Math.PI * .8, average * 2.5);
        }

        static double Angle(V3 point, V3 center) { return Math.Atan2(point.X - center.X, point.Z - center.Z); }
    }
}
