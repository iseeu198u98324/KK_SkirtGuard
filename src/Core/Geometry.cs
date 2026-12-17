using System;

namespace SkirtGuard.Core
{
    public static class Geometry
    {
        public static float Clamp(float value, float min, float max) { return Math.Max(min, Math.Min(max, value)); }
        public static V3 OnSegment(V3 p, V3 a, V3 b, out float t)
        {
            V3 d = b - a;
            t = d.LengthSquared > 1e-12f ? Clamp(V3.Dot(p - a, d) / d.LengthSquared, 0, 1) : 0;
            return a + d * t;
        }
        public static V3 OnSegment(V3 p, V3 a, V3 b) { float t; return OnSegment(p, a, b, out t); }

        public static bool NearCapsuleBounds(V3 point,Capsule capsule,float padding)
        {
            float radius=capsule.Radius+padding;
            return point.X>=Math.Min(capsule.A.X,capsule.B.X)-radius && point.X<=Math.Max(capsule.A.X,capsule.B.X)+radius
                && point.Y>=Math.Min(capsule.A.Y,capsule.B.Y)-radius && point.Y<=Math.Max(capsule.A.Y,capsule.B.Y)+radius
                && point.Z>=Math.Min(capsule.A.Z,capsule.B.Z)-radius && point.Z<=Math.Max(capsule.A.Z,capsule.B.Z)+radius;
        }

        public static void Segments(V3 a, V3 b, V3 c, V3 d, out float s, out float t, out V3 p, out V3 q)
        {
            V3 u = b - a, v = d - c, r = a - c;
            float aa = u.LengthSquared, ee = v.LengthSquared, f = V3.Dot(v, r);
            if (aa <= 1e-12f && ee <= 1e-12f) { s = t = 0; }
            else if (aa <= 1e-12f) { s = 0; t = Clamp(f / ee, 0, 1); }
            else
            {
                float cc = V3.Dot(u, r);
                if (ee <= 1e-12f) { t = 0; s = Clamp(-cc / aa, 0, 1); }
                else
                {
                    float bb = V3.Dot(u, v), den = aa * ee - bb * bb;
                    s = den > 1e-12f ? Clamp((bb * f - cc * ee) / den, 0, 1) : 0;
                    t = (bb * s + f) / ee;
                    if (t < 0) { t = 0; s = Clamp(-cc / aa, 0, 1); }
                    else if (t > 1) { t = 1; s = Clamp((bb - cc) / aa, 0, 1); }
                }
            }
            p = a + u * s; q = c + v * t;
        }

        public static V3 Triangle(V3 p, V3 a, V3 b, V3 c, out V3 bary)
        {
            V3 ab = b - a, ac = c - a, ap = p - a;
            // Degenerate cloth panels can occur when a rig has coincident bones.
            if (V3.Cross(ab, ac).LengthSquared < 1e-12f)
            {
                float t; V3 q = OnSegment(p, a, b, out t); bary = new V3(1 - t, t, 0);
                V3 r = OnSegment(p, b, c, out t);
                if ((r - p).LengthSquared < (q - p).LengthSquared) { q = r; bary = new V3(0, 1 - t, t); }
                r = OnSegment(p, c, a, out t);
                if ((r - p).LengthSquared < (q - p).LengthSquared) { q = r; bary = new V3(t, 0, 1 - t); }
                return q;
            }
            float d1 = V3.Dot(ab, ap), d2 = V3.Dot(ac, ap);
            if (d1 <= 0 && d2 <= 0) { bary = new V3(1, 0, 0); return a; }
            V3 bp = p - b; float d3 = V3.Dot(ab, bp), d4 = V3.Dot(ac, bp);
            if (d3 >= 0 && d4 <= d3) { bary = new V3(0, 1, 0); return b; }
            float vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0)
            { float v = d1 / (d1 - d3); bary = new V3(1 - v, v, 0); return a + ab * v; }
            V3 cp = p - c; float d5 = V3.Dot(ab, cp), d6 = V3.Dot(ac, cp);
            if (d6 >= 0 && d5 <= d6) { bary = new V3(0, 0, 1); return c; }
            float vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0)
            { float w = d2 / (d2 - d6); bary = new V3(1 - w, 0, w); return a + ac * w; }
            float va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            { float w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); bary = new V3(0, 1 - w, w); return b + (c - b) * w; }
            float inv = 1 / (va + vb + vc), v2 = vb * inv, w2 = vc * inv;
            bary = new V3(1 - v2 - w2, v2, w2); return a + ab * v2 + ac * w2;
        }

        public static void SegmentTriangle(V3 start, V3 end, V3 a, V3 b, V3 c, out V3 surface, out V3 axis, out V3 bary)
        {
            V3 normal = V3.Cross(b - a, c - a), travel = end - start;
            float den = V3.Dot(normal, travel);
            if (Math.Abs(den) > 1e-9f)
            {
                float t = V3.Dot(normal, a - start) / den;
                if (t >= 0 && t <= 1)
                {
                    V3 intersection = start + travel * t;
                    V3 hit = Triangle(intersection, a, b, c, out bary);
                    if ((hit - intersection).LengthSquared < 1e-10f) { surface = hit; axis = intersection; return; }
                }
            }
            surface = Triangle(start, a, b, c, out bary); axis = start;
            float best = (surface - axis).LengthSquared;
            V3 weights; V3 next = Triangle(end, a, b, c, out weights);
            float distance = (next - end).LengthSquared;
            if (distance < best) { best = distance; surface = next; axis = end; bary = weights; }
            float s, u; V3 p, q;
            Segments(a, b, start, end, out s, out u, out p, out q);
            distance = (p - q).LengthSquared;
            if (distance < best) { best = distance; surface = p; axis = q; bary = new V3(1 - s, s, 0); }
            Segments(b, c, start, end, out s, out u, out p, out q);
            distance = (p - q).LengthSquared;
            if (distance < best) { best = distance; surface = p; axis = q; bary = new V3(0, 1 - s, s); }
            Segments(c, a, start, end, out s, out u, out p, out q);
            if ((p - q).LengthSquared < best) { surface = p; axis = q; bary = new V3(s, 0, 1 - s); }
        }
    }
}
