using System;

namespace SkirtGuard.Core
{
    public struct V3
    {
        public float X, Y, Z;
        public V3(float x, float y, float z) { X = x; Y = y; Z = z; }
        public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static V3 operator -(V3 a) { return a * -1; }
        public static V3 operator *(V3 a, float s) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        public static V3 operator /(V3 a, float s) { return a * (1 / s); }
        public float LengthSquared { get { return Dot(this, this); } }
        public float Length { get { return (float)Math.Sqrt(LengthSquared); } }
        public bool Finite { get { return !(float.IsNaN(X) || float.IsNaN(Y) || float.IsNaN(Z) || float.IsInfinity(X) || float.IsInfinity(Y) || float.IsInfinity(Z)); } }
        public static float Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
        public static V3 Cross(V3 a, V3 b) { return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X); }
        public V3 Unit(V3 fallback) { float n = Length; return n > 0.000001f ? this / n : fallback; }
        public static V3 Lerp(V3 a, V3 b, float t) { return a + (b - a) * t; }
    }
}
