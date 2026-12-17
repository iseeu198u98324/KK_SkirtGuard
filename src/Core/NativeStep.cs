namespace SkirtGuard.Core
{
    // One particle of a Dynamic Bone chain as the game's own integrator sees it.
    // Rest is the particle's world position in the rig's rest pose; RestLength
    // the rest distance to its parent; FreezeNormal the parent's frozen axis in
    // world space, or zero.
    public struct ChainParticle
    {
        public V3 Position, Previous, Rest, FreezeNormal;
        public float Damping, Elasticity, Stiffness, Inert, Radius, RestLength;
        public int Parent;
    }
    // A Dynamic Bone collider, already placed in world space. A==B is a sphere.
    public struct BodyCollider
    {
        public V3 A, B;
        public float Radius;
        public bool Inside;
    }
    // A line-for-line port of the game's DynamicBone.UpdateParticles1/2 and
    // DynamicBoneCollider.Collide (Koikatsu build). While a
    // garment is protected this is the only integrator that runs on it, so
    // there is one shape authority instead of two fighting over the same
    // bones; the port is kept faithful so an unprotected-looking skirt moves
    // exactly as the game's own would.
    public static class NativeStep
    {
        public static void Integrate(ChainParticle[] p, V3 rootPosition, V3 force, V3 objectMove)
        {
            for (int i = 0; i < p.Length; i++)
            {
                if (p[i].Parent >= 0)
                {
                    V3 velocity = p[i].Position - p[i].Previous;
                    V3 carried = objectMove * p[i].Inert;
                    p[i].Previous = p[i].Position + carried;
                    p[i].Position += velocity * (1f - p[i].Damping) + force + carried;
                }
                else
                {
                    p[i].Previous = p[i].Position;
                    p[i].Position = rootPosition;
                }
            }
        }

        public static void Constrain(ChainParticle[] p, float weight, float objectScale, BodyCollider[] colliders)
        { Constrain(p, weight, objectScale, colliders, null); }
        // held: particles a contact held on the previous solve. For those the
        // stiffness clamp is skipped: it is a hard pull of up to tens of
        // millimetres per step toward a rest pose that, on a seated character,
        // runs through the thigh the contact is holding the cloth on, and the
        // contact then pushes the same distance back every step. Elasticity,
        // gravity, damping, lengths and the game's own colliders still apply.
        public static void Constrain(ChainParticle[] p, float weight, float objectScale, BodyCollider[] colliders, bool[] held)
        { Constrain(p, weight, objectScale, colliders, held, null); }
        // trace, when given: per particle how far [i*5 + k] the step moved it,
        // k 0 inertia+gravity (integrate), 1 elasticity, 2 stiffness, 3 colliders, 4 length.
        public static void Constrain(ChainParticle[] p, float weight, float objectScale, BodyCollider[] colliders, bool[] held, float[] trace)
        {
            for (int i = 1; i < p.Length; i++)
            {
                int parent = p[i].Parent;
                if (parent < 0) continue;
                float restLength = p[i].RestLength;
                float stiffness = 1f + (p[i].Stiffness - 1f) * weight;
                if (stiffness > 0f || p[i].Elasticity > 0f)
                {
                    V3 rest = p[parent].Position + (p[i].Rest - p[parent].Rest);
                    V3 d = rest - p[i].Position;
                    p[i].Position += d * p[i].Elasticity;
                    if (trace != null) trace[i * 5 + 1] = (d * p[i].Elasticity).Length;
                    if (stiffness > 0f && (held == null || i >= held.Length || !held[i]))
                    {
                        d = rest - p[i].Position;
                        float magnitude = d.Length;
                        float limit = restLength * (1f - stiffness) * 2f;
                        if (magnitude > limit) p[i].Position += d * ((magnitude - limit) / magnitude);
                        if (trace != null) trace[i * 5 + 2] = magnitude > limit ? magnitude - limit : 0;
                    }
                }
                if (colliders != null)
                {
                    V3 before = p[i].Position;
                    float particleRadius = p[i].Radius * objectScale;
                    for (int c = 0; c < colliders.Length; c++) Collide(ref p[i].Position, particleRadius, colliders[c]);
                    if (trace != null) trace[i * 5 + 3] = (p[i].Position - before).Length;
                }
                if (p[i].FreezeNormal.LengthSquared > 0f)
                {
                    V3 n = p[i].FreezeNormal;
                    p[i].Position -= n * V3.Dot(n, p[i].Position - p[parent].Position);
                }
                V3 toParent = p[parent].Position - p[i].Position;
                float length = toParent.Length;
                if (length > 0f) p[i].Position += toParent * ((length - restLength) / length);
                if (trace != null && length > 0f) trace[i * 5 + 4] = System.Math.Abs(length - restLength);
            }
        }

        public static void Collide(ref V3 particlePosition, float particleRadius, BodyCollider c)
        {
            if ((c.B - c.A).LengthSquared <= 0f)
            {
                if (c.Inside) InsideSphere(ref particlePosition, particleRadius, c.A, c.Radius);
                else OutsideSphere(ref particlePosition, particleRadius, c.A, c.Radius);
            }
            else if (c.Inside) InsideCapsule(ref particlePosition, particleRadius, c.A, c.B, c.Radius);
            else OutsideCapsule(ref particlePosition, particleRadius, c.A, c.B, c.Radius);
        }

        static void OutsideSphere(ref V3 particlePosition, float particleRadius, V3 sphereCenter, float sphereRadius)
        {
            float r = sphereRadius + particleRadius, r2 = r * r;
            V3 v = particlePosition - sphereCenter;
            float sq = v.LengthSquared;
            if (sq > 0f && sq < r2) particlePosition = sphereCenter + v * (r / (float)System.Math.Sqrt(sq));
        }

        static void InsideSphere(ref V3 particlePosition, float particleRadius, V3 sphereCenter, float sphereRadius)
        {
            // The game adds the particle radius here too; kept as it is.
            float r = sphereRadius + particleRadius, r2 = r * r;
            V3 v = particlePosition - sphereCenter;
            float sq = v.LengthSquared;
            if (sq > r2) particlePosition = sphereCenter + v * (r / (float)System.Math.Sqrt(sq));
        }

        static void OutsideCapsule(ref V3 particlePosition, float particleRadius, V3 p0, V3 p1, float capsuleRadius)
        {
            float r = capsuleRadius + particleRadius, r2 = r * r;
            V3 axis = p1 - p0;
            V3 v = particlePosition - p0;
            float t = V3.Dot(v, axis);
            if (t <= 0f)
            {
                float sq = v.LengthSquared;
                if (sq > 0f && sq < r2) particlePosition = p0 + v * (r / (float)System.Math.Sqrt(sq));
                return;
            }
            float axisSq = axis.LengthSquared;
            if (t >= axisSq)
            {
                v = particlePosition - p1;
                float sq = v.LengthSquared;
                if (sq > 0f && sq < r2) particlePosition = p1 + v * (r / (float)System.Math.Sqrt(sq));
            }
            else if (axisSq > 0f)
            {
                t /= axisSq;
                v -= axis * t;
                float sq = v.LengthSquared;
                if (sq > 0f && sq < r2)
                {
                    float len = (float)System.Math.Sqrt(sq);
                    particlePosition += v * ((r - len) / len);
                }
            }
        }

        static void InsideCapsule(ref V3 particlePosition, float particleRadius, V3 p0, V3 p1, float capsuleRadius)
        {
            float r = capsuleRadius + particleRadius, r2 = r * r;
            V3 axis = p1 - p0;
            V3 v = particlePosition - p0;
            float t = V3.Dot(v, axis);
            if (t <= 0f)
            {
                float sq = v.LengthSquared;
                if (sq > r2) particlePosition = p0 + v * (r / (float)System.Math.Sqrt(sq));
                return;
            }
            float axisSq = axis.LengthSquared;
            if (t >= axisSq)
            {
                v = particlePosition - p1;
                float sq = v.LengthSquared;
                if (sq > r2) particlePosition = p1 + v * (r / (float)System.Math.Sqrt(sq));
            }
            else if (axisSq > 0f)
            {
                t /= axisSq;
                v -= axis * t;
                float sq = v.LengthSquared;
                if (sq > r2)
                {
                    float len = (float)System.Math.Sqrt(sq);
                    particlePosition += v * ((r - len) / len);
                }
            }
        }
    }
}
