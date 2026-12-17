namespace SkirtGuard.Core
{
    // The rest pose the garment's springs pull toward, laid over the body.
    //
    // On a seated character the rig's own rest pose for a skirt runs straight
    // through the thighs. Native elasticity and stiffness pull every bone toward
    // that pose on every fixed step - tens of millimetres into the leg - and the
    // contact solver pushes the same distance back out. Hundreds of millimetres
    // of correction a step, and any part of it that is not perfectly repeatable
    // (frame timing, a capped push, a surface sample) is seen as the skirt
    // jiggling on a character who is sitting still.
    //
    // So the springs get a target that is already outside the body. Each node
    // keeps its rest offset from its parent; where that puts it inside a
    // capsule it is pushed out and swung back onto its rest length about the
    // already-draped parent, so a chain bends over a thigh the way cloth does.
    // It is a function of the skeleton alone - never of the particles - so it
    // cannot feed back on itself or drift, and where the rest pose clears the
    // body (standing) it is the rest pose, unchanged.
    public static class Drape
    {
        // rest: rig rest positions; parents: chain parent or -1 (parent index
        // must be lower than the child's); radius: node radius; extra: optional
        // per-capsule clearance laid out [capsule * nodes + node].
        public static void Resolve(V3[] rest, int[] parents, Capsule[] caps, float[] radius, float margin, float[] extra, V3[] output)
        { Resolve(rest, parents, caps, radius, margin, margin, extra, output, null); }
        // deficit, when given: for every [capsule * nodes + node], how far the
        // draped node still sits inside the clearance `contactMargin` asks for.
        // Non-zero only where no position at the node's rest length from its
        // parent is outside the body - a back panel whose waist root is itself
        // inside the hips when she sits. Asking a contact for that clearance
        // anyway is asking it to stretch an inextensible chain, and the two
        // fight every step at the full push cap.
        public static void Resolve(V3[] rest, int[] parents, Capsule[] caps, float[] radius, float margin, float contactMargin, float[] extra, V3[] output, float[] deficit)
        { Resolve(rest, parents, caps, radius, margin, contactMargin, extra, output, deficit, null); }
        // obstacles, when given: more capsules the draped pose must clear (the
        // torso, for a skirt that has fallen over it), with no per-node book-
        // keeping - they are not contacts the solver holds.
        public static void Resolve(V3[] rest, int[] parents, Capsule[] caps, float[] radius, float margin, float contactMargin, float[] extra, V3[] output, float[] deficit, Capsule[] obstacles)
        {
            int n = rest.Length;
            for (int i = 0; i < n; i++)
            {
                int p = i < parents.Length ? parents[i] : -1;
                if (p < 0 || p >= i || !rest[i].Finite || !rest[p].Finite) { output[i] = rest[i]; continue; }
                V3 parent = output[p];
                V3 offset = rest[i] - rest[p];
                float length = offset.Length;
                V3 x = parent + offset;
                for (int pass = 0; pass < 3; pass++)
                {
                    bool moved = false;
                    for (int c = 0; c < caps.Length; c++)
                    {
                        Capsule cap = caps[c];
                        if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                        int slot = c * n + i;
                        float r = cap.Radius + margin + (i < radius.Length ? radius[i] : 0) + (extra != null && slot < extra.Length ? extra[slot] : 0);
                        V3 axis = Geometry.OnSegment(x, cap.A, cap.B);
                        V3 radial = x - axis;
                        if (radial.LengthSquared >= r * r) continue;
                        x = axis + OutsideNormal(parent, cap.A, cap.B, radial) * r;
                        moved = true;
                    }
                    if (obstacles != null)
                        for (int c = 0; c < obstacles.Length; c++)
                        {
                            Capsule cap = obstacles[c];
                            if (cap.Radius <= 0) continue;
                            float r = cap.Radius + margin + (i < radius.Length ? radius[i] : 0);
                            V3 axis = Geometry.OnSegment(x, cap.A, cap.B), radial = x - axis;
                            if (radial.LengthSquared >= r * r) continue;
                            x = axis + OutsideNormal(parent, cap.A, cap.B, radial) * r;
                            moved = true;
                        }
                    // Back onto the rest length, hanging from the draped parent.
                    V3 hang = x - parent; float l = hang.Length;
                    if (length > 1e-6f && l > 1e-7f) x = parent + hang * (length / l);
                    if (!moved) break;
                }
                output[i] = x.Finite ? x : rest[i];
            }
            if (deficit == null) return;
            for (int c = 0; c < caps.Length; c++)
            {
                Capsule cap = caps[c];
                for (int i = 0; i < n; i++)
                {
                    int slot = c * n + i;
                    if (slot >= deficit.Length) continue;
                    deficit[slot] = 0;
                    if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                    float r = cap.Radius + contactMargin + (i < radius.Length ? radius[i] : 0) + (extra != null && slot < extra.Length ? extra[slot] : 0);
                    float d = (output[i] - Geometry.OnSegment(output[i], cap.A, cap.B)).Length;
                    if (d < r) deficit[slot] = r - d;
                }
            }
        }

        // Out of a capsule toward the side its parent hangs from. A radial that
        // already points to that side is kept; one that points away is mirrored
        // across the plane between them. The mirror is continuous - at a right
        // angle it IS the radial - where a hard switch to the parent's side
        // jumps a quarter turn around the leg the moment the angle is crossed.
        // A radial on the wrong side of `side` (unit), mirrored onto it. A radial
        // already on that side is kept; at a right angle the two agree, so the
        // answer never jumps as a node slides around the capsule.
        public static V3 Mirror(V3 radial, V3 side)
        {
            if (radial.LengthSquared < 1e-12f) return side;
            V3 r = radial.Unit(side);
            float along = V3.Dot(r, side);
            if (along >= 0) return r;
            return (r - side * (2f * along)).Unit(side);
        }
        // Which way out of each capsule each draped node lies: the outward
        // radial of the draped position, square to the capsule's axis.
        public static void Sides(V3[] draped, Capsule[] caps, V3[] output)
        {
            int n = draped.Length;
            for (int c = 0; c < caps.Length; c++)
            {
                Capsule cap = caps[c];
                V3 axis = cap.B - cap.A;
                bool line = axis.LengthSquared > 1e-12f;
                if (line) axis = axis.Unit(new V3());
                for (int i = 0; i < n; i++)
                {
                    int slot = c * n + i;
                    if (slot >= output.Length) return;
                    if (cap.Radius <= 0) { output[slot] = new V3(); continue; }
                    V3 radial = draped[i] - Geometry.OnSegment(draped[i], cap.A, cap.B);
                    if (line) radial -= axis * V3.Dot(radial, axis);
                    output[slot] = radial.LengthSquared > 1e-10f ? radial.Unit(new V3()) : new V3();
                }
            }
        }
        // Most Koikatsu skirts have no gravity: a stiff spring holds the hanging
        // shape relative to the hips, so upside down or bent over the skirt
        // stands up off the hips into the backs of the thighs. This bends every
        // rest segment that points upward toward real down - fully when it
        // points straight up, not at all when it is level or hanging - so the
        // pose the springs pull to falls the way cloth does. Segments keep
        // their length; a segment pointing straight up falls outward, away from
        // the garment's centre. Standing, sitting and lying it changes nothing.
        public static void Hang(V3[] rest, int[] parents, V3 down, V3[] output)
        {
            int n = rest.Length; V3 centre = new V3(); int roots = 0;
            for (int i = 0; i < n; i++) if (i >= parents.Length || parents[i] < 0) { centre += rest[i]; roots++; }
            if (roots > 0) centre = centre / roots;
            for (int i = 0; i < n; i++)
            {
                int p = i < parents.Length ? parents[i] : -1;
                if (p < 0 || p >= i || !rest[i].Finite || !rest[p].Finite) { output[i] = rest[i]; continue; }
                V3 offset = rest[i] - rest[p]; float length = offset.Length;
                if (length < 1e-7f) { output[i] = output[p]; continue; }
                V3 dir = offset / length;
                float up = -V3.Dot(dir, down);
                float t = up <= .1f ? 0f : up >= .7f ? 1f : (up - .1f) / .6f;
                float w = t * t * (3f - 2f * t);
                if (w > 0f)
                {
                    V3 axis = V3.Cross(dir, down);
                    if (axis.LengthSquared < 1e-8f)
                    {
                        V3 outward = rest[i] - centre; outward -= down * V3.Dot(outward, down);
                        if (outward.LengthSquared < 1e-10f) outward = new V3(1, 0, 0);
                        axis = V3.Cross(outward.Unit(new V3(1, 0, 0)), down);
                        if (axis.LengthSquared < 1e-8f) axis = V3.Cross(new V3(0, 0, 1), down);
                    }
                    axis = axis.Unit(new V3(1, 0, 0));
                    float angle = (float)System.Math.Acos(System.Math.Max(-1f, System.Math.Min(1f, V3.Dot(dir, down)))) * w;
                    // Rodrigues: dir turned by angle about axis, toward down.
                    float cos = (float)System.Math.Cos(angle), sin = (float)System.Math.Sin(angle);
                    dir = dir * cos + V3.Cross(axis, dir) * sin + axis * (V3.Dot(axis, dir) * (1f - cos));
                }
                output[i] = output[p] + dir * length;
            }
        }

        // A hem point x hanging `length` from pv, turned toward `down` until it
        // points `droopDegrees` below level - by `amount` (0..1) of the way.
        // A hem already at or below that is returned as it is; the length from
        // pv is kept. A hem pointing straight up falls outward, away from
        // `centre`.
        public static V3 Fall(V3 pv, V3 x, float length, float amount, V3 centre, V3 down, float droopDegrees)
        {
            if (amount <= 0f || length < 1e-5f) return x;
            if (amount > 1f) amount = 1f;
            V3 dir = (x - pv).Unit(down);
            double limit = -System.Math.Sin(droopDegrees * System.Math.PI / 180.0);
            float rise = -V3.Dot(dir, down);
            if (rise <= limit) return x;
            V3 axis = V3.Cross(dir, down);
            if (axis.LengthSquared < 1e-8f)
            {
                V3 outward = pv - centre; outward -= down * V3.Dot(outward, down);
                axis = V3.Cross(outward.Unit(new V3(1, 0, 0)), down);
                if (axis.LengthSquared < 1e-8f) axis = V3.Cross(new V3(1, 0, 0), down);
                if (axis.LengthSquared < 1e-8f) axis = V3.Cross(new V3(0, 0, 1), down);
            }
            axis = axis.Unit(new V3(1, 0, 0));
            float angle = (float)((System.Math.Asin(System.Math.Max(-1f, System.Math.Min(1f, rise))) - System.Math.Asin(limit)) * amount);
            float cos = (float)System.Math.Cos(angle), sin = (float)System.Math.Sin(angle);
            dir = dir * cos + V3.Cross(axis, dir) * sin + axis * (V3.Dot(axis, dir) * (1f - cos));
            return pv + dir * length;
        }

        public static V3 OutsideNormal(V3 parent, V3 a, V3 b, V3 radial)
        {
            V3 side = parent - Geometry.OnSegment(parent, a, b);
            V3 axis = b - a;
            if (axis.LengthSquared > 1e-12f) { axis = axis.Unit(new V3()); side -= axis * V3.Dot(side, axis); }
            bool hasSide = side.LengthSquared > 1e-10f;
            if (radial.LengthSquared < 1e-12f) return hasSide ? side.Unit(new V3(0, 0, 1)) : new V3(0, 0, 1);
            V3 r = radial.Unit(new V3(0, 0, 1));
            if (!hasSide) return r;
            V3 s = side.Unit(new V3(0, 0, 1));
            float along = V3.Dot(r, s);
            if (along >= 0) return r;
            return (r - s * (2f * along)).Unit(s);
        }
    }
}
