using System;
using System.Collections.Generic;
using UnityEngine;

namespace SkirtGuard
{
    // The last step of a frame: the DRAWN cloth is pushed out of the DRAWN body.
    //
    // The bone solver only has a few bones to move, so the cloth between two
    // chains still cuts through a thigh. This pass skins the garment and the
    // hips and legs itself, finds every cloth vertex under the skin, moves it
    // out on the side of the leg it belongs on, spreads that move over the cloth
    // around it so pleats stay pleats, and writes the result back into a private
    // copy of the mesh, in bind space, so the game's own renderer, materials and
    // shadows keep working. Display only: bones and particles never see it, so it
    // cannot make the skirt jiggle.
    internal sealed class ClothPass : IDisposable
    {
        const float Cell = .025f, Reach = .05f;
        float gapSkin = .004f, fade = .12f; int spread = 10; bool cover = true, fast;

        // One garment renderer. Vertices split only by UV or normal are one point.
        sealed class Cloth
        {
            public SkinnedMeshRenderer Renderer;
            public Mesh Original, Copy;
            public Vector3[] Rest, Output;
            public Transform[] Bones;
            public Matrix4x4[] Bind; public float[] Skin;
            public int[] PointOf;            // vertex -> point
            public int Count;                // points
            public int[] B;                  // 4 bones a point
            public float[] W;                // 4 weights a point
            public float[] Rx, Ry, Rz;       // rest
            public float[] Ox, Oy, Oz;       // outward from the garment's centre, in bind space
            public float[] Gap;              // extra clearance that keeps layers apart
            public int[] Start, Near;        // neighbours
            public float[] M;                // 9 a point: the blended skin matrix, without its translation
            public float[] Px, Py, Pz;       // skinned
            public float[] Dx, Dy, Dz, Tx, Ty, Tz;
            public float[] Nx, Ny, Nz, Need; // how far each point must move, and which way
            public bool Moved;
            public float[] Hx, Hy, Hz;       // last frame's move in bind space, so a push glides in and out
            public bool[] Round;             // was carried round a limb last frame
            public bool[] Held;              // the spreading must keep Need along N
            public int[] Wrap;               // 1 + the limb a point is being carried round, or 0
            public float[] Sx, Sy, Sz, High; // the side each point belongs on, and its height over the skin
            public int[] Mid; public float[] Part; // samples between the points: 3 points and 3 weights each, the longer the edge the more of them
        }
        sealed class Limb
        {
            public int Bone; public bool Hip; public Transform A, B;
            public float[] Radius = new float[8]; public float Largest;
            public Vector3 Pa, Axis; public float LengthSq; public Matrix4x4 Skin;
        }

        readonly List<Cloth> cloths = new List<Cloth>();
        readonly List<Limb> limbs = new List<Limb>();
        // Body points of the hips and legs.
        SkinnedMeshRenderer body; Mesh bodyMesh; Transform[] bodyBones; Matrix4x4[] bodyBind, bodySkin; bool[] bodyUsed;
        int bodyCount, pelvis = -1;
        int[] bb; float[] bodyFlat, bw, bx, by, bz, bnx, bny, bnz, wx, wy, wz, wnx, wny, wnz;
        // A grid over the body points, rebuilt every frame.
        int[] cellStart = new int[0], cellItems = new int[0], cellOf = new int[0];
        float minX, minY, minZ; int gx, gy, gz;
        // What the last frame did, for the panel and the tests.
        public int Under, Left; public float Deepest, DeepestLeft;
        public double Ms;
        // Our mesh -> the garment's own, so a test can measure the same frame without the pass.
        internal static readonly Dictionary<Mesh, Mesh> Source = new Dictionary<Mesh, Mesh>();
        public bool Ready { get { return cloths.Count > 0 && bodyCount > 0; } }

        public ClothPass(ChaControl cc, List<Transform> roots)
        {
            foreach (SkinnedMeshRenderer r in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true))
                if (r.name == "o_body_a" && r.sharedMesh != null && r.sharedMesh.isReadable) { body = r; break; }
            if (body == null) return;
            bodyMesh = body.sharedMesh; BindBody();
            HashSet<Transform> skirt = new HashSet<Transform>();
            foreach (Transform root in roots) foreach (Transform below in root.GetComponentsInChildren<Transform>(true)) skirt.Add(below);
            foreach (SkinnedMeshRenderer r in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true))
            {
                if (r == body || r.sharedMesh == null || !r.sharedMesh.isReadable) continue;
                bool any = false;
                foreach (Transform b in r.bones) if (b != null && skirt.Contains(b)) { any = true; break; }
                if (!any) continue;
                try { BindCloth(r, skirt); } catch { Dispose(); throw; }
            }
        }

        static bool IsLeg(string n)
        {
            return n.Contains("thigh") || n.Contains("leg0") || n.Contains("siri") || n.Contains("waist") || n.Contains("hips") || n.Contains("kosi") || n.Contains("kokan");
        }

        void BindBody()
        {
            Mesh mesh = body.sharedMesh; bodyBones = body.bones; bodyBind = mesh.bindposes; bodySkin = new Matrix4x4[bodyBind.Length]; bodyFlat = new float[bodyBind.Length * 12]; bodyUsed = new bool[bodyBind.Length];
            Vector3[] v = mesh.vertices, n = mesh.normals; BoneWeight[] w = mesh.boneWeights;
            bool[] leg = new bool[bodyBind.Length];
            Dictionary<string, int> index = new Dictionary<string, int>();
            for (int i = 0; i < leg.Length && i < bodyBones.Length; i++)
                if (bodyBones[i] != null) { leg[i] = IsLeg(bodyBones[i].name); index[bodyBones[i].name] = i; }
            for (int i = 0; i < leg.Length && i < bodyBones.Length; i++) if (bodyBones[i] != null && (bodyBones[i].name.Contains("Vagina") || bodyBones[i].name.Contains("_ana"))) leg[i] = false;
            Dictionary<Vector3, int> seen = new Dictionary<Vector3, int>();
            List<int> keep = new List<int>(); List<Vector3> normal = new List<Vector3>();
            for (int i = 0; i < v.Length && i < w.Length; i++)
            {
                float s = (leg[w[i].boneIndex0] ? w[i].weight0 : 0) + (leg[w[i].boneIndex1] ? w[i].weight1 : 0) + (leg[w[i].boneIndex2] ? w[i].weight2 : 0) + (leg[w[i].boneIndex3] ? w[i].weight3 : 0);
                if (s < .5f) continue;
                int at; Vector3 cell = new Vector3(Mathf.Round(v[i].x / .007f), Mathf.Round(v[i].y / .007f), Mathf.Round(v[i].z / .007f));
                if (seen.TryGetValue(cell, out at)) { if (Vector3.Dot(normal[at], n[i]) > 0) normal[at] += n[i]; continue; }
                seen.Add(cell, keep.Count); keep.Add(i); normal.Add(n[i]);
            }
            bodyCount = keep.Count;
            bb = new int[bodyCount * 4]; bw = new float[bodyCount * 4];
            bx = new float[bodyCount]; by = new float[bodyCount]; bz = new float[bodyCount]; bnx = new float[bodyCount]; bny = new float[bodyCount]; bnz = new float[bodyCount];
            wx = new float[bodyCount]; wy = new float[bodyCount]; wz = new float[bodyCount]; wnx = new float[bodyCount]; wny = new float[bodyCount]; wnz = new float[bodyCount];
            cellOf = new int[bodyCount]; cellItems = new int[bodyCount];
            for (int k = 0; k < bodyCount; k++)
            {
                int i = keep[k]; Vector3 nn = normal[k].normalized;
                bx[k] = v[i].x; by[k] = v[i].y; bz[k] = v[i].z; bnx[k] = nn.x; bny[k] = nn.y; bnz[k] = nn.z;
                Weights(w[i], bb, bw, k);
                for (int j = 0; j < 4; j++) if (bw[k * 4 + j] > 0) bodyUsed[bb[k * 4 + j]] = true;
            }
            foreach (string name in new[] { "cf_s_waist02", "cf_s_waist01", "cf_j_waist02", "cf_j_hips" }) if (pelvis < 0 && index.ContainsKey(name)) pelvis = index[name];
            if (pelvis < 0) pelvis = bb[0];
            bodyUsed[pelvis] = true;
            foreach (string side in new[] { "L", "R" })
            {
                AddLimb(index, new[] { "cf_s_thigh02_", "cf_s_thigh01_", "cf_s_thigh03_" }, side, "cf_j_thigh00_", "cf_j_leg01_");
                AddLimb(index, new[] { "cf_s_leg01_", "cf_s_leg02_" }, side, "cf_j_leg01_", "cf_j_leg03_");
            }
        }

        void AddLimb(Dictionary<string, int> index, string[] skins, string side, string from, string to)
        {
            Limb limb = new Limb { Bone = -1, Hip = from.Contains("thigh") };
            foreach (string s in skins) if (limb.Bone < 0 && index.ContainsKey(s + side)) limb.Bone = index[s + side];
            Transform root = body.transform; while (root.parent != null && root.GetComponent<ChaControl>() == null) root = root.parent;
            foreach (Transform t in root.GetComponentsInChildren<Transform>(true)) { if (t.name == from + side) limb.A = t; if (t.name == to + side) limb.B = t; }
            if (limb.Bone < 0 || limb.A == null || limb.B == null) return;
            bodyUsed[limb.Bone] = true; limbs.Add(limb);
        }

        static void Weights(BoneWeight w, int[] b, float[] f, int k)
        {
            k *= 4;
            b[k] = w.boneIndex0; b[k + 1] = w.boneIndex1; b[k + 2] = w.boneIndex2; b[k + 3] = w.boneIndex3;
            float sum = w.weight0 + w.weight1 + w.weight2 + w.weight3; if (sum < 1e-6f) sum = 1;
            f[k] = w.weight0 / sum; f[k + 1] = w.weight1 / sum; f[k + 2] = w.weight2 / sum; f[k + 3] = w.weight3 / sum;
        }

        void BindCloth(SkinnedMeshRenderer r, HashSet<Transform> skirt)
        {
            Mesh mesh = r.sharedMesh; Vector3[] v = mesh.vertices; BoneWeight[] w = mesh.boneWeights;
            if (w.Length != v.Length || v.Length == 0) return;
            Cloth c = new Cloth { Renderer = r, Original = mesh, Rest = v, Output = (Vector3[])v.Clone(), Bones = r.bones, Bind = mesh.bindposes, PointOf = new int[v.Length] };
            c.Skin = new float[c.Bind.Length * 12];
            bool[] own = new bool[c.Bind.Length];
            for (int i = 0; i < own.Length && i < c.Bones.Length; i++) own[i] = c.Bones[i] != null && skirt.Contains(c.Bones[i]);
            Dictionary<Vector3, int> seen = new Dictionary<Vector3, int>(); List<int> first = new List<int>();
            for (int i = 0; i < v.Length; i++)
            {
                // The part that hangs on the skirt bones. The bodice of a dress is not skirt.
                float s = (own[w[i].boneIndex0] ? w[i].weight0 : 0) + (own[w[i].boneIndex1] ? w[i].weight1 : 0) + (own[w[i].boneIndex2] ? w[i].weight2 : 0) + (own[w[i].boneIndex3] ? w[i].weight3 : 0);
                if (s < .02f) { c.PointOf[i] = -1; continue; }
                int at;
                if (!seen.TryGetValue(v[i], out at)) { at = first.Count; seen.Add(v[i], at); first.Add(i); }
                c.PointOf[i] = at;
            }
            int n = c.Count = first.Count;
            if (n < 12) return;
            c.B = new int[n * 4]; c.W = new float[n * 4]; c.M = new float[n * 9];
            c.Rx = new float[n]; c.Ry = new float[n]; c.Rz = new float[n]; c.Ox = new float[n]; c.Oy = new float[n]; c.Oz = new float[n];
            c.Px = new float[n]; c.Py = new float[n]; c.Pz = new float[n]; c.Dx = new float[n]; c.Dy = new float[n]; c.Dz = new float[n];
            c.Tx = new float[n]; c.Ty = new float[n]; c.Tz = new float[n]; c.Nx = new float[n]; c.Ny = new float[n]; c.Nz = new float[n]; c.Need = new float[n]; c.Gap = new float[n];
            c.Hx = new float[n]; c.Hy = new float[n]; c.Hz = new float[n]; c.Sx = new float[n]; c.Sy = new float[n]; c.Sz = new float[n]; c.High = new float[n]; c.Wrap = new int[n]; c.Held = new bool[n]; c.Round = new bool[n];
            // Bind space is the character standing: the garment hangs round the Y axis.
            float cz = 0; for (int k = 0; k < n; k++) cz += v[first[k]].z; cz /= n;
            for (int k = 0; k < n; k++)
            {
                Vector3 p = v[first[k]], o = new Vector3(p.x, 0, p.z - cz).normalized;
                c.Rx[k] = p.x; c.Ry[k] = p.y; c.Rz[k] = p.z; c.Ox[k] = o.x; c.Oy[k] = o.y; c.Oz[k] = o.z; Weights(w[first[k]], c.B, c.W, k);
            }
            Layers(c, cz); int[] tri = mesh.triangles; Neighbours(c, tri); Middles(c, tri);
            c.Copy = UnityEngine.Object.Instantiate(mesh); c.Copy.name = mesh.name + " (SkirtGuard)"; c.Copy.MarkDynamic();
            r.sharedMesh = c.Copy; cloths.Add(c); Source[c.Copy] = mesh;
        }

        // Cloth that hangs outside other cloth keeps a little of that distance when both are pushed onto the same skin.
        static void Layers(Cloth c, float cz)
        {
            Dictionary<long, float> inner = new Dictionary<long, float>(); long[] key = new long[c.Count]; float[] radius = new float[c.Count];
            for (int i = 0; i < c.Count; i++)
            {
                float x = c.Rx[i], z = c.Rz[i] - cz; radius[i] = Mathf.Sqrt(x * x + z * z);
                key[i] = ((long)Mathf.FloorToInt((Mathf.Atan2(x, z) + Mathf.PI) * 8f) << 32) | (uint)(Mathf.FloorToInt(c.Ry[i] / .03f) + 100000);
                float r; if (!inner.TryGetValue(key[i], out r) || radius[i] < r) inner[key[i]] = radius[i];
            }
            for (int i = 0; i < c.Count; i++) c.Gap[i] = Mathf.Min(.006f, (radius[i] - inner[key[i]]) * .25f);
        }

        // Edges of the mesh, plus the closest points of other layers so an underskirt and the skirt over it move together.
        static void Neighbours(Cloth c, int[] tri)
        {
            List<int>[] near = new List<int>[c.Count];
            for (int i = 0; i < near.Length; i++) near[i] = new List<int>(8);
            for (int t = 0; t + 2 < tri.Length; t += 3)
                for (int e = 0; e < 3; e++)
                {
                    int a = c.PointOf[tri[t + e]], b = c.PointOf[tri[t + (e + 1) % 3]];
                    if (a < 0 || b < 0 || a == b) continue;
                    if (!near[a].Contains(b)) near[a].Add(b); if (!near[b].Contains(a)) near[b].Add(a);
                }
            const float cell = .015f; Dictionary<long, List<int>> grid = new Dictionary<long, List<int>>();
            Func<int, int, int, long> key = delegate(int x, int y, int z) { return ((long)(x + 4096) << 40) | ((long)(y + 4096) << 20) | (uint)(z + 4096); };
            for (int i = 0; i < c.Count; i++)
            {
                long k = key(Mathf.FloorToInt(c.Rx[i] / cell), Mathf.FloorToInt(c.Ry[i] / cell), Mathf.FloorToInt(c.Rz[i] / cell));
                List<int> list; if (!grid.TryGetValue(k, out list)) grid[k] = list = new List<int>(); list.Add(i);
            }
            for (int i = 0; i < c.Count; i++)
            {
                int best = -1; float bd = cell * cell; int x = Mathf.FloorToInt(c.Rx[i] / cell), y = Mathf.FloorToInt(c.Ry[i] / cell), z = Mathf.FloorToInt(c.Rz[i] / cell);
                for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int d = -1; d <= 1; d++)
                {
                    List<int> list; if (!grid.TryGetValue(key(x + a, y + b, z + d), out list)) continue;
                    foreach (int j in list)
                    {
                        if (j == i || near[i].Contains(j)) continue;
                        float ex = c.Rx[i] - c.Rx[j], ey = c.Ry[i] - c.Ry[j], ez = c.Rz[i] - c.Rz[j], q = ex * ex + ey * ey + ez * ez;
                        if (q < bd) { bd = q; best = j; }
                    }
                }
                if (best >= 0) { near[i].Add(best); if (!near[best].Contains(i)) near[best].Add(i); }
            }
            c.Start = new int[c.Count + 1]; int total = 0;
            for (int i = 0; i < c.Count; i++) { c.Start[i] = total; total += near[i].Count; }
            c.Start[c.Count] = total; c.Near = new int[total];
            for (int i = 0; i < c.Count; i++) near[i].CopyTo(c.Near, c.Start[i]);
        }

        // A long edge between two points outside a round thigh still cuts through it.
        delegate void AddSample(int a, int b, int d, float u, float v, float w);
        static void Middles(Cloth c, int[] tri)
        {
            const float Long = .012f, Longer = .022f; HashSet<long> seen = new HashSet<long>(); List<int> mid = new List<int>(); List<float> part = new List<float>();
            AddSample add = delegate(int a, int b, int d, float u, float v, float w) { mid.Add(a); mid.Add(b); mid.Add(d); part.Add(u); part.Add(v); part.Add(w); };
            for (int t = 0; t + 2 < tri.Length; t += 3)
            {
                float longest = 0; int p = c.PointOf[tri[t]], q = c.PointOf[tri[t + 1]], r = c.PointOf[tri[t + 2]];
                if (p < 0 || q < 0 || r < 0 || p == q || q == r || r == p) continue;
                for (int e = 0; e < 3; e++)
                {
                    int a = e == 0 ? p : e == 1 ? q : r, b = e == 0 ? q : e == 1 ? r : p;
                    float x = c.Rx[a] - c.Rx[b], y = c.Ry[a] - c.Ry[b], z = c.Rz[a] - c.Rz[b], l = Mathf.Sqrt(x * x + y * y + z * z); longest = Mathf.Max(longest, l);
                    if (l < Long || !seen.Add(((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b))) continue;
                    add(a, b, a, .5f, .5f, 0); if (l > Longer) { add(a, b, a, .75f, .25f, 0); add(a, b, a, .25f, .75f, 0); }
                }
                if (longest > Long) add(p, q, r, 1f / 3, 1f / 3, 1f / 3);
                if (longest > Longer) { add(p, q, r, .6f, .2f, .2f); add(p, q, r, .2f, .6f, .2f); add(p, q, r, .2f, .2f, .6f); }
            }
            c.Part = part.ToArray();
            c.Mid = mid.ToArray();
        }

        // Something else gave the renderer another mesh (an outfit edit, another plugin): bind again.
        public bool Stale
        {
            get
            {
                if (body == null) return bodyCount > 0;
                if (body.sharedMesh != bodyMesh) return true; // another body was put on
                foreach (Cloth c in cloths) if (c.Renderer == null || c.Renderer.sharedMesh != c.Copy) return true;
                return false;
            }
        }

        public void Run()
        {
            if (!Ready) return;
            float margin = gapSkin = Tuning.SkinGap.Value * .001f; spread = Tuning.Softness.Value * 2; fade = .6f / Tuning.DropSpeed.Value; cover = Tuning.CoverLegs.Value; fast = Tuning.FastMode.Value;
            long from = System.Diagnostics.Stopwatch.GetTimestamp();
            SkinBody();
            Under = Left = 0; Deepest = DeepestLeft = 0;
            foreach (Cloth c in cloths)
            {
                if (c.Renderer == null || !c.Renderer.enabled || !c.Renderer.gameObject.activeInHierarchy) continue;
                SkinCloth(c);
                bool any = Carry(c, (float)Math.Exp(-Math.Min(.1f, Time.deltaTime) / fade), Math.Min(.1f, Time.deltaTime) * .5f);
                // Out of the skin, spread, and out again: the spreading can put a point back under.
                for (int round = 0; round < 3; round++)
                {
                    int hits = Push(c, margin, round == 0); if (!fast) hits += PushMiddles(c, margin);
                    if (hits == 0) break;
                    any = true;
                    if (round < 2) Smooth(c, round == 0 ? spread : Math.Min(3, spread));
                }
                Write(c, any);
            }
            Ms += ((System.Diagnostics.Stopwatch.GetTimestamp() - from) * 1000.0 / System.Diagnostics.Stopwatch.Frequency - Ms) * .05;
        }

        // Start from last frame's move, fading: cloth glides back instead of dropping. The fade is slower than the skin
        // search is deep, so a point never falls far enough into a leg to come out on another side.
        bool Carry(Cloth c, float keep, float most)
        {
            bool any = false;
            for (int i = 0; i < c.Count; i++) if (!cover || !Around(c, i, out c.Tx[i], out c.Ty[i], out c.Tz[i])) c.Wrap[i] = 0;
            // One point going round a limb alone is a spike: it needs its neighbours with it.
            for (int i = 0; i < c.Count; i++)
            {
                if (c.Wrap[i] == 0) continue; int with = 0, all = c.Start[i + 1] - c.Start[i];
                for (int k = c.Start[i]; k < c.Start[i + 1]; k++) if (c.Wrap[c.Near[k]] != 0) with++;
                if (with * 4 < all * (c.Round[i] ? 1 : 2)) c.Wrap[i] = -c.Wrap[i];
            }
            for (int i = 0; i < c.Count; i++)
            {
                if (c.Wrap[i] < 0) c.Wrap[i] = 0;
                float x = 0, y = 0, z = 0;
                if (c.Moved)
                {
                    float hx = c.Hx[i], hy = c.Hy[i], hz = c.Hz[i]; int o = i * 9; float[] M = c.M;
                    x = M[o] * hx + M[o + 1] * hy + M[o + 2] * hz; y = M[o + 3] * hx + M[o + 4] * hy + M[o + 5] * hz; z = M[o + 6] * hx + M[o + 7] * hy + M[o + 8] * hz;
                    float l = (float)Math.Sqrt(x * x + y * y + z * z), k = l < 1e-5f ? 0 : c.Wrap[i] > 0 || Inside(c, i) ? Math.Max(keep, 1 - most / l) : keep; x *= k; y *= k; z *= k;
                }
                if (c.Wrap[i] > 0) { float f = c.Round[i] ? .35f : 1f; x += (c.Tx[i] - x) * f; y += (c.Ty[i] - y) * f; z += (c.Tz[i] - z) * f; }
                c.Round[i] = c.Wrap[i] > 0;
                c.Dx[i] = x; c.Dy[i] = y; c.Dz[i] = z; if (x != 0 || y != 0 || z != 0) any = true;
            }
            return any;
        }

        // Would this point be in the body without us? If not, the push on it is a leftover and may go at once.
        bool Inside(Cloth c, int i)
        {
            // No wanted side: the nearest skin, whichever way it faces.
            int hit; float height; return Skin(c.Px[i], c.Py[i], c.Pz[i], 0, 0, 0, 2, out hit, out height) && height < gapSkin;
        }

        // Which way is outward for this point on this limb, square to the limb. False when there is no such way.
        static bool Outward(Cloth c, int i, Limb m, Matrix4x4 f, out float sx, out float sy, out float sz)
        {
            float ox = c.Ox[i], oy = c.Oy[i], oz = c.Oz[i];
            sx = f.m00 * ox + f.m01 * oy + f.m02 * oz; sy = f.m10 * ox + f.m11 * oy + f.m12 * oz; sz = f.m20 * ox + f.m21 * oy + f.m22 * oz;
            if (m != null) { float along = (sx * m.Axis.x + sy * m.Axis.y + sz * m.Axis.z) / m.LengthSq; sx -= m.Axis.x * along; sy -= m.Axis.y * along; sz -= m.Axis.z * along; }
            float l = (float)Math.Sqrt(sx * sx + sy * sy + sz * sz); if (l < 1e-5f) return false; sx /= l; sy /= l; sz /= l; return true;
        }

        // Cloth on the far side of a limb from where it belongs: the limb went through it. Gives the move that takes it back
        // over. It starts late and stops late, so a point near the edge does not change its mind every frame.
        bool Around(Cloth c, int i, out float tx, out float ty, out float tz)
        {
            tx = ty = tz = 0; float x = c.Px[i], y = c.Py[i], z = c.Pz[i]; int held = c.Wrap[i]; c.Wrap[i] = 0;
            for (int l = 0; l < limbs.Count; l++)
            {
                bool mine = held == l + 1; if (held > 0 && !mine) continue;
                Limb m = limbs[l]; float dx = x - m.Pa.x, dy = y - m.Pa.y, dz = z - m.Pa.z, t = (dx * m.Axis.x + dy * m.Axis.y + dz * m.Axis.z) / m.LengthSq, from = m.Hip ? mine ? .12f : .2f : mine ? -.2f : -.14f;
                if (t < from || t > (mine ? 1.2f : 1.14f)) continue;
                dx -= m.Axis.x * t; dy -= m.Axis.y * t; dz -= m.Axis.z * t;
                float thick = m.Radius[Math.Max(0, Math.Min(7, (int)(t * 8)))], d = (float)Math.Sqrt(dx * dx + dy * dy + dz * dz); if (d > thick * (mine ? 1.5f : 1.15f)) continue;
                float sx, sy, sz; if (!Outward(c, i, m, m.Skin, out sx, out sy, out sz)) continue;
                float dot = dx * sx + dy * sy + dz * sz; if (dot > thick * (mine ? .1f : -.25f)) continue;
                // Mirror it to the right side, at the skin.
                float ux = dx - (dot < 0 ? 2 * dot * sx : 0), uy = dy - (dot < 0 ? 2 * dot * sy : 0), uz = dz - (dot < 0 ? 2 * dot * sz : 0), blend = Math.Min(1f, d / thick);
                float ul = (float)Math.Sqrt(ux * ux + uy * uy + uz * uz); if (ul > 1e-6f) { ux = ux / ul * blend + sx * (1 - blend); uy = uy / ul * blend + sy * (1 - blend); uz = uz / ul * blend + sz * (1 - blend); } else { ux = sx; uy = sy; uz = sz; }
                ul = (float)Math.Sqrt(ux * ux + uy * uy + uz * uz); if (ul < 1e-5f) { ux = sx; uy = sy; uz = sz; ul = 1; } ux /= ul; uy /= ul; uz /= ul;
                float qx = x - dx + ux * thick, qy = y - dy + uy * thick, qz = z - dz + uz * thick, height; int hit;
                if (Skin(qx, qy, qz, ux, uy, uz, 2, out hit, out height)) { float back = c.Gap[i] + gapSkin - height; qx += wnx[hit] * back; qy += wny[hit] * back; qz += wnz[hit] * back; }
                tx = qx - x; ty = qy - y; tz = qz - z; c.Wrap[i] = l + 1; return true;
            }
            return false;
        }

        int PushMiddles(Cloth c, float margin)
        {
            int hits = 0; int[] mid = c.Mid; float[] part = c.Part; float gap = margin * .5f;
            for (int m = 0; m < mid.Length; m += 3)
            {
                int a = mid[m], b = mid[m + 1], d = mid[m + 2];
                float low = Math.Min(c.High[a], Math.Min(c.High[b], c.High[d])); if (low > .035f) continue;
                // An edge can only dip under a round limb by its length squared over eight radii.
                float ax = c.Px[a] + c.Dx[a] - c.Px[b] - c.Dx[b], ay = c.Py[a] + c.Dy[a] - c.Py[b] - c.Dy[b], az = c.Pz[a] + c.Dz[a] - c.Pz[b] - c.Dz[b], far = ax * ax + ay * ay + az * az;
                if (d != a) { ax = c.Px[a] + c.Dx[a] - c.Px[d] - c.Dx[d]; ay = c.Py[a] + c.Dy[a] - c.Py[d] - c.Dy[d]; az = c.Pz[a] + c.Dz[a] - c.Pz[d] - c.Dz[d]; far = Math.Max(far, ax * ax + ay * ay + az * az); }
                if (low > gap + .005f + far * 3.5f) continue;
                float u = part[m], v = part[m + 1], w = part[m + 2];
                float x = (c.Px[a] + c.Dx[a]) * u + (c.Px[b] + c.Dx[b]) * v + (c.Px[d] + c.Dx[d]) * w, y = (c.Py[a] + c.Dy[a]) * u + (c.Py[b] + c.Dy[b]) * v + (c.Py[d] + c.Dy[d]) * w, z = (c.Pz[a] + c.Dz[a]) * u + (c.Pz[b] + c.Dz[b]) * v + (c.Pz[d] + c.Dz[d]) * w;
                float sx = c.Sx[a] * u + c.Sx[b] * v + c.Sx[d] * w, sy = c.Sy[a] * u + c.Sy[b] * v + c.Sy[d] * w, sz = c.Sz[a] * u + c.Sz[b] * v + c.Sz[d] * w, l = (float)Math.Sqrt(sx * sx + sy * sy + sz * sz); if (l < 1e-5f) continue;
                int hit; float height; if (!Skin(x, y, z, sx / l, sy / l, sz / l, 1, out hit, out height) || height >= gap || height < -Reach) continue;
                float ex = x - wx[hit], ey = y - wy[hit], ez = z - wz[hit]; if (ex * ex + ey * ey + ez * ez - height * height > Cell * Cell) continue;
                float by = (gap - height) / (u * u + v * v + w * w);
                Shift(c, a, hit, by * u); Shift(c, b, hit, by * v); if (w > 0) Shift(c, d, hit, by * w); hits++;
            }
            return hits;
        }

        void Shift(Cloth c, int i, int hit, float by)
        {
            float nx = wnx[hit], ny = wny[hit], nz = wnz[hit]; c.Dx[i] += nx * by; c.Dy[i] += ny * by; c.Dz[i] += nz * by;
            c.Nx[i] = nx; c.Ny[i] = ny; c.Nz[i] = nz; c.Held[i] = true; c.Need[i] = c.Dx[i] * nx + c.Dy[i] * ny + c.Dz[i] * nz;
        }

        void SkinBody()
        {
            for (int i = 0; i < bodySkin.Length; i++) if (bodyUsed[i] && bodyBones[i] != null) { bodySkin[i] = bodyBones[i].localToWorldMatrix * bodyBind[i]; Flat(bodySkin[i], bodyFlat, i); }
            float[] f = bodyFlat;
            float ax = 1e9f, ay = 1e9f, az = 1e9f, cx = -1e9f, cy = -1e9f, cz = -1e9f;
            for (int k = 0; k < bodyCount; k++)
            {
                float x = bx[k], y = by[k], z = bz[k], nx = bnx[k], ny = bny[k], nz = bnz[k], px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0;
                for (int j = k * 4, e = j + 4; j < e; j++)
                {
                    float w = bw[j]; if (w <= 0) continue;
                    int m = bb[j] * 12; float a = f[m], b = f[m + 1], c = f[m + 2], d = f[m + 4], g = f[m + 5], h = f[m + 6], i = f[m + 8], o = f[m + 9], q = f[m + 10];
                    px += w * (a * x + b * y + c * z + f[m + 3]); py += w * (d * x + g * y + h * z + f[m + 7]); pz += w * (i * x + o * y + q * z + f[m + 11]);
                    qx += w * (a * nx + b * ny + c * nz); qy += w * (d * nx + g * ny + h * nz); qz += w * (i * nx + o * ny + q * nz);
                }
                float l = (float)Math.Sqrt(qx * qx + qy * qy + qz * qz); if (l < 1e-9f) l = 1;
                wx[k] = px; wy[k] = py; wz[k] = pz; wnx[k] = qx / l; wny[k] = qy / l; wnz[k] = qz / l;
                if (px < ax) ax = px; if (py < ay) ay = py; if (pz < az) az = pz; if (px > cx) cx = px; if (py > cy) cy = py; if (pz > cz) cz = pz;
            }
            minX = ax; minY = ay; minZ = az;
            gx = Math.Min(96, (int)((cx - ax) / Cell) + 1); gy = Math.Min(96, (int)((cy - ay) / Cell) + 1); gz = Math.Min(96, (int)((cz - az) / Cell) + 1);
            int cells = gx * gy * gz;
            if (cellStart.Length < cells + 1) cellStart = new int[cells + 1]; else Array.Clear(cellStart, 0, cells + 1);
            for (int k = 0; k < bodyCount; k++)
            {
                int i = Math.Min(gx - 1, (int)((wx[k] - ax) / Cell)), j = Math.Min(gy - 1, (int)((wy[k] - ay) / Cell)), l = Math.Min(gz - 1, (int)((wz[k] - az) / Cell));
                cellOf[k] = (i * gy + j) * gz + l; cellStart[cellOf[k]]++;
            }
            int sum = 0; for (int i = 0; i <= cells; i++) { int n = i < cells ? cellStart[i] : 0; sum += n; cellStart[i] = sum; }
            for (int k = bodyCount - 1; k >= 0; k--) cellItems[--cellStart[cellOf[k]]] = k;
            foreach (Limb limb in limbs)
            {
                limb.Pa = limb.A.position; limb.Axis = limb.B.position - limb.Pa; limb.LengthSq = Mathf.Max(1e-8f, limb.Axis.sqrMagnitude); limb.Skin = bodySkin[limb.Bone];
                if (limb.Largest <= 0) Measure(limb);
            }
        }

        // How thick the limb is along its length, from the skin around it.
        void Measure(Limb limb)
        {
            for (int k = 0; k < bodyCount; k++)
            {
                bool mine = false; string want = bodyBones[limb.Bone].name; char side = want[want.Length - 1]; string part = want.Contains("thigh") ? "thigh" : "leg";
                for (int j = k * 4; j < k * 4 + 4; j++) if (bw[j] > .4f && bodyBones[bb[j]] != null) { string n = bodyBones[bb[j]].name; if (n.Contains(part) && n[n.Length - 1] == side) mine = true; }
                if (!mine) continue;
                Vector3 d = new Vector3(wx[k], wy[k], wz[k]) - limb.Pa; float t = Vector3.Dot(d, limb.Axis) / limb.LengthSq; if (t < 0 || t > 1) continue;
                float r = (d - limb.Axis * t).magnitude; int at = Math.Min(7, (int)(t * 8)); if (r > limb.Radius[at]) limb.Radius[at] = r;
            }
            foreach (float r in limb.Radius) limb.Largest = Mathf.Max(limb.Largest, r);
            for (int i = 0; i < 8; i++) if (limb.Radius[i] <= 0) limb.Radius[i] = limb.Largest;
            if (limb.Largest <= 0) limb.Largest = 1e-4f;
        }

        // 12 floats a bone: reading them is much cheaper here than copying a Matrix4x4 for every weight.
        static void Flat(Matrix4x4 m, float[] f, int i)
        {
            i *= 12; f[i] = m.m00; f[i + 1] = m.m01; f[i + 2] = m.m02; f[i + 3] = m.m03; f[i + 4] = m.m10; f[i + 5] = m.m11; f[i + 6] = m.m12; f[i + 7] = m.m13; f[i + 8] = m.m20; f[i + 9] = m.m21; f[i + 10] = m.m22; f[i + 11] = m.m23;
        }

        static void SkinCloth(Cloth c)
        {
            for (int i = 0; i < c.Bind.Length; i++) if (i < c.Bones.Length && c.Bones[i] != null) Flat(c.Bones[i].localToWorldMatrix * c.Bind[i], c.Skin, i);
            float[] s = c.Skin;
            for (int k = 0; k < c.Count; k++)
            {
                float a = 0, b = 0, d = 0, e = 0, f = 0, g = 0, h = 0, i = 0, j = 0, tx = 0, ty = 0, tz = 0;
                for (int q = k * 4, end = q + 4; q < end; q++)
                {
                    float w = c.W[q]; if (w <= 0) continue;
                    int m = c.B[q] * 12;
                    a += w * s[m]; b += w * s[m + 1]; d += w * s[m + 2]; tx += w * s[m + 3]; e += w * s[m + 4]; f += w * s[m + 5]; g += w * s[m + 6]; ty += w * s[m + 7]; h += w * s[m + 8]; i += w * s[m + 9]; j += w * s[m + 10]; tz += w * s[m + 11];
                }
                int o = k * 9; float[] M = c.M; M[o] = a; M[o + 1] = b; M[o + 2] = d; M[o + 3] = e; M[o + 4] = f; M[o + 5] = g; M[o + 6] = h; M[o + 7] = i; M[o + 8] = j;
                float x = c.Rx[k], y = c.Ry[k], z = c.Rz[k];
                c.Px[k] = a * x + b * y + d * z + tx; c.Py[k] = e * x + f * y + g * z + ty; c.Pz[k] = h * x + i * y + j * z + tz;
            }
        }

        // The closest skin point that faces the wanted way, as a plane. False when there is none within `rings` cells.
        bool Skin(float x, float y, float z, float sx, float sy, float sz, int rings, out int hit, out float height)
        {
            hit = -1; height = 0; float best = 1e9f;
            int ci = (int)Math.Floor((x - minX) / Cell), cj = (int)Math.Floor((y - minY) / Cell), cl = (int)Math.Floor((z - minZ) / Cell);
            if (ci < -rings || cj < -rings || cl < -rings || ci >= gx + rings || cj >= gy + rings || cl >= gz + rings) return false;
            int i0 = Math.Max(0, ci - rings), i1 = Math.Min(gx - 1, ci + rings), j0 = Math.Max(0, cj - rings), j1 = Math.Min(gy - 1, cj + rings), l0 = Math.Max(0, cl - rings), l1 = Math.Min(gz - 1, cl + rings);
            for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++)
            {
                int row = (i * gy + j) * gz;
                for (int s = cellStart[row + l0], e = cellStart[row + l1 + 1]; s < e; s++)
                {
                    int k = cellItems[s]; float dx = x - wx[k], dy = y - wy[k], dz = z - wz[k], q = dx * dx + dy * dy + dz * dz;
                    if (q >= best || wnx[k] * sx + wny[k] * sy + wnz[k] * sz < -.15f) continue;
                    best = q; hit = k;
                }
            }
            if (hit < 0) return false;
            height = (x - wx[hit]) * wnx[hit] + (y - wy[hit]) * wny[hit] + (z - wz[hit]) * wnz[hit];
            return true;
        }

        int Push(Cloth c, float margin, bool first)
        {
            int hits = 0; Matrix4x4 hip = bodySkin[pelvis];
            for (int i = 0; i < c.Count; i++)
            {
                float x = c.Px[i] + c.Dx[i], y = c.Py[i] + c.Dy[i], z = c.Pz[i] + c.Dz[i], gap = margin + c.Gap[i];
                c.Need[i] = 0; c.Held[i] = false; c.High[i] = 1e9f;
                // Which limb is it at, and is it deeper than the skin search can see?
                Limb at = null; float close = 1.5f, axisX = 0, axisY = 0, axisZ = 0, rx = 0, ry = 0, rz = 0, thick = 0;
                for (int l = 0; l < limbs.Count; l++)
                {
                    Limb m = limbs[l]; float dx = x - m.Pa.x, dy = y - m.Pa.y, dz = z - m.Pa.z, t = (dx * m.Axis.x + dy * m.Axis.y + dz * m.Axis.z) / m.LengthSq;
                    if (t < (m.Hip ? 0 : -.14f) || t > 1.14f) continue;
                    dx -= m.Axis.x * t; dy -= m.Axis.y * t; dz -= m.Axis.z * t;
                    float radius = m.Radius[Math.Max(0, Math.Min(7, (int)(t * 8)))], d = (float)Math.Sqrt(dx * dx + dy * dy + dz * dz) / radius;
                    if (d >= close) continue;
                    close = d; at = m; rx = dx; ry = dy; rz = dz; thick = radius; axisX = x - dx; axisY = y - dy; axisZ = z - dz;
                }
                // The side this cloth belongs on: outward from the garment when standing, carried along by the limb.
                float sx, sy, sz; if (!Outward(c, i, at, at != null ? at.Skin : hip, out sx, out sy, out sz)) continue;
                c.Sx[i] = sx; c.Sy[i] = sy; c.Sz[i] = sz;
                int hit; float height; float gone = 0, nx = 0, ny = 0, nz = 0; bool found = Skin(x, y, z, sx, sy, sz, 1, out hit, out height);
                // The limb radius is the widest of its slice, so "closer than that" can still be well outside the skin: look further before calling it deep.
                if (!found && at != null && close < 1f) found = Skin(x, y, z, sx, sy, sz, 3, out hit, out height);
                if (found) c.High[i] = height;
                if (at != null && close < 1f && (!found || height < -Cell))
                {
                    // Deep in the limb: go out on the right side along the limb's own radial, then settle on the skin there.
                    float d = close * thick, ux = d > 1e-6f ? rx / d : sx, uy = d > 1e-6f ? ry / d : sy, uz = d > 1e-6f ? rz / d : sz, dot = ux * sx + uy * sy + uz * sz;
                    if (dot < 0) { ux -= 2 * dot * sx; uy -= 2 * dot * sy; uz -= 2 * dot * sz; }
                    float blend = Math.Min(1f, close); ux = ux * blend + sx * (1 - blend); uy = uy * blend + sy * (1 - blend); uz = uz * blend + sz * (1 - blend);
                    float ul = (float)Math.Sqrt(ux * ux + uy * uy + uz * uz); if (ul < 1e-5f) { ux = sx; uy = sy; uz = sz; ul = 1; } ux /= ul; uy /= ul; uz /= ul;
                    float qx = axisX + ux * thick, qy = axisY + uy * thick, qz = axisZ + uz * thick;
                    if (Skin(qx, qy, qz, ux, uy, uz, 2, out hit, out height)) { float back = gap - height; qx += wnx[hit] * back; qy += wny[hit] * back; qz += wnz[hit] * back; }
                    nx = qx - x; ny = qy - y; nz = qz - z; gone = (float)Math.Sqrt(nx * nx + ny * ny + nz * nz); if (gone < 1e-6f) continue; nx /= gone; ny /= gone; nz /= gone;
                }
                else if (found && height < gap && height > -Reach)
                {
                    float ex = x - wx[hit], ey = y - wy[hit], ez = z - wz[hit], side = ex * ex + ey * ey + ez * ez - height * height;
                    if (side > Cell * Cell) continue;   // past the edge of the skin it was compared with
                    gone = gap - height; nx = wnx[hit]; ny = wny[hit]; nz = wnz[hit];
                }
                if (gone <= 1e-5f)
                {
                    // Outside, and it stays outside: the spreading may bring it down to the skin but not into it.
                    if (found && height < Reach) { c.Held[i] = true; c.Nx[i] = wnx[hit]; c.Ny[i] = wny[hit]; c.Nz[i] = wnz[hit]; c.Need[i] = c.Dx[i] * c.Nx[i] + c.Dy[i] * c.Ny[i] + c.Dz[i] * c.Nz[i] - (height - gap); }
                    continue;
                }
                if (first) { if (gone > gap + .001f) { Under++; if (gone - gap > Deepest) Deepest = gone - gap; } }
                c.Nx[i] = nx; c.Ny[i] = ny; c.Nz[i] = nz; c.Dx[i] += nx * gone; c.Dy[i] += ny * gone; c.Dz[i] += nz * gone;
                c.Need[i] = c.Dx[i] * nx + c.Dy[i] * ny + c.Dz[i] * nz; c.Held[i] = true; hits++;
            }
            return hits;
        }

        // Spread the move over the cloth around it. A point that has to move keeps at least the move it needs.
        static void Smooth(Cloth c, int rounds)
        {
            int[] start = c.Start, near = c.Near;
            for (int r = 0; r < rounds; r++)
            {
                for (int i = 0; i < c.Count; i++)
                {
                    int s = start[i], e = start[i + 1];
                    if (s == e) { c.Tx[i] = c.Dx[i]; c.Ty[i] = c.Dy[i]; c.Tz[i] = c.Dz[i]; continue; }
                    float x = 0, y = 0, z = 0; for (int k = s; k < e; k++) { int j = near[k]; x += c.Dx[j]; y += c.Dy[j]; z += c.Dz[j]; }
                    float f = .6f / (e - s); x = c.Dx[i] * .4f + x * f; y = c.Dy[i] * .4f + y * f; z = c.Dz[i] * .4f + z * f;
                    if (c.Held[i])
                    {
                        float lack = c.Need[i] - (x * c.Nx[i] + y * c.Ny[i] + z * c.Nz[i]);
                        if (lack > 0) { x += c.Nx[i] * lack; y += c.Ny[i] * lack; z += c.Nz[i] * lack; }
                    }
                    c.Tx[i] = x; c.Ty[i] = y; c.Tz[i] = z;
                }
                float[] q = c.Dx; c.Dx = c.Tx; c.Tx = q; q = c.Dy; c.Dy = c.Ty; c.Ty = q; q = c.Dz; c.Dz = c.Tz; c.Tz = q;
            }
        }

        // World move back into bind space through the inverse of each point's own skin matrix.
        static void Write(Cloth c, bool any)
        {
            if (!any && !c.Moved) return;
            for (int k = 0; k < c.Count; k++)
            {
                float x = c.Dx[k], y = c.Dy[k], z = c.Dz[k];
                if (x * x + y * y + z * z < 1e-12f) { c.Tx[k] = c.Ty[k] = c.Tz[k] = 0; continue; }
                int o = k * 9; float[] M = c.M; float a = M[o], b = M[o + 1], d = M[o + 2], e = M[o + 3], f = M[o + 4], g = M[o + 5], h = M[o + 6], i = M[o + 7], j = M[o + 8];
                float A = f * j - g * i, B = g * h - e * j, C = e * i - f * h, det = a * A + b * B + d * C;
                if (Math.Abs(det) < 1e-9f) { c.Tx[k] = c.Ty[k] = c.Tz[k] = 0; continue; }
                det = 1 / det;
                c.Tx[k] = (A * x + (d * i - b * j) * y + (b * g - d * f) * z) * det;
                c.Ty[k] = (B * x + (a * j - d * h) * y + (d * e - a * g) * z) * det;
                c.Tz[k] = (C * x + (b * h - a * i) * y + (a * f - b * e) * z) * det;
            }
            for (int v = 0; v < c.Rest.Length; v++)
            {
                int p = c.PointOf[v]; if (p < 0) continue;
                Vector3 r = c.Rest[v]; r.x += c.Tx[p]; r.y += c.Ty[p]; r.z += c.Tz[p]; c.Output[v] = r;
            }
            c.Copy.vertices = c.Output; c.Moved = any;
            float[] q = c.Hx; c.Hx = c.Tx; c.Tx = q; q = c.Hy; c.Hy = c.Ty; c.Ty = q; q = c.Hz; c.Hz = c.Tz; c.Tz = q;
        }

        public void Dispose()
        {
            foreach (Cloth c in cloths)
            {
                if (c.Renderer != null && c.Renderer.sharedMesh == c.Copy) c.Renderer.sharedMesh = c.Original;
                if (c.Copy != null) { Source.Remove(c.Copy); UnityEngine.Object.Destroy(c.Copy); }
            }
            cloths.Clear();
        }
    }
}
