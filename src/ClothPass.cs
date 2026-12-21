using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
#if COM3D2
using ChaControl = TBody;
#endif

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
        const float Cell = .025f, InvCell = 1f / Cell, CellSq = Cell * Cell, Reach = .05f;
        const float MaxSkinBack = .03f, MaxWorldDisp = .20f, MaxMidShift = .06f;
        const int PushChunkSize = 128;
        const int MidChunkSize = 192;
        const int SmoothChunkSize = 128;
        const int SkinChunkSize = 256;
        float gapSkin = .004f, fade = .12f; int spread = 10; bool cover = true, fast;

        // Grouped edge/triangle sampling primitive in exact Middles() order.
        // Type: 1 = edge (0.5), 2 = edge (0.5, 0.75, 0.25), 3 = tri (1/3), 4 = tri (1/3, .6/.2/.2, .2/.6/.2, .2/.2/.6).
        struct MidHit
        {
            public int A, B, D, Hit;
            public float U, V, W, InvNorm, By;
            public bool IsTri;
        }

        // One garment renderer. Vertices split only by UV or normal are one point.
        internal sealed class Cloth
        {
            public ClothPass Owner;
            public SkinnedMeshRenderer Renderer;
            public GameObject RendererGo;
            public Mesh Original, Copy;
            public Vector3[] Rest, Output;
            public Transform[] Bones;
            public Matrix4x4[] Bind; public float[] Skin;
            public int[] UsedBones;          // only bone indices referenced with weight > 0
            public int[] PointOf;            // vertex -> point
            public int Count;                // points
            public int[] B;                  // 4 bones a point
            public float[] W;                // 4 weights a point
            public byte[] WCount;            // number of non-zero weights (1..4)
            public float[] Rx, Ry, Rz;       // rest
            public float[] Ox, Oy, Oz;       // outward from the garment's centre, in bind space
            public float[] Gap;              // extra clearance that keeps layers apart
            public int[] Start, Near;        // neighbours
            public float[] InvDeg;           // precomputed 0.6f / degree for Smooth
            public float[] M;                // 9 a point: the blended skin matrix, without its translation
            public float[] Px, Py, Pz;       // skinned
            public float[] Wx, Wy, Wz;       // Px + Dx cached after Push for PushMiddles
            public float[] Dx, Dy, Dz, Tx, Ty, Tz;
            public float[] Nx, Ny, Nz, Need; // how far each point must move, and which way
            public bool Moved;
            public float[] Hx, Hy, Hz;       // last frame's move in bind space, so a push glides in and out
            public bool[] Round;             // was carried round a limb last frame
            public bool[] Held;              // the spreading must keep Need along N
            public int[] Wrap;               // 1 + the limb a point is being carried round, or 0
            public float[] Sx, Sy, Sz, High; // the side each point belongs on, and its height over the skin
            // Grouped primitive arrays for PushMiddles (exact order preserved).
            public int PrimCount;
            public int[] PrimA, PrimB, PrimC;
            public byte[] PrimType;
            public bool[] PrimLastHit;
            // Exact round-to-round skip tracking.
            public float[] LastPushX, LastPushY, LastPushZ;
            public bool[] LastHit;
            public float[] LastMidX, LastMidY, LastMidZ;
            public bool[] PtChanged;
            public int[] MidTouchStamp;
            public int CurTouchStamp;
            // Per-frame batch execution state.
            public bool Active, RoundActive, AnyMoved, NeedUpload;
            public int RoundHits;
            // Native AVX2 state (IntPtr.Zero when using C# fallback).
            public IntPtr NativeHandle;
            public Matrix4x4[] WorldUsed;
            public int[] WorldIdx;
            public GCHandle PinWorld, PinWorldIdx, PinOutput;
        }
        sealed class Limb
        {
            public int Bone; public bool Hip; public Transform A, B;
            public float[] Radius = new float[8]; public float Largest;
            public Vector3 MeasuredScale;
            public Vector3 Pa, Axis; public float LengthSq, InvLengthSq;
            public float Pax, Pay, Paz, Ax, Ay, Az;
            public float S00, S01, S02, S10, S11, S12, S20, S21, S22;
            public Matrix4x4 Skin;
        }

        internal readonly List<Cloth> cloths = new List<Cloth>();
        readonly List<Limb> limbs = new List<Limb>();
        // Body points of the hips and legs.
        SkinnedMeshRenderer body; Mesh bodyMesh; Transform[] bodyBones; Matrix4x4[] bodyBind, bodySkin; bool[] bodyUsed;
        int[] bodyUsedIndices = new int[0];
        int bodyCount, pelvis = -1;
        float bodyCx, bodyCy, bodyCz, bodyBindMinV, bodyBindMaxV, bodyBindMaxRSq;
        readonly Dictionary<Transform, int> bodyBoneIndex = new Dictionary<Transform, int>();
        readonly Dictionary<string, int> bodyNameIndex = new Dictionary<string, int>();
        int[] bb; byte[] bodyWCount; float[] bodyFlat, bw, bx, by, bz, bnx, bny, bnz, wx, wy, wz, wnx, wny, wnz;
        float hip00, hip01, hip02, hip10, hip11, hip12, hip20, hip21, hip22;
        internal float frameMargin, frameKeep, frameMost, frameInsideThreshSq;
        long frameStartTicks;
        bool bodyPrepared, bodySkinnedOnMain, clothsPrepared;
        // A grid over the body points, rebuilt every frame.
        int[] cellStart = new int[0], cellOf = new int[0];
        // Grid-sorted interleaved body points: [x, y, z, nx, ny, nz] * bodyCount for sequential L1 cache reads in Skin().
        float[] gridPts = new float[0];
        float minX, minY, minZ, maxX, maxY, maxZ; int gx, gy, gz;
        // Native AVX2 body state (IntPtr.Zero when using C# fallback).
        internal IntPtr NativeBodyHandle { get { return nativeBody; } }
        internal bool BodySkinnedOnMain { get { return bodySkinnedOnMain; } }
        IntPtr nativeBody;
        Matrix4x4[] bodyWorldUsed = new Matrix4x4[0];
        int[] bodyWorldIdx = new int[0];
        SgLimbInput[] nativeLimbs = new SgLimbInput[0];
        // What the last frame did, for the panel and the tests.
        public int Under, Left; public float Deepest, DeepestLeft;
        public double Ms;
        // Our mesh -> the garment's own, so a test can measure the same frame without the pass.
        internal static readonly Dictionary<Mesh, Mesh> Source = new Dictionary<Mesh, Mesh>();
        public bool Ready { get { return cloths.Count > 0 && bodyCount > 0; } }

        public ClothPass(ChaControl cc, List<Transform> roots)
        {
#if COM3D2
            SkinnedMeshRenderer drawn = BodyColliders.Renderer(cc); maid = cc;
            if (drawn != null && drawn.sharedMesh != null && drawn.sharedMesh.isReadable) body = drawn;
#else
            foreach (SkinnedMeshRenderer r in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true))
                if (r.name == "o_body_a" && r.sharedMesh != null && r.sharedMesh.isReadable) { body = r; break; }
#endif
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

#if COM3D2
        readonly TBody maid;
        static bool IsLeg(string n) { return Rig.Leg(n); }
        static int SideOf(string n) { return Rig.Side(n); }
        static int PartOf(string n) { return Rig.Part(n); }
        static bool Same(Vector3[] a, Vector3[] b)
        {
            if (a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; i++) if ((a[i] - b[i]).sqrMagnitude > 1e-10f) return false;
            return true;
        }
        Vector3[] bodyRest;
        public bool Uses(Mesh mesh)
        {
            if (mesh == bodyMesh) return true;
            foreach (Cloth c in cloths) if (c.Original == mesh) return true;
            return false;
        }
        public bool Edited()
        {
            if (body != null && bodyRest != null && !Same(bodyMesh.vertices, bodyRest)) return true;
            foreach (Cloth c in cloths)
            {
                if (c.Original == null) return true;
                if (!Same(c.Original.vertices, c.Rest)) return true;
                for (int i = 0; i < c.Original.subMeshCount; i++) c.Copy.SetTriangles(c.Original.GetTriangles(i), i);
            }
            return false;
        }
#else
        static bool IsLeg(string n)
        {
            return n.Contains("thigh") || n.Contains("leg0") || n.Contains("siri") || n.Contains("waist") || n.Contains("hips") || n.Contains("kosi") || n.Contains("kokan");
        }
#endif

        void BindBody()
        {
            Mesh mesh = body.sharedMesh; bodyBones = body.bones; bodyBind = mesh.bindposes; bodySkin = new Matrix4x4[bodyBind.Length]; bodyFlat = new float[bodyBind.Length * 12]; bodyUsed = new bool[bodyBind.Length];
            Vector3[] v = mesh.vertices, n = mesh.normals; BoneWeight[] w = mesh.boneWeights;
#if COM3D2
            bodyRest = v;
#endif
            bool[] leg = new bool[bodyBind.Length];
            bodyBoneIndex.Clear(); bodyNameIndex.Clear();
            Dictionary<string, int> index = bodyNameIndex;
            for (int i = 0; i < leg.Length && i < bodyBones.Length; i++)
                if (bodyBones[i] != null) { leg[i] = IsLeg(bodyBones[i].name); index[bodyBones[i].name] = i; bodyBoneIndex[bodyBones[i]] = i; }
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
            bb = new int[bodyCount * 4]; bw = new float[bodyCount * 4]; bodyWCount = new byte[bodyCount];
            bx = new float[bodyCount]; by = new float[bodyCount]; bz = new float[bodyCount]; bnx = new float[bodyCount]; bny = new float[bodyCount]; bnz = new float[bodyCount];
            wx = new float[bodyCount]; wy = new float[bodyCount]; wz = new float[bodyCount]; wnx = new float[bodyCount]; wny = new float[bodyCount]; wnz = new float[bodyCount];
            cellOf = new int[bodyCount]; gridPts = new float[bodyCount * 6];
            for (int k = 0; k < bodyCount; k++)
            {
                int i = keep[k]; Vector3 nn = normal[k].normalized;
                bx[k] = v[i].x; by[k] = v[i].y; bz[k] = v[i].z; bnx[k] = nn.x; bny[k] = nn.y; bnz[k] = nn.z;
                Weights(w[i], bb, bw, bodyWCount, k);
                for (int j = 0; j < bodyWCount[k]; j++) bodyUsed[bb[k * 4 + j]] = true;
            }
#if COM3D2
            foreach (string name in new[] { "Bip01 Pelvis_SCL_", "Bip01 Pelvis", "Bip01" }) if (pelvis < 0 && index.ContainsKey(name)) pelvis = index[name];
#else
            foreach (string name in new[] { "cf_s_waist02", "cf_s_waist01", "cf_j_waist02", "cf_j_hips" }) if (pelvis < 0 && index.ContainsKey(name)) pelvis = index[name];
#endif
            if (pelvis < 0) pelvis = bb[0];
            bodyUsed[pelvis] = true;
            if (pelvis >= 0 && pelvis < bodyBind.Length && Mathf.Abs(bodyBind[pelvis].determinant) > 1e-6f)
            {
                Vector3 pc = bodyBind[pelvis].inverse.MultiplyPoint3x4(Vector3.zero);
                bodyCx = pc.x; bodyCy = pc.y; bodyCz = pc.z;
            }
            else if (bodyCount > 0)
            {
                float sx = 0f, sy = 0f, sz = 0f;
                for (int k = 0; k < bodyCount; k++) { sx += bx[k]; sy += by[k]; sz += bz[k]; }
                float inv = 1f / bodyCount;
                bodyCx = sx * inv; bodyCy = sy * inv; bodyCz = sz * inv;
            }
            bodyBindMinV = 1e9f; bodyBindMaxV = -1e9f; bodyBindMaxRSq = 0f;
            for (int k = 0; k < bodyCount; k++)
            {
#if COM3D2
                float bv = bz[k], dx = bx[k] - bodyCx, dz = by[k] - bodyCy;
#else
                float bv = by[k], dx = bx[k] - bodyCx, dz = bz[k] - bodyCz;
#endif
                if (bv < bodyBindMinV) bodyBindMinV = bv;
                if (bv > bodyBindMaxV) bodyBindMaxV = bv;
                float rSq = dx * dx + dz * dz;
                if (rSq > bodyBindMaxRSq) bodyBindMaxRSq = rSq;
            }
            foreach (string side in new[] { "L", "R" })
            {
#if COM3D2
                string b = "Bip01 " + side;
                AddLimb(index, new[] { b + " Thigh_SCL_", "momotwist_" + side, b + " Thigh" }, true, b + " Thigh", b + " Calf");
                AddLimb(index, new[] { b + " Calf_SCL_", b + " Calf" }, false, b + " Calf", b + " Foot");
#else
                AddLimb(index, new[] { "cf_s_thigh02_", "cf_s_thigh01_", "cf_s_thigh03_" }, side, "cf_j_thigh00_", "cf_j_leg01_");
                AddLimb(index, new[] { "cf_s_leg01_", "cf_s_leg02_" }, side, "cf_j_leg01_", "cf_j_leg03_");
#endif
            }
            List<int> usedList = new List<int>();
            for (int i = 0; i < bodyUsed.Length && i < bodyBones.Length; i++) if (bodyUsed[i] && bodyBones[i] != null) usedList.Add(i);
            bodyUsedIndices = usedList.ToArray();
            if (NativeAccel.Available && bodyCount > 0)
            {
                bodyWorldUsed = new Matrix4x4[bodyUsedIndices.Length];
                bodyWorldIdx = new int[bodyUsedIndices.Length];
                nativeLimbs = new SgLimbInput[limbs.Count];
                nativeBody = NativeAccel.BodyCreate(bodyBind, pelvis, bodyCount, bb, bw, bodyWCount, bx, by, bz, bnx, bny, bnz, limbs.Count);
            }
        }

#if COM3D2
        void AddLimb(Dictionary<string, int> index, string[] skins, bool hip, string from, string to)
        {
            Limb limb = new Limb { Bone = -1, Hip = hip, A = maid.GetBone(from), B = maid.GetBone(to) };
            foreach (string s in skins) if (limb.Bone < 0 && index.ContainsKey(s)) limb.Bone = index[s];
            if (limb.Bone < 0 || limb.A == null || limb.B == null) return;
            bodyUsed[limb.Bone] = true; limbs.Add(limb);
        }
#else
        void AddLimb(Dictionary<string, int> index, string[] skins, string side, string from, string to)
        {
            Limb limb = new Limb { Bone = -1, Hip = from.Contains("thigh") };
            foreach (string s in skins) if (limb.Bone < 0 && index.ContainsKey(s + side)) limb.Bone = index[s + side];
            Transform root = body.transform; while (root.parent != null && root.GetComponent<ChaControl>() == null) root = root.parent;
            foreach (Transform t in root.GetComponentsInChildren<Transform>(true)) { if (t.name == from + side) limb.A = t; if (t.name == to + side) limb.B = t; }
            if (limb.Bone < 0 || limb.A == null || limb.B == null) return;
            bodyUsed[limb.Bone] = true; limbs.Add(limb);
        }
#endif

        static void Weights(BoneWeight w, int[] b, float[] f, byte[] wCount, int k)
        {
            int o = k * 4;
            float sum = w.weight0 + w.weight1 + w.weight2 + w.weight3; if (sum < 1e-6f) sum = 1f;
            float inv = 1f / sum;
            int n = 0;
            if (w.weight0 > 0f) { b[o + n] = w.boneIndex0; f[o + n] = w.weight0 * inv; n++; }
            if (w.weight1 > 0f) { b[o + n] = w.boneIndex1; f[o + n] = w.weight1 * inv; n++; }
            if (w.weight2 > 0f) { b[o + n] = w.boneIndex2; f[o + n] = w.weight2 * inv; n++; }
            if (w.weight3 > 0f) { b[o + n] = w.boneIndex3; f[o + n] = w.weight3 * inv; n++; }
            if (n == 0) { b[o] = w.boneIndex0; f[o] = 0f; n = 1; }
            for (int j = n; j < 4; j++) { b[o + j] = 0; f[o + j] = 0f; }
            wCount[k] = (byte)n;
        }

        void BindCloth(SkinnedMeshRenderer r, HashSet<Transform> skirt)
        {
            Mesh mesh = r.sharedMesh; Vector3[] v = mesh.vertices; BoneWeight[] w = mesh.boneWeights;
            if (w.Length != v.Length || v.Length == 0) return;
            Cloth c = new Cloth { Owner = this, Renderer = r, RendererGo = r.gameObject, Original = mesh, Rest = v, Output = (Vector3[])v.Clone(), Bones = r.bones, Bind = mesh.bindposes, PointOf = new int[v.Length] };
            c.Skin = new float[c.Bind.Length * 12];
            bool[] own = new bool[c.Bind.Length];
            for (int i = 0; i < own.Length && i < c.Bones.Length; i++) own[i] = c.Bones[i] != null && skirt.Contains(c.Bones[i]);
            Matrix4x4 clothToBody;
            bool hasClothToBody = TryClothToBody(c, out clothToBody);
            Dictionary<Vector3, int> seen = new Dictionary<Vector3, int>(); List<int> first = new List<int>();
            for (int i = 0; i < v.Length; i++)
            {
                float s = (own[w[i].boneIndex0] ? w[i].weight0 : 0) + (own[w[i].boneIndex1] ? w[i].weight1 : 0) + (own[w[i].boneIndex2] ? w[i].weight2 : 0) + (own[w[i].boneIndex3] ? w[i].weight3 : 0);
                if (s < .02f) { c.PointOf[i] = -1; continue; }
                int at;
                if (!seen.TryGetValue(v[i], out at))
                {
                    if (hasClothToBody && IsBuriedInBodyBind(clothToBody.MultiplyPoint3x4(v[i])))
                    {
                        at = -1;
                        seen.Add(v[i], -1);
                    }
                    else
                    {
                        at = first.Count;
                        seen.Add(v[i], at);
                        first.Add(i);
                    }
                }
                c.PointOf[i] = at;
            }
            int n = c.Count = first.Count;
            if (n < 12) return;
            c.B = new int[n * 4]; c.W = new float[n * 4]; c.WCount = new byte[n]; c.M = new float[n * 9];
            c.Rx = new float[n]; c.Ry = new float[n]; c.Rz = new float[n]; c.Ox = new float[n]; c.Oy = new float[n]; c.Oz = new float[n];
            c.Px = new float[n]; c.Py = new float[n]; c.Pz = new float[n]; c.Wx = new float[n]; c.Wy = new float[n]; c.Wz = new float[n];
            c.Dx = new float[n]; c.Dy = new float[n]; c.Dz = new float[n]; c.Tx = new float[n]; c.Ty = new float[n]; c.Tz = new float[n];
            c.Nx = new float[n]; c.Ny = new float[n]; c.Nz = new float[n]; c.Need = new float[n]; c.Gap = new float[n];
            c.Hx = new float[n]; c.Hy = new float[n]; c.Hz = new float[n]; c.Sx = new float[n]; c.Sy = new float[n]; c.Sz = new float[n]; c.High = new float[n]; c.Wrap = new int[n]; c.Held = new bool[n]; c.Round = new bool[n];
            c.LastPushX = new float[n]; c.LastPushY = new float[n]; c.LastPushZ = new float[n]; c.LastHit = new bool[n];
            c.LastMidX = new float[n]; c.LastMidY = new float[n]; c.LastMidZ = new float[n]; c.PtChanged = new bool[n]; c.MidTouchStamp = new int[n];
            float cx = bodyCx, cy = bodyCy, cz = bodyCz;
            if (!hasClothToBody)
            {
                float mx = 0f, my = 0f, mz = 0f;
                for (int k = 0; k < n; k++) { Vector3 p = v[first[k]]; mx += p.x; my += p.y; mz += p.z; }
                mx /= n; my /= n; mz /= n;
#if COM3D2
                float dx = mx - bodyCx, dy = my - bodyCy;
                if (dx * dx + dy * dy > 0.25f) { cx = mx; cy = my; }
#else
                float dx = mx - bodyCx, dz = mz - bodyCz;
                if (dx * dx + dz * dz > 0.25f) { cx = mx; cz = mz; }
#endif
            }
            float[] bpx = new float[n], bpy = new float[n], bpz = new float[n];
            bool[] usedBone = new bool[c.Bind.Length];
            for (int k = 0; k < n; k++)
            {
                Vector3 p = v[first[k]];
                Vector3 pb = hasClothToBody ? clothToBody.MultiplyPoint3x4(p) : p;
                bpx[k] = pb.x; bpy[k] = pb.y; bpz[k] = pb.z;
#if COM3D2
                Vector3 o = new Vector3(pb.x - cx, pb.y - cy, 0f).normalized;
#else
                Vector3 o = new Vector3(pb.x - cx, 0f, pb.z - cz).normalized;
#endif
                c.Rx[k] = p.x; c.Ry[k] = p.y; c.Rz[k] = p.z; c.Ox[k] = o.x; c.Oy[k] = o.y; c.Oz[k] = o.z;
                Weights(w[first[k]], c.B, c.W, c.WCount, k);
                for (int j = 0; j < c.WCount[k]; j++) { int bi = c.B[k * 4 + j]; if (bi >= 0 && bi < usedBone.Length) usedBone[bi] = true; }
            }
            List<int> usedBones = new List<int>();
            for (int i = 0; i < usedBone.Length && i < c.Bones.Length; i++) if (usedBone[i] && c.Bones[i] != null) usedBones.Add(i);
            c.UsedBones = usedBones.ToArray();
            Layers(c, bpx, bpy, bpz, cx, cy, cz); int[] tri = mesh.triangles; Neighbours(c, tri); Middles(c, tri);
            c.Copy = UnityEngine.Object.Instantiate(mesh); c.Copy.name = mesh.name + " (SkirtGuard)"; c.Copy.MarkDynamic();
            if (nativeBody != IntPtr.Zero)
            {
                IntPtr ch = NativeAccel.ClothCreate(nativeBody, c.Bind, c.Count, c.B, c.W, c.WCount,
                    c.Rx, c.Ry, c.Rz, c.Ox, c.Oy, c.Oz, c.Gap, c.Start, c.Near, c.InvDeg,
                    c.PrimCount, c.PrimA, c.PrimB, c.PrimC, c.PrimType, c.PointOf, c.Rest);
                if (ch != IntPtr.Zero)
                {
                    c.NativeHandle = ch;
                    int uc = c.UsedBones.Length > 0 ? c.UsedBones.Length : 1;
                    c.WorldUsed = new Matrix4x4[uc];
                    c.WorldIdx = new int[uc];
                    c.PinWorld = GCHandle.Alloc(c.WorldUsed, GCHandleType.Pinned);
                    c.PinWorldIdx = GCHandle.Alloc(c.WorldIdx, GCHandleType.Pinned);
                    c.PinOutput = GCHandle.Alloc(c.Output, GCHandleType.Pinned);
                }
            }
            r.sharedMesh = c.Copy; cloths.Add(c); Source[c.Copy] = mesh;
        }

        bool IsBuriedInBodyBind(Vector3 pb)
        {
            if (bodyCount == 0) return false;
#if COM3D2
            if (pb.z < bodyBindMinV || pb.z > bodyBindMaxV) return false;
            float rx = pb.x - bodyCx, rz = pb.y - bodyCy;
#else
            if (pb.y < bodyBindMinV || pb.y > bodyBindMaxV) return false;
            float rx = pb.x - bodyCx, rz = pb.z - bodyCz;
#endif
            if (rx * rx + rz * rz > bodyBindMaxRSq) return false;
            bool q0 = false, q1 = false, q2 = false, q3 = false;
            for (int b = 0; b < bodyCount; b++)
            {
#if COM3D2
                if (Mathf.Abs(bz[b] - pb.z) > 0.035f) continue;
                float dx = bx[b] - pb.x, dz = by[b] - pb.y;
                float dot = dx * bnx[b] + dz * bny[b];
#else
                if (Mathf.Abs(by[b] - pb.y) > 0.035f) continue;
                float dx = bx[b] - pb.x, dz = bz[b] - pb.z;
                float dot = dx * bnx[b] + dz * bnz[b];
#endif
                if (dot <= 0f) continue;
                if (!q0 && dx > 0.02f && Mathf.Abs(dz) < dx) q0 = true;
                else if (!q1 && dx < -0.02f && Mathf.Abs(dz) < -dx) q1 = true;
                else if (!q2 && dz > 0.02f && Mathf.Abs(dx) < dz) q2 = true;
                else if (!q3 && dz < -0.02f && Mathf.Abs(dx) < -dz) q3 = true;
                if (q0 && q1 && q2 && q3) return true;
            }
            return false;
        }

        bool TryClothToBody(Cloth c, out Matrix4x4 clothToBody)
        {
            clothToBody = Matrix4x4.identity;
            if (bodyBind == null || c.Bones == null || c.Bind == null) return false;
            int bestCi = -1, bestBi = -1, bestPrio = -1;
            int count = c.Bones.Length < c.Bind.Length ? c.Bones.Length : c.Bind.Length;
            for (int pass = 0; pass < 2 && bestCi < 0; pass++)
            {
                for (int ci = 0; ci < count; ci++)
                {
                    Transform tb = c.Bones[ci];
                    if (tb == null) continue;
                    int bi;
                    bool found = pass == 0 ? bodyBoneIndex.TryGetValue(tb, out bi) : bodyNameIndex.TryGetValue(tb.name, out bi);
                    if (!found || bi < 0 || bi >= bodyBind.Length) continue;
                    if (Mathf.Abs(bodyBind[bi].determinant) <= 1e-6f) continue;
                    int prio = 0;
                    if (bi == pelvis) prio = 3;
                    else
                    {
                        string bn = tb.name.ToLowerInvariant();
                        if (bn.Contains("waist") || bn.Contains("hips") || bn.Contains("pelvis")) prio = 2;
                        else if (bn.Contains("thigh") || bn.Contains("siri")) prio = 1;
                    }
                    if (prio > bestPrio) { bestPrio = prio; bestCi = ci; bestBi = bi; if (prio == 3) break; }
                }
            }
            if (bestCi < 0) return false;
            clothToBody = bodyBind[bestBi].inverse * c.Bind[bestCi];
            return true;
        }

        static void Layers(Cloth c, float[] bpx, float[] bpy, float[] bpz, float cx, float cy, float cz)
        {
            Dictionary<long, float> inner = new Dictionary<long, float>(); long[] key = new long[c.Count]; float[] radius = new float[c.Count];
            for (int i = 0; i < c.Count; i++)
            {
#if COM3D2
                float x = bpx[i] - cx, z = bpy[i] - cy; radius[i] = Mathf.Sqrt(x * x + z * z);
                key[i] = ((long)Mathf.FloorToInt((Mathf.Atan2(x, z) + Mathf.PI) * 8f) << 32) | (uint)(Mathf.FloorToInt(bpz[i] / .03f) + 100000);
#else
                float x = bpx[i] - cx, z = bpz[i] - cz; radius[i] = Mathf.Sqrt(x * x + z * z);
                key[i] = ((long)Mathf.FloorToInt((Mathf.Atan2(x, z) + Mathf.PI) * 8f) << 32) | (uint)(Mathf.FloorToInt(bpy[i] / .03f) + 100000);
#endif
                float r; if (!inner.TryGetValue(key[i], out r) || radius[i] < r) inner[key[i]] = radius[i];
            }
            for (int i = 0; i < c.Count; i++) c.Gap[i] = Mathf.Min(.006f, (radius[i] - inner[key[i]]) * .25f);
        }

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
            c.Start = new int[c.Count + 1]; c.InvDeg = new float[c.Count]; int total = 0;
            for (int i = 0; i < c.Count; i++) { c.Start[i] = total; int deg = near[i].Count; c.InvDeg[i] = deg > 0 ? .6f / deg : 0f; total += deg; }
            c.Start[c.Count] = total; c.Near = new int[total];
            for (int i = 0; i < c.Count; i++) near[i].CopyTo(c.Near, c.Start[i]);
        }

        // Group edge and triangle interior samples per primitive in exact original order so High/far
        // rejection is evaluated once per edge/triangle instead of 3-4 times per frame.
        static void Middles(Cloth c, int[] tri)
        {
            const float Long = .012f, Longer = .022f;
            HashSet<long> seen = new HashSet<long>();
            List<int> pa = new List<int>(), pb = new List<int>(), pc = new List<int>();
            List<byte> pt = new List<byte>();
            for (int t = 0; t + 2 < tri.Length; t += 3)
            {
                float longest = 0; int p = c.PointOf[tri[t]], q = c.PointOf[tri[t + 1]], r = c.PointOf[tri[t + 2]];
                if (p < 0 || q < 0 || r < 0 || p == q || q == r || r == p) continue;
                for (int e = 0; e < 3; e++)
                {
                    int a = e == 0 ? p : e == 1 ? q : r, b = e == 0 ? q : e == 1 ? r : p;
                    float x = c.Rx[a] - c.Rx[b], y = c.Ry[a] - c.Ry[b], z = c.Rz[a] - c.Rz[b], l = Mathf.Sqrt(x * x + y * y + z * z); longest = Mathf.Max(longest, l);
                    if (l < Long || !seen.Add(((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b))) continue;
                    pa.Add(a); pb.Add(b); pc.Add(a); pt.Add((byte)(l > Longer ? 2 : 1));
                }
                if (longest > Long) { pa.Add(p); pb.Add(q); pc.Add(r); pt.Add((byte)(longest > Longer ? 4 : 3)); }
            }
            c.PrimCount = pt.Count;
            c.PrimA = pa.ToArray(); c.PrimB = pb.ToArray(); c.PrimC = pc.ToArray(); c.PrimType = pt.ToArray();
            c.PrimLastHit = new bool[c.PrimCount];
        }

        public bool Stale
        {
            get
            {
                if (body == null) return bodyCount > 0;
                if (body.sharedMesh != bodyMesh) return true;
                foreach (Cloth c in cloths) if (c.Renderer == null || c.Renderer.sharedMesh != c.Copy) return true;
                return false;
            }
        }

        public void Run()
        {
            if (!PrepareBody(Time.deltaTime)) return;
            ComputeBody();
            if (!PrepareCloths()) return;
            ComputeFrame();
            ApplyFrame();
        }

        // Main thread (called in Phase 1 alongside PrepareGarments): read body bone matrices & limbs.
        public bool PrepareBody(float deltaTime)
        {
            bodyPrepared = false; clothsPrepared = false;
            if (!Ready) return false;
            frameMargin = gapSkin = Tuning.SkinGap.Value * .001f; spread = Tuning.Softness.Value * 2; fade = .6f / Tuning.DropSpeed.Value; cover = Tuning.CoverLegs.Value; fast = Tuning.FastMode.Value;
            float dt = deltaTime < .1f ? deltaTime : .1f;
            frameKeep = (float)Math.Exp(-dt / fade);
            frameMost = dt * .5f;
            float thresh = frameKeep < 0.999999f ? frameMost / (1f - frameKeep) : 1e9f;
            frameInsideThreshSq = thresh * thresh;
            frameStartTicks = System.Diagnostics.Stopwatch.GetTimestamp();

            int[] used = bodyUsedIndices;
            if (nativeBody != IntPtr.Zero)
            {
                int actual = 0;
                for (int u = 0; u < used.Length; u++)
                {
                    int i = used[u];
                    Transform tb = bodyBones[i];
                    if (tb == null) continue;
                    bodyWorldIdx[actual] = i;
                    bodyWorldUsed[actual] = tb.localToWorldMatrix;
                    actual++;
                }
                bool natNeedMeasure = false;
                int lc = limbs.Count;
                for (int l = 0; l < lc; l++)
                {
                    Limb limb = limbs[l];
                    Vector3 pa = limb.A.position, axis = limb.B.position - pa;
                    limb.Pa = pa; limb.Axis = axis;
                    float lsq = axis.sqrMagnitude; if (lsq < 1e-8f) lsq = 1e-8f;
                    limb.LengthSq = lsq; limb.InvLengthSq = 1f / lsq;
                    Transform lb = bodyBones[limb.Bone];
                    if (lb != null)
                    {
                        Vector3 sc = lb.localScale;
                        if (limb.Largest <= 0f || (sc - limb.MeasuredScale).sqrMagnitude > 1e-4f)
                        {
                            limb.MeasuredScale = sc; limb.Largest = 0f; Array.Clear(limb.Radius, 0, limb.Radius.Length);
                            natNeedMeasure = true;
                        }
                    }
                    else if (limb.Largest <= 0f) natNeedMeasure = true;
                }
                if (natNeedMeasure)
                {
                    for (int u = 0; u < actual; u++)
                    {
                        int i = bodyWorldIdx[u];
                        Matrix4x4 m = bodyWorldUsed[u] * bodyBind[i];
                        bodySkin[i] = m;
                        Flat(m, bodyFlat, i);
                    }
                    SkinBodyMath();
                    for (int l = 0; l < lc; l++) if (limbs[l].Largest <= 0f) Measure(limbs[l]);
                }
                if (nativeLimbs.Length != lc) nativeLimbs = new SgLimbInput[lc];
                for (int l = 0; l < lc; l++)
                {
                    Limb limb = limbs[l];
                    float[] rad = limb.Radius;
                    SgLimbInput li;
                    li.Bone = limb.Bone; li.Hip = limb.Hip ? 1 : 0;
                    li.Pax = limb.Pa.x; li.Pay = limb.Pa.y; li.Paz = limb.Pa.z;
                    li.Ax = limb.Axis.x; li.Ay = limb.Axis.y; li.Az = limb.Axis.z;
                    li.InvLenSq = limb.InvLengthSq;
                    li.R0 = rad[0]; li.R1 = rad[1]; li.R2 = rad[2]; li.R3 = rad[3];
                    li.R4 = rad[4]; li.R5 = rad[5]; li.R6 = rad[6]; li.R7 = rad[7];
                    nativeLimbs[l] = li;
                }
                NativeAccel.BodyPrepare(nativeBody, actual, bodyWorldIdx, bodyWorldUsed, lc, nativeLimbs,
                    gapSkin, frameMargin, frameKeep, frameMost, frameInsideThreshSq, spread, cover, fast);
                if (natNeedMeasure)
                {
                    NativeAccel.BodyCompute(nativeBody);
                    bodySkinnedOnMain = true;
                }
                else bodySkinnedOnMain = false;
                bodyPrepared = true;
                return true;
            }
            for (int u = 0; u < used.Length; u++)
            {
                int i = used[u];
                Transform tb = bodyBones[i];
                if (tb == null) continue;
                Matrix4x4 m = tb.localToWorldMatrix * bodyBind[i];
                bodySkin[i] = m;
                Flat(m, bodyFlat, i);
            }
            Matrix4x4 hm = bodySkin[pelvis];
            hip00 = hm.m00; hip01 = hm.m01; hip02 = hm.m02;
            hip10 = hm.m10; hip11 = hm.m11; hip12 = hm.m12;
            hip20 = hm.m20; hip21 = hm.m21; hip22 = hm.m22;

            bool needMeasure = false;
            for (int l = 0; l < limbs.Count; l++)
            {
                Limb limb = limbs[l];
                Vector3 pa = limb.A.position, axis = limb.B.position - pa;
                limb.Pa = pa; limb.Axis = axis;
                limb.Pax = pa.x; limb.Pay = pa.y; limb.Paz = pa.z;
                limb.Ax = axis.x; limb.Ay = axis.y; limb.Az = axis.z;
                float lsq = axis.sqrMagnitude; if (lsq < 1e-8f) lsq = 1e-8f;
                limb.LengthSq = lsq; limb.InvLengthSq = 1f / lsq;
                Matrix4x4 lm = bodySkin[limb.Bone];
                limb.Skin = lm;
                limb.S00 = lm.m00; limb.S01 = lm.m01; limb.S02 = lm.m02;
                limb.S10 = lm.m10; limb.S11 = lm.m11; limb.S12 = lm.m12;
                limb.S20 = lm.m20; limb.S21 = lm.m21; limb.S22 = lm.m22;
                Transform lb = bodyBones[limb.Bone];
                if (lb != null)
                {
                    Vector3 sc = lb.localScale;
                    if (limb.Largest <= 0f || (sc - limb.MeasuredScale).sqrMagnitude > 1e-4f)
                    {
                        limb.MeasuredScale = sc; limb.Largest = 0f; Array.Clear(limb.Radius, 0, limb.Radius.Length);
                        needMeasure = true;
                    }
                }
                else if (limb.Largest <= 0f) needMeasure = true;
            }
            if (needMeasure)
            {
                SkinBodyMath();
                for (int l = 0; l < limbs.Count; l++) if (limbs[l].Largest <= 0f) Measure(limbs[l]);
                bodySkinnedOnMain = true;
            }
            else bodySkinnedOnMain = false;
            bodyPrepared = true;
            return true;
        }

        // Worker thread safe (overlapped with Garment.ComputeStep in Phase 2).
        public void ComputeBody()
        {
            if (bodyPrepared && !bodySkinnedOnMain)
            {
                if (nativeBody != IntPtr.Zero) NativeAccel.BodyCompute(nativeBody);
                else SkinBodyMath();
            }
        }

        // Main thread (called in Phase 4 AFTER Garment.ApplyStep): read only used cloth bone matrices.
        public bool PrepareCloths()
        {
            clothsPrepared = false;
            if (!bodyPrepared) return false;
            bool anyCloth = false;
            for (int ci = 0; ci < cloths.Count; ci++)
            {
                Cloth c = cloths[ci];
                c.NeedUpload = false;
                c.Active = c.Renderer != null && c.Renderer.enabled && c.RendererGo != null && c.RendererGo.activeInHierarchy;
                if (!c.Active) continue;
                anyCloth = true;
                int[] cUsed = c.UsedBones;
                Transform[] cBones = c.Bones;
                if (c.NativeHandle != IntPtr.Zero)
                {
                    int actual = 0;
                    int[] wIdx = c.WorldIdx;
                    Matrix4x4[] wMats = c.WorldUsed;
                    for (int u = 0; u < cUsed.Length; u++)
                    {
                        int i = cUsed[u];
                        Transform tb = cBones[i];
                        if (tb == null) continue;
                        wIdx[actual] = i;
                        wMats[actual] = tb.localToWorldMatrix;
                        actual++;
                    }
                    NativeAccel.ClothPrepare(c.NativeHandle, actual, c.PinWorldIdx.AddrOfPinnedObject(), c.PinWorld.AddrOfPinnedObject(), c.PinOutput.AddrOfPinnedObject());
                    continue;
                }
                Matrix4x4[] cBind = c.Bind;
                float[] cSkin = c.Skin;
                for (int u = 0; u < cUsed.Length; u++)
                {
                    int i = cUsed[u];
                    Transform tb = cBones[i];
                    if (tb != null) Flat(tb.localToWorldMatrix * cBind[i], cSkin, i);
                }
            }
            clothsPrepared = anyCloth;
            return anyCloth;
        }

        public bool PrepareFrame(float deltaTime)
        {
            if (!PrepareBody(deltaTime)) return false;
            ComputeBody();
            return PrepareCloths();
        }

        public void ComputeFrame()
        {
            if (!clothsPrepared) return;
            Under = Left = 0; Deepest = DeepestLeft = 0;
            if (nativeBody != IntPtr.Zero && NativeAccel.Available)
            {
                bool allNative = true;
                int nc = 0;
                for (int ci = 0; ci < cloths.Count; ci++)
                {
                    Cloth c = cloths[ci];
                    if (!c.Active) continue;
                    if (c.NativeHandle == IntPtr.Zero) { allNative = false; break; }
                    if (nc == serialNativeHandles.Length) Array.Resize(ref serialNativeHandles, serialNativeHandles.Length * 2);
                    serialNativeHandles[nc++] = c.NativeHandle;
                }
                if (allNative && nc > 0)
                {
                    SgBatchTimings timings;
                    NativeAccel.ClothRunBatch(serialNativeHandles, nc, false, out timings);
                    NativeAccel.BodyGetStats(nativeBody, out Under, out Deepest);
                    for (int ci = 0; ci < cloths.Count; ci++)
                        if (cloths[ci].Active) cloths[ci].NeedUpload = NativeAccel.ClothNeedUpload(cloths[ci].NativeHandle);
                    return;
                }
            }
            for (int ci = 0; ci < cloths.Count; ci++)
            {
                Cloth c = cloths[ci];
                if (!c.Active) continue;
                SkinClothMath(c);
                c.AnyMoved = Carry(c, frameKeep, frameMost, frameInsideThreshSq);
                for (int round = 0; round < 3; round++)
                {
                    float deep; int under, hits = PushRange(c, 0, c.Count, frameMargin, round == 0, out under, out deep);
                    Under += under; if (deep > Deepest) Deepest = deep;
                    if (!fast) hits += PushMiddlesSerial(c, frameMargin, round == 0);
                    if (hits == 0) break;
                    c.AnyMoved = true;
                    if (round < 2)
                    {
                        int sr = round == 0 ? spread : (spread < 3 ? spread : 3);
                        for (int r = 0; r < sr; r++) { SmoothRange(c, 0, c.Count); SwapDisp(c); }
                    }
                }
                WriteMath(c, c.AnyMoved);
            }
        }

        public void ApplyFrame()
        {
            if (!clothsPrepared) { bodyPrepared = false; return; }
            clothsPrepared = false; bodyPrepared = false;
            for (int ci = 0; ci < cloths.Count; ci++)
            {
                Cloth c = cloths[ci];
                if (c.NeedUpload) { c.Copy.vertices = c.Output; c.NeedUpload = false; }
            }
            Ms += ((System.Diagnostics.Stopwatch.GetTimestamp() - frameStartTicks) * 1000.0 / System.Diagnostics.Stopwatch.Frequency - Ms) * .05;
        }

        // ---- Fine-grained parallel batch runner across all active ClothPasses ----
        struct PushChunk { public Cloth C; public int Start, End, Hits, Under; public float Deepest; }
        struct MidChunk { public Cloth C; public int Start, End; public List<MidHit> Hits; }
        struct SmoothChunk { public Cloth C; public int Start, End; }
        struct SkinChunk { public Cloth C; public int Start, End; public bool AnyWrap; }

        static readonly List<Cloth> batchCloths = new List<Cloth>();
        static readonly List<Cloth> roundCloths = new List<Cloth>();
        static readonly WorkPool serialPool = new WorkPool(0);
        static IntPtr[] batchNativeHandles = new IntPtr[32];
        static IntPtr[] serialNativeHandles = new IntPtr[8];
        static PushChunk[] pushChunks = new PushChunk[128];
        static MidChunk[] midChunks = new MidChunk[192];
        static SmoothChunk[] smoothChunks = new SmoothChunk[128];
        static SkinChunk[] skinChunks = new SkinChunk[96];
        static bool batchFirst;
        static readonly Action<int> runSkinChunk = delegate(int i)
        {
            SkinChunk ch = skinChunks[i];
            Cloth c = ch.C;
            SkinClothRange(c, ch.Start, ch.End);
            ClothPass p = c.Owner;
            bool anyW = false;
            int[] wrap = c.Wrap; float[] tx = c.Tx, ty = c.Ty, tz = c.Tz;
            bool doCover = p.cover;
            if (doCover)
            {
                for (int k = ch.Start; k < ch.End; k++)
                {
                    if (p.Around(c, k, out tx[k], out ty[k], out tz[k])) anyW = true;
                    else wrap[k] = 0;
                }
            }
            else
            {
                for (int k = ch.Start; k < ch.End; k++) wrap[k] = 0;
            }
            ch.AnyWrap = anyW;
            skinChunks[i] = ch;
        };
        static readonly Action<int> runCarryFinish = delegate(int i)
        {
            Cloth c = batchCloths[i];
            ClothPass p = c.Owner;
            c.AnyMoved = p.CarryFinish(c, c.AnyMoved, p.frameKeep, p.frameMost, p.frameInsideThreshSq);
            c.RoundActive = true;
        };
        static readonly Action<int> runPushChunk = delegate(int i)
        {
            PushChunk ch = pushChunks[i];
            ClothPass p = ch.C.Owner;
            float deep = 0f; int under;
            ch.Hits = p.PushRange(ch.C, ch.Start, ch.End, p.frameMargin, batchFirst, out under, out deep);
            ch.Under = under; ch.Deepest = deep;
            pushChunks[i] = ch;
        };
        static readonly Action<int> runMidChunk = delegate(int i)
        {
            MidChunk ch = midChunks[i];
            ch.Hits.Clear();
            ClothPass p = ch.C.Owner;
            p.PushMiddlesRange(ch.C, ch.Start, ch.End, p.frameMargin, batchFirst, ch.Hits);
        };
        static readonly Action<int> runSmoothChunk = delegate(int i)
        {
            SmoothChunk ch = smoothChunks[i];
            SmoothRange(ch.C, ch.Start, ch.End);
        };
        static readonly Action<int> runWriteCloth = delegate(int i)
        {
            Cloth c = batchCloths[i];
            WriteMath(c, c.AnyMoved);
        };

        internal static void RunBatch(List<ClothPass> passes, WorkPool pool)
        {
            batchCloths.Clear();
            for (int pi = 0; pi < passes.Count; pi++)
            {
                ClothPass p = passes[pi];
                if (!p.clothsPrepared) continue;
                p.Under = p.Left = 0; p.Deepest = p.DeepestLeft = 0f;
                for (int ci = 0; ci < p.cloths.Count; ci++)
                    if (p.cloths[ci].Active) batchCloths.Add(p.cloths[ci]);
            }
            int totalCloths = batchCloths.Count;
            if (totalCloths == 0) return;

            if (NativeAccel.Available)
            {
                bool allNative = true;
                if (batchNativeHandles.Length < totalCloths) batchNativeHandles = new IntPtr[totalCloths * 2];
                for (int i = 0; i < totalCloths; i++)
                {
                    IntPtr h = batchCloths[i].NativeHandle;
                    if (h == IntPtr.Zero) { allNative = false; break; }
                    batchNativeHandles[i] = h;
                }
                if (allNative)
                {
                    SgBatchTimings t;
                    NativeAccel.ClothRunBatch(batchNativeHandles, totalCloths, false, out t);
                    for (int pi = 0; pi < passes.Count; pi++)
                    {
                        ClothPass p = passes[pi];
                        if (p.clothsPrepared && p.nativeBody != IntPtr.Zero)
                            NativeAccel.BodyGetStats(p.nativeBody, out p.Under, out p.Deepest);
                    }
                    for (int i = 0; i < totalCloths; i++)
                        batchCloths[i].NeedUpload = NativeAccel.ClothNeedUpload(batchCloths[i].NativeHandle);
                    return;
                }
            }

            // 1. Chunked SkinCloth + Around, then CarryFinish per Cloth.
            if (pool == null) pool = serialPool;
            int skc = 0;
            for (int i = 0; i < totalCloths; i++)
            {
                Cloth c = batchCloths[i];
                c.AnyMoved = false; // temporarily stores anyWrap
                for (int s = 0; s < c.Count; s += SkinChunkSize)
                {
                    if (skc == skinChunks.Length) Array.Resize(ref skinChunks, skinChunks.Length * 2);
                    int e = s + SkinChunkSize; if (e > c.Count) e = c.Count;
                    skinChunks[skc++] = new SkinChunk { C = c, Start = s, End = e };
                }
            }
            pool.Run(skc, runSkinChunk);
            for (int i = 0; i < skc; i++) if (skinChunks[i].AnyWrap) skinChunks[i].C.AnyMoved = true;
            pool.Run(totalCloths, runCarryFinish);

            // 2. Push -> PushMiddles -> Smooth (up to 3 rounds), chunked across all workers.
            for (int round = 0; round < 3; round++)
            {
                batchFirst = round == 0;
                int pc = 0, mc = 0;
                roundCloths.Clear();
                for (int i = 0; i < totalCloths; i++)
                {
                    Cloth c = batchCloths[i];
                    if (!c.RoundActive) continue;
                    c.RoundHits = 0;
                    roundCloths.Add(c);
                    for (int s = 0; s < c.Count; s += PushChunkSize)
                    {
                        if (pc == pushChunks.Length) Array.Resize(ref pushChunks, pushChunks.Length * 2);
                        int e = s + PushChunkSize; if (e > c.Count) e = c.Count;
                        pushChunks[pc++] = new PushChunk { C = c, Start = s, End = e };
                    }
                    if (!c.Owner.fast && c.PrimCount > 0)
                    {
                        for (int s = 0; s < c.PrimCount; s += MidChunkSize)
                        {
                            if (mc == midChunks.Length) Array.Resize(ref midChunks, midChunks.Length * 2);
                            List<MidHit> buf = midChunks[mc].Hits;
                            if (buf == null) buf = new List<MidHit>(16);
                            int e = s + MidChunkSize; if (e > c.PrimCount) e = c.PrimCount;
                            midChunks[mc++] = new MidChunk { C = c, Start = s, End = e, Hits = buf };
                        }
                    }
                }
                if (roundCloths.Count == 0) break;

                pool.Run(pc, runPushChunk);
                for (int i = 0; i < pc; i++)
                {
                    PushChunk ch = pushChunks[i];
                    ch.C.RoundHits += ch.Hits;
                    if (ch.Under > 0)
                    {
                        ClothPass o = ch.C.Owner;
                        o.Under += ch.Under;
                        if (ch.Deepest > o.Deepest) o.Deepest = ch.Deepest;
                    }
                }
                if (mc > 0)
                {
                    pool.Run(mc, runMidChunk);
                    for (int i = 0; i < roundCloths.Count; i++)
                    {
                        Cloth rc = roundCloths[i];
                        if (++rc.CurTouchStamp == 0) { Array.Clear(rc.MidTouchStamp, 0, rc.MidTouchStamp.Length); rc.CurTouchStamp = 1; }
                    }
                    // Apply rare PushMiddles hits sequentially, re-evaluating any hit whose vertices were already shifted this round.
                    for (int i = 0; i < mc; i++)
                    {
                        List<MidHit> list = midChunks[i].Hits;
                        int hCount = list.Count;
                        if (hCount == 0) continue;
                        Cloth c = midChunks[i].C;
                        ClothPass o = c.Owner;
                        for (int h = 0; h < hCount; h++)
                            if (o.ApplyMidHit(c, list[h], o.frameMargin)) c.RoundHits++;
                    }
                }

                int maxSmooth = 0;
                int sc = 0;
                for (int i = 0; i < roundCloths.Count; i++)
                {
                    Cloth c = roundCloths[i];
                    if (c.RoundHits == 0) { c.RoundActive = false; continue; }
                    c.AnyMoved = true;
                    if (round < 2)
                    {
                        int sr = round == 0 ? c.Owner.spread : (c.Owner.spread < 3 ? c.Owner.spread : 3);
                        if (sr > maxSmooth) maxSmooth = sr;
                        for (int s = 0; s < c.Count; s += SmoothChunkSize)
                        {
                            if (sc == smoothChunks.Length) Array.Resize(ref smoothChunks, smoothChunks.Length * 2);
                            int e = s + SmoothChunkSize; if (e > c.Count) e = c.Count;
                            smoothChunks[sc++] = new SmoothChunk { C = c, Start = s, End = e };
                        }
                    }
                }
                if (round < 2 && sc > 0 && maxSmooth > 0)
                {
                    for (int sr = 0; sr < maxSmooth; sr++)
                    {
                        pool.Run(sc, runSmoothChunk);
                        for (int i = 0; i < roundCloths.Count; i++) if (roundCloths[i].RoundActive) SwapDisp(roundCloths[i]);
                    }
                }
            }

            // 3. Inverse 3x3 write-back to output array (last batch of the frame: sleep workers immediately after!).
            pool.Run(totalCloths, runWriteCloth, false);
        }

        // Start from last frame's move, fading: cloth glides back instead of dropping.
        bool Carry(Cloth c, float keep, float most, float insideThreshSq)
        {
            int count = c.Count;
            int[] wrap = c.Wrap; float[] tx = c.Tx, ty = c.Ty, tz = c.Tz;
            bool doCover = cover, anyWrap = false;
            for (int i = 0; i < count; i++)
            {
                if (doCover && Around(c, i, out tx[i], out ty[i], out tz[i])) anyWrap = true;
                else wrap[i] = 0;
            }
            return CarryFinish(c, anyWrap, keep, most, insideThreshSq);
        }

        bool CarryFinish(Cloth c, bool anyWrap, float keep, float most, float insideThreshSq)
        {
            bool any = false;
            int count = c.Count;
            int[] wrap = c.Wrap, start = c.Start, near = c.Near;
            float[] tx = c.Tx, ty = c.Ty, tz = c.Tz, dx = c.Dx, dy = c.Dy, dz = c.Dz;
            bool[] round = c.Round;
            if (anyWrap)
            {
                for (int i = 0; i < count; i++)
                {
                    if (wrap[i] == 0) continue; int with = 0, all = start[i + 1] - start[i];
                    for (int k = start[i]; k < start[i + 1]; k++) if (wrap[near[k]] != 0) with++;
                    if (with * 4 < all * (round[i] ? 1 : 2)) wrap[i] = -wrap[i];
                }
            }
            bool moved = c.Moved;
            float[] hxA = c.Hx, hyA = c.Hy, hzA = c.Hz, M = c.M;
            for (int i = 0; i < count; i++)
            {
                int wi = wrap[i];
                if (wi < 0) wrap[i] = wi = 0;
                float x = 0f, y = 0f, z = 0f;
                if (moved)
                {
                    float hx = hxA[i], hy = hyA[i], hz = hzA[i];
                    if (hx != 0f || hy != 0f || hz != 0f)
                    {
                        int o = i * 9;
                        x = M[o] * hx + M[o + 1] * hy + M[o + 2] * hz;
                        y = M[o + 3] * hx + M[o + 4] * hy + M[o + 5] * hz;
                        z = M[o + 6] * hx + M[o + 7] * hy + M[o + 8] * hz;
                        float lSq = x * x + y * y + z * z;
                        if (lSq >= 1e-10f)
                        {
                            // Exact algebraic identity: if 1 - most/l <= keep (i.e. l <= most/(1-keep)),
                            // Math.Max(keep, 1 - most/l) == keep regardless of Inside(c, i).
                            float k = keep;
                            if (lSq > insideThreshSq)
                            {
                                float alt = 1f - most / (float)Math.Sqrt(lSq);
                                if (alt > keep && (wi > 0 || Inside(c, i))) k = alt;
                            }
                            x *= k; y *= k; z *= k;
                        }
                        else { x = y = z = 0f; }
                    }
                }
                if (wi > 0) { float f = round[i] ? .35f : 1f; x += (tx[i] - x) * f; y += (ty[i] - y) * f; z += (tz[i] - z) * f; }
                round[i] = wi > 0;
                dx[i] = x; dy[i] = y; dz[i] = z;
                if (x != 0f || y != 0f || z != 0f) any = true;
            }
            return any;
        }

        bool Inside(Cloth c, int i)
        {
            int hit; float height; return Skin(c.Px[i], c.Py[i], c.Pz[i], 0, 0, 0, 2, out hit, out height) && height < gapSkin;
        }

        bool Outward(Cloth c, int i, Limb m, out float sx, out float sy, out float sz)
        {
            float ox = c.Ox[i], oy = c.Oy[i], oz = c.Oz[i];
            if (m != null)
            {
                sx = m.S00 * ox + m.S01 * oy + m.S02 * oz;
                sy = m.S10 * ox + m.S11 * oy + m.S12 * oz;
                sz = m.S20 * ox + m.S21 * oy + m.S22 * oz;
                float along = (sx * m.Ax + sy * m.Ay + sz * m.Az) * m.InvLengthSq;
                sx -= m.Ax * along; sy -= m.Ay * along; sz -= m.Az * along;
            }
            else
            {
                sx = hip00 * ox + hip01 * oy + hip02 * oz;
                sy = hip10 * ox + hip11 * oy + hip12 * oz;
                sz = hip20 * ox + hip21 * oy + hip22 * oz;
            }
            float lSq = sx * sx + sy * sy + sz * sz;
            if (lSq < 1e-10f) return false;
            float invL = 1f / (float)Math.Sqrt(lSq); sx *= invL; sy *= invL; sz *= invL; return true;
        }

        bool Around(Cloth c, int i, out float tx, out float ty, out float tz)
        {
            tx = ty = tz = 0; float x = c.Px[i], y = c.Py[i], z = c.Pz[i]; int held = c.Wrap[i]; c.Wrap[i] = 0;
            int limbCount = limbs.Count;
            int bestL = -1;
            float bestScore = 1e9f;
            float bestDx = 0f, bestDy = 0f, bestDz = 0f, bestThick = 0f, bestDSq = 0f, bestSx = 0f, bestSy = 0f, bestSz = 0f, bestDot = 0f;
            for (int l = 0; l < limbCount; l++)
            {
                bool mine = held == l + 1;
                Limb m = limbs[l];
                float dx = x - m.Pax, dy = y - m.Pay, dz = z - m.Paz;
                float t = (dx * m.Ax + dy * m.Ay + dz * m.Az) * m.InvLengthSq;
                float from = m.Hip ? (mine ? .12f : .2f) : (mine ? -.2f : -.14f);
                if (t < from || t > (mine ? 1.2f : 1.14f)) continue;
                dx -= m.Ax * t; dy -= m.Ay * t; dz -= m.Az * t;
                int slice = (int)(t * 8f); if (slice < 0) slice = 0; else if (slice > 7) slice = 7;
                float thick = m.Radius[slice];
                if (thick <= 1e-5f) continue;
                float dSq = dx * dx + dy * dy + dz * dz;
                float maxR = thick * (mine ? 1.25f : 1.02f);
                if (dSq > maxR * maxR) continue;
                float sx, sy, sz; if (!Outward(c, i, m, out sx, out sy, out sz)) continue;
                float dot = dx * sx + dy * sy + dz * sz; if (dot > thick * (mine ? .05f : -.25f)) continue;
                float ratio = (float)Math.Sqrt(dSq) / thick;
                float score = mine ? ratio * .85f : ratio;
                if (score < bestScore)
                {
                    bestScore = score; bestL = l;
                    bestDx = dx; bestDy = dy; bestDz = dz; bestThick = thick; bestDSq = dSq;
                    bestSx = sx; bestSy = sy; bestSz = sz; bestDot = dot;
                }
            }
            if (bestL < 0) return false;
            float d = (float)Math.Sqrt(bestDSq);
            float ux = bestDx - (bestDot < 0 ? 2 * bestDot * bestSx : 0), uy = bestDy - (bestDot < 0 ? 2 * bestDot * bestSy : 0), uz = bestDz - (bestDot < 0 ? 2 * bestDot * bestSz : 0);
            float blend = d < bestThick ? d / bestThick : 1f;
            float ulSq = ux * ux + uy * uy + uz * uz;
            if (ulSq > 1e-12f) { float invU = blend / (float)Math.Sqrt(ulSq); float ob = 1f - blend; ux = ux * invU + bestSx * ob; uy = uy * invU + bestSy * ob; uz = uz * invU + bestSz * ob; } else { ux = bestSx; uy = bestSy; uz = bestSz; }
            ulSq = ux * ux + uy * uy + uz * uz;
            if (ulSq < 1e-10f) { ux = bestSx; uy = bestSy; uz = bestSz; } else { float invU = 1f / (float)Math.Sqrt(ulSq); ux *= invU; uy *= invU; uz *= invU; }
            float qx = x - bestDx + ux * bestThick, qy = y - bestDy + uy * bestThick, qz = z - bestDz + uz * bestThick, height; int hit;
            if (Skin(qx, qy, qz, ux, uy, uz, 2, out hit, out height))
            {
                float back = c.Gap[i] + gapSkin - height;
                if (back > MaxSkinBack) back = MaxSkinBack; else if (back < -MaxSkinBack) back = -MaxSkinBack;
                int hp = hit * 6; qx += gridPts[hp + 3] * back; qy += gridPts[hp + 4] * back; qz += gridPts[hp + 5] * back;
            }
            tx = qx - x; ty = qy - y; tz = qz - z;
            float maxD = bestThick * 2.1f + .02f;
            if (maxD > MaxWorldDisp) maxD = MaxWorldDisp;
            float tSq = tx * tx + ty * ty + tz * tz;
            if (tSq > maxD * maxD) { float sc = maxD / (float)Math.Sqrt(tSq); tx *= sc; ty *= sc; tz *= sc; }
            c.Wrap[i] = bestL + 1; return true;
        }

        unsafe void PushMiddlesRange(Cloth c, int startIdx, int endIdx, float margin, bool first, List<MidHit> outHits)
        {
            if (startIdx >= endIdx) return;
            float gap = margin * .5f, gapPlus = gap + .005f;
            float mnX = minX, mnY = minY, mnZ = minZ;
            int lgx = gx, lgy = gy, lgz = gz;
            fixed (int* primA = c.PrimA, primB = c.PrimB, primC = c.PrimC, cs = cellStart)
            fixed (byte* primType = c.PrimType)
            fixed (bool* primLastHit = c.PrimLastHit, ptChanged = c.PtChanged)
            fixed (float* Wx = c.Wx, Wy = c.Wy, Wz = c.Wz, High = c.High, Sx = c.Sx, Sy = c.Sy, Sz = c.Sz, gp = gridPts)
            {
                for (int p = startIdx; p < endIdx; p++)
                {
                    byte type = primType[p];
                    int a = primA[p], b = primB[p];
                    if (type <= 2)
                    {
                        if (!first && !primLastHit[p] && !ptChanged[a] && !ptChanged[b]) continue;
                        primLastHit[p] = false;
                        float ha = High[a], hb = High[b];
                        float low = ha < hb ? ha : hb;
                        if (low > .035f) continue;
                        float pax = Wx[a], pay = Wy[a], paz = Wz[a];
                        float pbx = Wx[b], pby = Wy[b], pbz = Wz[b];
                        float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
                        float far = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
                        if (low > gapPlus + far * 3.5f) continue;
                        float sax = Sx[a], say = Sy[a], saz = Sz[a], sbx = Sx[b], sby = Sy[b], sbz = Sz[b];
                        bool hitAny = false;
                        int samples = type == 2 ? 3 : 1;
                        for (int si = 0; si < samples; si++)
                        {
                            float u, v, invNorm;
                            if (si == 0) { u = .5f; v = .5f; invNorm = 2f; }
                            else if (si == 1) { u = .75f; v = .25f; invNorm = 1.6f; }
                            else { u = .25f; v = .75f; invNorm = 1.6f; }
                            float sx = sax * u + sbx * v, sy = say * u + sby * v, sz = saz * u + sbz * v;
                            float lSq = sx * sx + sy * sy + sz * sz; if (lSq < 1e-10f) continue;
                            float invL = 1f / (float)Math.Sqrt(lSq);
                            sx *= invL; sy *= invL; sz *= invL;
                            float x = pax * u + pbx * v, y = pay * u + pby * v, z = paz * u + pbz * v;
                            float fx = (x - mnX) * InvCell; int ci = (int)fx; if (fx < ci) ci--; if (ci < -1 || ci > lgx) continue;
                            float fy = (y - mnY) * InvCell; int cj = (int)fy; if (fy < cj) cj--; if (cj < -1 || cj > lgy) continue;
                            float fz = (z - mnZ) * InvCell; int cl = (int)fz; if (fz < cl) cl--; if (cl < -1 || cl > lgz) continue;
                            int i0 = ci > 0 ? ci - 1 : 0, i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
                            int j0 = cj > 0 ? cj - 1 : 0, j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
                            int l0 = cl > 0 ? cl - 1 : 0, l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
                            int hit = -1; float best = 1e9f;
                            for (int ii = i0; ii <= i1; ii++)
                            {
                                int iBase = ii * lgy;
                                for (int jj = j0; jj <= j1; jj++)
                                {
                                    int row = (iBase + jj) * lgz;
                                    int s = cs[row + l0], e = cs[row + l1 + 1];
                                    float* ptr = gp + s * 6;
                                    for (; s < e; s++, ptr += 6)
                                    {
                                        float dx = x - ptr[0], dy = y - ptr[1], dz = z - ptr[2], q = dx * dx + dy * dy + dz * dz;
                                        if (q >= best || ptr[3] * sx + ptr[4] * sy + ptr[5] * sz < -.15f) continue;
                                        best = q; hit = s;
                                    }
                                }
                            }
                            if (hit < 0) continue;
                            float* hp = gp + hit * 6;
                            float ex = x - hp[0], ey = y - hp[1], ez = z - hp[2];
                            float height = ex * hp[3] + ey * hp[4] + ez * hp[5];
                            if (height >= gap || height < -Reach) continue;
                            if (ex * ex + ey * ey + ez * ez - height * height > CellSq) continue;
                            outHits.Add(new MidHit { A = a, B = b, D = a, U = u, V = v, W = 0f, InvNorm = invNorm, Hit = hit, By = (gap - height) * invNorm, IsTri = false });
                            hitAny = true;
                        }
                        primLastHit[p] = hitAny;
                    }
                    else
                    {
                        int d = primC[p];
                        if (!first && !primLastHit[p] && !ptChanged[a] && !ptChanged[b] && !ptChanged[d]) continue;
                        primLastHit[p] = false;
                        float ha = High[a], hb = High[b], hd = High[d];
                        float low = ha < hb ? ha : hb; if (hd < low) low = hd;
                        if (low > .035f) continue;
                        float pax = Wx[a], pay = Wy[a], paz = Wz[a];
                        float pbx = Wx[b], pby = Wy[b], pbz = Wz[b];
                        float pdx = Wx[d], pdy = Wy[d], pdz = Wz[d];
                        float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
                        float far = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
                        float ex1 = pax - pdx, ey1 = pay - pdy, ez1 = paz - pdz;
                        float f1 = ex1 * ex1 + ey1 * ey1 + ez1 * ez1;
                        if (f1 > far) far = f1;
                        if (low > gapPlus + far * 3.5f) continue;
                        float sax = Sx[a], say = Sy[a], saz = Sz[a], sbx = Sx[b], sby = Sy[b], sbz = Sz[b], sdx = Sx[d], sdy = Sy[d], sdz = Sz[d];
                        bool hitAny = false;
                        int samples = type == 4 ? 4 : 1;
                        for (int si = 0; si < samples; si++)
                        {
                            float u, v, w, invNorm;
                            if (si == 0) { u = v = w = 1f / 3f; invNorm = 3f; }
                            else if (si == 1) { u = .6f; v = .2f; w = .2f; invNorm = 1f / 0.44f; }
                            else if (si == 2) { u = .2f; v = .6f; w = .2f; invNorm = 1f / 0.44f; }
                            else { u = .2f; v = .2f; w = .6f; invNorm = 1f / 0.44f; }
                            float sx = sax * u + sbx * v + sdx * w, sy = say * u + sby * v + sdy * w, sz = saz * u + sbz * v + sdz * w;
                            float lSq = sx * sx + sy * sy + sz * sz; if (lSq < 1e-10f) continue;
                            float invL = 1f / (float)Math.Sqrt(lSq);
                            sx *= invL; sy *= invL; sz *= invL;
                            float x = pax * u + pbx * v + pdx * w, y = pay * u + pby * v + pdy * w, z = paz * u + pbz * v + pdz * w;
                            float fx = (x - mnX) * InvCell; int ci = (int)fx; if (fx < ci) ci--; if (ci < -1 || ci > lgx) continue;
                            float fy = (y - mnY) * InvCell; int cj = (int)fy; if (fy < cj) cj--; if (cj < -1 || cj > lgy) continue;
                            float fz = (z - mnZ) * InvCell; int cl = (int)fz; if (fz < cl) cl--; if (cl < -1 || cl > lgz) continue;
                            int i0 = ci > 0 ? ci - 1 : 0, i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
                            int j0 = cj > 0 ? cj - 1 : 0, j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
                            int l0 = cl > 0 ? cl - 1 : 0, l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
                            int hit = -1; float best = 1e9f;
                            for (int ii = i0; ii <= i1; ii++)
                            {
                                int iBase = ii * lgy;
                                for (int jj = j0; jj <= j1; jj++)
                                {
                                    int row = (iBase + jj) * lgz;
                                    int s = cs[row + l0], e = cs[row + l1 + 1];
                                    float* ptr = gp + s * 6;
                                    for (; s < e; s++, ptr += 6)
                                    {
                                        float dx = x - ptr[0], dy = y - ptr[1], dz = z - ptr[2], q = dx * dx + dy * dy + dz * dz;
                                        if (q >= best || ptr[3] * sx + ptr[4] * sy + ptr[5] * sz < -.15f) continue;
                                        best = q; hit = s;
                                    }
                                }
                            }
                            if (hit < 0) continue;
                            float* hp = gp + hit * 6;
                            float ex = x - hp[0], ey = y - hp[1], ez = z - hp[2];
                            float height = ex * hp[3] + ey * hp[4] + ez * hp[5];
                            if (height >= gap || height < -Reach) continue;
                            if (ex * ex + ey * ey + ez * ez - height * height > CellSq) continue;
                            outHits.Add(new MidHit { A = a, B = b, D = d, U = u, V = v, W = w, InvNorm = invNorm, Hit = hit, By = (gap - height) * invNorm, IsTri = true });
                            hitAny = true;
                        }
                        primLastHit[p] = hitAny;
                    }
                }
            }
        }

        bool ApplyMidHit(Cloth c, MidHit mh, float margin)
        {
            int stamp = c.CurTouchStamp;
            int[] stamps = c.MidTouchStamp;
            int hit = mh.Hit;
            float by = mh.By;
            if (stamps[mh.A] == stamp || stamps[mh.B] == stamp || (mh.IsTri && stamps[mh.D] == stamp))
            {
                float gap = margin * .5f, gapPlus = gap + .005f;
                float ha = c.High[mh.A], hb = c.High[mh.B], low = ha < hb ? ha : hb;
                if (mh.IsTri && c.High[mh.D] < low) low = c.High[mh.D];
                if (low > .035f) return false;
                float pax = c.Wx[mh.A], pay = c.Wy[mh.A], paz = c.Wz[mh.A];
                float pbx = c.Wx[mh.B], pby = c.Wy[mh.B], pbz = c.Wz[mh.B];
                float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
                float far = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
                float x, y, z, sx, sy, sz;
                if (mh.IsTri)
                {
                    float pdx = c.Wx[mh.D], pdy = c.Wy[mh.D], pdz = c.Wz[mh.D];
                    float ex1 = pax - pdx, ey1 = pay - pdy, ez1 = paz - pdz;
                    float f1 = ex1 * ex1 + ey1 * ey1 + ez1 * ez1;
                    if (f1 > far) far = f1;
                    if (low > gapPlus + far * 3.5f) return false;
                    sx = c.Sx[mh.A] * mh.U + c.Sx[mh.B] * mh.V + c.Sx[mh.D] * mh.W;
                    sy = c.Sy[mh.A] * mh.U + c.Sy[mh.B] * mh.V + c.Sy[mh.D] * mh.W;
                    sz = c.Sz[mh.A] * mh.U + c.Sz[mh.B] * mh.V + c.Sz[mh.D] * mh.W;
                    x = pax * mh.U + pbx * mh.V + pdx * mh.W;
                    y = pay * mh.U + pby * mh.V + pdy * mh.W;
                    z = paz * mh.U + pbz * mh.V + pdz * mh.W;
                }
                else
                {
                    if (low > gapPlus + far * 3.5f) return false;
                    sx = c.Sx[mh.A] * mh.U + c.Sx[mh.B] * mh.V;
                    sy = c.Sy[mh.A] * mh.U + c.Sy[mh.B] * mh.V;
                    sz = c.Sz[mh.A] * mh.U + c.Sz[mh.B] * mh.V;
                    x = pax * mh.U + pbx * mh.V;
                    y = pay * mh.U + pby * mh.V;
                    z = paz * mh.U + pbz * mh.V;
                }
                float lSq = sx * sx + sy * sy + sz * sz;
                if (lSq < 1e-10f) return false;
                float invL = 1f / (float)Math.Sqrt(lSq);
                float height;
                if (!SkinRing1(x, y, z, sx * invL, sy * invL, sz * invL, out hit, out height)) return false;
                if (height >= gap || height < -Reach) return false;
                int hp = hit * 6;
                float ex = x - gridPts[hp], ey = y - gridPts[hp + 1], ez = z - gridPts[hp + 2];
                if (ex * ex + ey * ey + ez * ez - height * height > CellSq) return false;
                by = (gap - height) * mh.InvNorm;
            }
            Shift(c, mh.A, hit, by * mh.U);
            Shift(c, mh.B, hit, by * mh.V);
            stamps[mh.A] = stamp;
            stamps[mh.B] = stamp;
            if (mh.W > 0f) { Shift(c, mh.D, hit, by * mh.W); stamps[mh.D] = stamp; }
            return true;
        }
        readonly List<MidHit> serialMidHits = new List<MidHit>(32);
        int PushMiddlesSerial(Cloth c, float margin, bool first)
        {
            serialMidHits.Clear();
            PushMiddlesRange(c, 0, c.PrimCount, margin, first, serialMidHits);
            if (++c.CurTouchStamp == 0) { Array.Clear(c.MidTouchStamp, 0, c.MidTouchStamp.Length); c.CurTouchStamp = 1; }
            int applied = 0, n = serialMidHits.Count;
            for (int h = 0; h < n; h++)
                if (ApplyMidHit(c, serialMidHits[h], margin)) applied++;
            return applied;
        }

        void Shift(Cloth c, int i, int hit, float by)
        {
            if (by > MaxMidShift) by = MaxMidShift; else if (by < 0f) return;
            int hp = hit * 6;
            float nx = gridPts[hp + 3], ny = gridPts[hp + 4], nz = gridPts[hp + 5];
            float dx = c.Dx[i] + nx * by, dy = c.Dy[i] + ny * by, dz = c.Dz[i] + nz * by;
            float dSq = dx * dx + dy * dy + dz * dz;
            if (dSq > MaxWorldDisp * MaxWorldDisp) { float sc = MaxWorldDisp / (float)Math.Sqrt(dSq); dx *= sc; dy *= sc; dz *= sc; }
            c.Dx[i] = dx; c.Dy[i] = dy; c.Dz[i] = dz;
            c.Wx[i] = c.Px[i] + dx; c.Wy[i] = c.Py[i] + dy; c.Wz[i] = c.Pz[i] + dz;
            c.Nx[i] = nx; c.Ny[i] = ny; c.Nz[i] = nz; c.Held[i] = true; c.Need[i] = dx * nx + dy * ny + dz * nz;
        }

        void SkinBodyMath()
        {
            float[] f = bodyFlat;
            int[] bbA = bb; float[] bwA = bw; byte[] wcA = bodyWCount;
            float[] bxA = bx, byA = by, bzA = bz, bnxA = bnx, bnyA = bny, bnzA = bnz;
            float[] wxA = wx, wyA = wy, wzA = wz, wnxA = wnx, wnyA = wny, wnzA = wnz;
            int count = bodyCount;
            float ax = 1e9f, ay = 1e9f, az = 1e9f, cx = -1e9f, cy = -1e9f, cz = -1e9f;
            for (int k = 0; k < count; k++)
            {
                float x = bxA[k], y = byA[k], z = bzA[k], nx = bnxA[k], ny = bnyA[k], nz = bnzA[k];
                float px, py, pz, qx, qy, qz;
                int j = k * 4, wc = wcA[k];
                if (wc == 1)
                {
                    int m = bbA[j] * 12;
                    float a = f[m], b = f[m + 1], c = f[m + 2], d = f[m + 4], g = f[m + 5], h = f[m + 6], i = f[m + 8], o = f[m + 9], q = f[m + 10];
                    px = a * x + b * y + c * z + f[m + 3]; py = d * x + g * y + h * z + f[m + 7]; pz = i * x + o * y + q * z + f[m + 11];
                    qx = a * nx + b * ny + c * nz; qy = d * nx + g * ny + h * nz; qz = i * nx + o * ny + q * nz;
                }
                else
                {
                    px = py = pz = qx = qy = qz = 0f;
                    for (int e = j + wc; j < e; j++)
                    {
                        float w = bwA[j];
                        int m = bbA[j] * 12;
                        float a = f[m], b = f[m + 1], c = f[m + 2], d = f[m + 4], g = f[m + 5], h = f[m + 6], i = f[m + 8], o = f[m + 9], q = f[m + 10];
                        px += w * (a * x + b * y + c * z + f[m + 3]); py += w * (d * x + g * y + h * z + f[m + 7]); pz += w * (i * x + o * y + q * z + f[m + 11]);
                        qx += w * (a * nx + b * ny + c * nz); qy += w * (d * nx + g * ny + h * nz); qz += w * (i * nx + o * ny + q * nz);
                    }
                }
                float lSq = qx * qx + qy * qy + qz * qz;
                float invL = lSq > 1e-18f ? 1f / (float)Math.Sqrt(lSq) : 1f;
                wxA[k] = px; wyA[k] = py; wzA[k] = pz; wnxA[k] = qx * invL; wnyA[k] = qy * invL; wnzA[k] = qz * invL;
                if (px < ax) ax = px; if (py < ay) ay = py; if (pz < az) az = pz; if (px > cx) cx = px; if (py > cy) cy = py; if (pz > cz) cz = pz;
            }
            minX = ax; minY = ay; minZ = az;
            int lgx = (int)((cx - ax) * InvCell) + 1; if (lgx > 96) lgx = 96;
            int lgy = (int)((cy - ay) * InvCell) + 1; if (lgy > 96) lgy = 96;
            int lgz = (int)((cz - az) * InvCell) + 1; if (lgz > 96) lgz = 96;
            gx = lgx; gy = lgy; gz = lgz;
            maxX = ax + lgx * Cell; maxY = ay + lgy * Cell; maxZ = az + lgz * Cell;
            int cells = lgx * lgy * lgz;
            if (cellStart.Length < cells + 1) cellStart = new int[cells + 1]; else Array.Clear(cellStart, 0, cells + 1);
            int[] cs = cellStart, co = cellOf;
            float[] gp = gridPts;
            int gx1 = lgx - 1, gy1 = lgy - 1, gz1 = lgz - 1;
            for (int k = 0; k < count; k++)
            {
                int i = (int)((wxA[k] - ax) * InvCell); if (i > gx1) i = gx1;
                int j = (int)((wyA[k] - ay) * InvCell); if (j > gy1) j = gy1;
                int l = (int)((wzA[k] - az) * InvCell); if (l > gz1) l = gz1;
                int cell = (i * lgy + j) * lgz + l;
                co[k] = cell; cs[cell]++;
            }
            int sum = 0; for (int i = 0; i < cells; i++) { sum += cs[i]; cs[i] = sum; }
            cs[cells] = sum;
            for (int k = count - 1; k >= 0; k--)
            {
                int dst = (--cs[co[k]]) * 6;
                gp[dst] = wxA[k]; gp[dst + 1] = wyA[k]; gp[dst + 2] = wzA[k];
                gp[dst + 3] = wnxA[k]; gp[dst + 4] = wnyA[k]; gp[dst + 5] = wnzA[k];
            }
        }

        void Measure(Limb limb)
        {
            for (int k = 0; k < bodyCount; k++)
            {
#if COM3D2
                bool mine = false; string want = bodyBones[limb.Bone].name; int side = SideOf(want), part = PartOf(want);
                for (int j = k * 4; j < k * 4 + 4; j++) if (bw[j] > .4f && bodyBones[bb[j]] != null) { string n = bodyBones[bb[j]].name; if (PartOf(n) == part && SideOf(n) == side) mine = true; }
#else
                bool mine = false; string want = bodyBones[limb.Bone].name; char side = want[want.Length - 1]; string part = want.Contains("thigh") ? "thigh" : "leg";
                for (int j = k * 4; j < k * 4 + 4; j++) if (bw[j] > .4f && bodyBones[bb[j]] != null) { string n = bodyBones[bb[j]].name; if (n.Contains(part) && n[n.Length - 1] == side) mine = true; }
#endif
                if (!mine) continue;
                Vector3 d = new Vector3(wx[k], wy[k], wz[k]) - limb.Pa; float t = Vector3.Dot(d, limb.Axis) / limb.LengthSq; if (t < 0 || t > 1) continue;
                float r = (d - limb.Axis * t).magnitude; int at = Math.Min(7, (int)(t * 8)); if (r > limb.Radius[at]) limb.Radius[at] = r;
            }
            foreach (float r in limb.Radius) limb.Largest = Mathf.Max(limb.Largest, r);
            for (int i = 0; i < 8; i++) if (limb.Radius[i] <= 0) limb.Radius[i] = limb.Largest;
            if (limb.Largest <= 0) limb.Largest = 1e-4f;
        }

        static void Flat(Matrix4x4 m, float[] f, int i)
        {
            i *= 12; f[i] = m.m00; f[i + 1] = m.m01; f[i + 2] = m.m02; f[i + 3] = m.m03; f[i + 4] = m.m10; f[i + 5] = m.m11; f[i + 6] = m.m12; f[i + 7] = m.m13; f[i + 8] = m.m20; f[i + 9] = m.m21; f[i + 10] = m.m22; f[i + 11] = m.m23;
        }

        static void SkinClothMath(Cloth c) { SkinClothRange(c, 0, c.Count); }
        static unsafe void SkinClothRange(Cloth c, int startIdx, int endIdx)
        {
            if (startIdx >= endIdx) return;
            fixed (float* s = c.Skin, W = c.W, M = c.M, Rx = c.Rx, Ry = c.Ry, Rz = c.Rz, Px = c.Px, Py = c.Py, Pz = c.Pz)
            fixed (int* B = c.B)
            fixed (byte* WC = c.WCount)
            {
                for (int k = startIdx; k < endIdx; k++)
                {
                    float a, b, d, e, f, g, h, i, j, tx, ty, tz;
                    int q = k * 4, wc = WC[k];
                    if (wc == 1)
                    {
                        float* sm = s + B[q] * 12;
                        a = sm[0]; b = sm[1]; d = sm[2]; tx = sm[3];
                        e = sm[4]; f = sm[5]; g = sm[6]; ty = sm[7];
                        h = sm[8]; i = sm[9]; j = sm[10]; tz = sm[11];
                    }
                    else
                    {
                        a = b = d = e = f = g = h = i = j = tx = ty = tz = 0f;
                        for (int end = q + wc; q < end; q++)
                        {
                            float w = W[q];
                            float* sm = s + B[q] * 12;
                            a += w * sm[0]; b += w * sm[1]; d += w * sm[2]; tx += w * sm[3];
                            e += w * sm[4]; f += w * sm[5]; g += w * sm[6]; ty += w * sm[7];
                            h += w * sm[8]; i += w * sm[9]; j += w * sm[10]; tz += w * sm[11];
                        }
                    }
                    float* mo = M + k * 9; mo[0] = a; mo[1] = b; mo[2] = d; mo[3] = e; mo[4] = f; mo[5] = g; mo[6] = h; mo[7] = i; mo[8] = j;
                    float x = Rx[k], y = Ry[k], z = Rz[k];
                    Px[k] = a * x + b * y + d * z + tx; Py[k] = e * x + f * y + g * z + ty; Pz[k] = h * x + i * y + j * z + tz;
                }
            }
        }

        // Fast dedicated rings=1 query (3x3x3 cells) using raw pointers (no Mono bounds checks).
        unsafe bool SkinRing1(float x, float y, float z, float sx, float sy, float sz, out int hit, out float height)
        {
            hit = -1; height = 0f;
            float fx = (x - minX) * InvCell; int ci = (int)fx; if (fx < ci) ci--;
            int lgx = gx; if (ci < -1 || ci > lgx) return false;
            float fy = (y - minY) * InvCell; int cj = (int)fy; if (fy < cj) cj--;
            int lgy = gy; if (cj < -1 || cj > lgy) return false;
            float fz = (z - minZ) * InvCell; int cl = (int)fz; if (fz < cl) cl--;
            int lgz = gz; if (cl < -1 || cl > lgz) return false;
            int i0 = ci > 0 ? ci - 1 : 0, i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
            int j0 = cj > 0 ? cj - 1 : 0, j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
            int l0 = cl > 0 ? cl - 1 : 0, l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
            float best = 1e9f;
            fixed (int* cs = cellStart)
            fixed (float* gp = gridPts)
            {
                for (int i = i0; i <= i1; i++)
                {
                    int iBase = i * lgy;
                    for (int j = j0; j <= j1; j++)
                    {
                        int row = (iBase + j) * lgz;
                        int s = cs[row + l0], e = cs[row + l1 + 1];
                        float* ptr = gp + s * 6;
                        for (; s < e; s++, ptr += 6)
                        {
                            float dx = x - ptr[0], dy = y - ptr[1], dz = z - ptr[2], q = dx * dx + dy * dy + dz * dz;
                            if (q >= best || ptr[3] * sx + ptr[4] * sy + ptr[5] * sz < -.15f) continue;
                            best = q; hit = s;
                        }
                    }
                }
                if (hit < 0) return false;
                float* hp = gp + hit * 6;
                height = (x - hp[0]) * hp[3] + (y - hp[1]) * hp[4] + (z - hp[2]) * hp[5];
                return true;
            }
        }

        bool Skin(float x, float y, float z, float sx, float sy, float sz, int rings, out int hit, out float height)
        {
            hit = -1; height = 0f; float best = 1e9f;
            float fx = (x - minX) * InvCell; int ci = (int)fx; if (fx < ci) ci--;
            float fy = (y - minY) * InvCell; int cj = (int)fy; if (fy < cj) cj--;
            float fz = (z - minZ) * InvCell; int cl = (int)fz; if (fz < cl) cl--;
            int lgx = gx, lgy = gy, lgz = gz;
            if (ci < -rings || cj < -rings || cl < -rings || ci >= lgx + rings || cj >= lgy + rings || cl >= lgz + rings) return false;
            int[] cs = cellStart;
            float[] gp = gridPts;
            if (rings == 2)
            {
                int r1i0 = ci > 0 ? ci - 1 : 0, r1i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
                int r1j0 = cj > 0 ? cj - 1 : 0, r1j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
                int r1l0 = cl > 0 ? cl - 1 : 0, r1l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
                if (r1i0 <= r1i1 && r1j0 <= r1j1 && r1l0 <= r1l1)
                {
                    for (int i = r1i0; i <= r1i1; i++)
                    {
                        int iBase = i * lgy;
                        for (int j = r1j0; j <= r1j1; j++)
                        {
                            int row = (iBase + j) * lgz;
                            for (int s = cs[row + r1l0], e = cs[row + r1l1 + 1]; s < e; s++)
                            {
                                int p = s * 6;
                                float dx = x - gp[p], dy = y - gp[p + 1], dz = z - gp[p + 2], q = dx * dx + dy * dy + dz * dz;
                                if (q >= best || gp[p + 3] * sx + gp[p + 4] * sy + gp[p + 5] * sz < -.15f) continue;
                                best = q; hit = s;
                            }
                        }
                    }
                    if (hit >= 0 && best <= CellSq)
                    {
                        int hp0 = hit * 6;
                        height = (x - gp[hp0]) * gp[hp0 + 3] + (y - gp[hp0 + 1]) * gp[hp0 + 4] + (z - gp[hp0 + 2]) * gp[hp0 + 5];
                        return true;
                    }
                }
            }
            int i0 = ci - rings; if (i0 < 0) i0 = 0;
            int i1 = ci + rings; if (i1 >= lgx) i1 = lgx - 1;
            int j0 = cj - rings; if (j0 < 0) j0 = 0;
            int j1 = cj + rings; if (j1 >= lgy) j1 = lgy - 1;
            int l0 = cl - rings; if (l0 < 0) l0 = 0;
            int l1 = cl + rings; if (l1 >= lgz) l1 = lgz - 1;
            for (int i = i0; i <= i1; i++)
            {
                int iBase = i * lgy;
                for (int j = j0; j <= j1; j++)
                {
                    int row = (iBase + j) * lgz;
                    for (int s = cs[row + l0], e = cs[row + l1 + 1]; s < e; s++)
                    {
                        int p = s * 6;
                        float dx = x - gp[p], dy = y - gp[p + 1], dz = z - gp[p + 2], q = dx * dx + dy * dy + dz * dz;
                        if (q >= best || gp[p + 3] * sx + gp[p + 4] * sy + gp[p + 5] * sz < -.15f) continue;
                        best = q; hit = s;
                    }
                }
            }
            if (hit < 0) return false;
            int hp = hit * 6;
            height = (x - gp[hp]) * gp[hp + 3] + (y - gp[hp + 1]) * gp[hp + 4] + (z - gp[hp + 2]) * gp[hp + 5];
            return true;
        }

        unsafe int PushRange(Cloth c, int startIdx, int endIdx, float margin, bool first, out int underCount, out float deepest)
        {
            int hits = 0; underCount = 0; deepest = 0f;
            if (startIdx >= endIdx) return 0;
            int limbCount = limbs.Count;
            float mnX = minX, mnY = minY, mnZ = minZ;
            int lgx = gx, lgy = gy, lgz = gz;
            float bMinX = mnX - Cell, bMinY = mnY - Cell, bMinZ = mnZ - Cell;
            float bMaxX = maxX + Cell, bMaxY = maxY + Cell, bMaxZ = maxZ + Cell;
            float oMinX = bMinX - .15f, oMinY = bMinY - .15f, oMinZ = bMinZ - .15f;
            float oMaxX = bMaxX + .15f, oMaxY = bMaxY + .15f, oMaxZ = bMaxZ + .15f;
            float h00 = hip00, h01 = hip01, h02 = hip02, h10 = hip10, h11 = hip11, h12 = hip12, h20 = hip20, h21 = hip21, h22 = hip22;
            fixed (int* cs = cellStart)
            fixed (float* gp = gridPts, Px = c.Px, Py = c.Py, Pz = c.Pz, Dx = c.Dx, Dy = c.Dy, Dz = c.Dz,
                Wx = c.Wx, Wy = c.Wy, Wz = c.Wz, Ox = c.Ox, Oy = c.Oy, Oz = c.Oz,
                Gap = c.Gap, Need = c.Need, High = c.High, Sx = c.Sx, Sy = c.Sy, Sz = c.Sz,
                Nx = c.Nx, Ny = c.Ny, Nz = c.Nz, lx = c.LastPushX, ly = c.LastPushY, lz = c.LastPushZ,
                lmx = c.LastMidX, lmy = c.LastMidY, lmz = c.LastMidZ)
            fixed (bool* Held = c.Held, lastHit = c.LastHit, ptChanged = c.PtChanged)
            {
                for (int i = startIdx; i < endIdx; i++)
                {
                    float x = Px[i] + Dx[i], y = Py[i] + Dy[i], z = Pz[i] + Dz[i];
                    if (!first && !lastHit[i] && x == lx[i] && y == ly[i] && z == lz[i])
                    {
                        Wx[i] = x; Wy[i] = y; Wz[i] = z;
                        ptChanged[i] = (x != lmx[i] || y != lmy[i] || z != lmz[i]);
                        lmx[i] = x; lmy[i] = y; lmz[i] = z;
                        continue;
                    }
                    lx[i] = x; ly[i] = y; lz[i] = z; lastHit[i] = false;
                    float gap = margin + Gap[i];
                    Need[i] = 0f; Held[i] = false; High[i] = 1e9f;
                    Limb at = null; float close = 1.5f, axisX = 0, axisY = 0, axisZ = 0, rx = 0, ry = 0, rz = 0, thick = 0;
                    for (int l = 0; l < limbCount; l++)
                    {
                        Limb m = limbs[l];
                        float dx = x - m.Pax, dy = y - m.Pay, dz = z - m.Paz;
                        float t = (dx * m.Ax + dy * m.Ay + dz * m.Az) * m.InvLengthSq;
                        if (t < (m.Hip ? 0f : -.14f) || t > 1.14f) continue;
                        dx -= m.Ax * t; dy -= m.Ay * t; dz -= m.Az * t;
                        int slice = (int)(t * 8f); if (slice < 0) slice = 0; else if (slice > 7) slice = 7;
                        float radius = m.Radius[slice];
                        float dSq = dx * dx + dy * dy + dz * dz;
                        float limit = close * radius;
                        if (dSq >= limit * limit) continue;
                        close = (float)Math.Sqrt(dSq) / radius; at = m; rx = dx; ry = dy; rz = dz; thick = radius; axisX = x - dx; axisY = y - dy; axisZ = z - dz;
                    }
                    if (at == null && (x < oMinX || x > oMaxX || y < oMinY || y > oMaxY || z < oMinZ || z > oMaxZ))
                    {
                        Wx[i] = x; Wy[i] = y; Wz[i] = z;
                        ptChanged[i] = first || (x != lmx[i] || y != lmy[i] || z != lmz[i]);
                        lmx[i] = x; lmy[i] = y; lmz[i] = z;
                        continue;
                    }
                    float ox = Ox[i], oy = Oy[i], oz = Oz[i], sx, sy, sz;
                    if (at != null)
                    {
                        sx = at.S00 * ox + at.S01 * oy + at.S02 * oz;
                        sy = at.S10 * ox + at.S11 * oy + at.S12 * oz;
                        sz = at.S20 * ox + at.S21 * oy + at.S22 * oz;
                        float along = (sx * at.Ax + sy * at.Ay + sz * at.Az) * at.InvLengthSq;
                        sx -= at.Ax * along; sy -= at.Ay * along; sz -= at.Az * along;
                    }
                    else
                    {
                        sx = h00 * ox + h01 * oy + h02 * oz;
                        sy = h10 * ox + h11 * oy + h12 * oz;
                        sz = h20 * ox + h21 * oy + h22 * oz;
                    }
                    float sLenSq = sx * sx + sy * sy + sz * sz;
                    if (sLenSq < 1e-10f)
                    {
                        Wx[i] = x; Wy[i] = y; Wz[i] = z;
                        ptChanged[i] = first || (x != lmx[i] || y != lmy[i] || z != lmz[i]);
                        lmx[i] = x; lmy[i] = y; lmz[i] = z;
                        continue;
                    }
                    float invSL = 1f / (float)Math.Sqrt(sLenSq); sx *= invSL; sy *= invSL; sz *= invSL;
                    Sx[i] = sx; Sy[i] = sy; Sz[i] = sz;
                    if (at == null && (x < bMinX || x > bMaxX || y < bMinY || y > bMaxY || z < bMinZ || z > bMaxZ))
                    {
                        Wx[i] = x; Wy[i] = y; Wz[i] = z;
                        ptChanged[i] = first || (x != lmx[i] || y != lmy[i] || z != lmz[i]);
                        lmx[i] = x; lmy[i] = y; lmz[i] = z;
                        continue;
                    }
                    // Inlined SkinRing1 using raw pointers.
                    int hit = -1; float height = 0f; bool found = false;
                    float fx = (x - mnX) * InvCell; int ci = (int)fx; if (fx < ci) ci--;
                    if (ci >= -1 && ci <= lgx)
                    {
                        float fy = (y - mnY) * InvCell; int cj = (int)fy; if (fy < cj) cj--;
                        if (cj >= -1 && cj <= lgy)
                        {
                            float fz = (z - mnZ) * InvCell; int cl = (int)fz; if (fz < cl) cl--;
                            if (cl >= -1 && cl <= lgz)
                            {
                                int i0 = ci > 0 ? ci - 1 : 0, i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
                                int j0 = cj > 0 ? cj - 1 : 0, j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
                                int l0 = cl > 0 ? cl - 1 : 0, l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
                                float best = 1e9f;
                                for (int ii = i0; ii <= i1; ii++)
                                {
                                    int iBase = ii * lgy;
                                    for (int jj = j0; jj <= j1; jj++)
                                    {
                                        int row = (iBase + jj) * lgz;
                                        int s = cs[row + l0], e = cs[row + l1 + 1];
                                        float* ptr = gp + s * 6;
                                        for (; s < e; s++, ptr += 6)
                                        {
                                            float dx = x - ptr[0], dy = y - ptr[1], dz = z - ptr[2], q = dx * dx + dy * dy + dz * dz;
                                            if (q >= best || ptr[3] * sx + ptr[4] * sy + ptr[5] * sz < -.15f) continue;
                                            best = q; hit = s;
                                        }
                                    }
                                }
                                if (hit >= 0)
                                {
                                    float* hp0 = gp + hit * 6;
                                    height = (x - hp0[0]) * hp0[3] + (y - hp0[1]) * hp0[4] + (z - hp0[2]) * hp0[5];
                                    found = true;
                                }
                            }
                        }
                    }
                    if (!found && at != null && close < 1f) found = Skin(x, y, z, sx, sy, sz, 3, out hit, out height);
                    if (found) High[i] = height;
                    float gone = 0f, nx = 0f, ny = 0f, nz = 0f;
                    bool skipHeld = false;
                    if (at != null && close < 1f && (!found || height < -Cell))
                    {
                        float d = close * thick, ux = d > 1e-6f ? rx / d : sx, uy = d > 1e-6f ? ry / d : sy, uz = d > 1e-6f ? rz / d : sz, dot = ux * sx + uy * sy + uz * sz;
                        if (dot < 0) { ux -= 2 * dot * sx; uy -= 2 * dot * sy; uz -= 2 * dot * sz; }
                        float blend = close < 1f ? close : 1f; float ob = 1f - blend;
                        ux = ux * blend + sx * ob; uy = uy * blend + sy * ob; uz = uz * blend + sz * ob;
                        float ulSq = ux * ux + uy * uy + uz * uz;
                        if (ulSq < 1e-10f) { ux = sx; uy = sy; uz = sz; } else { float invU = 1f / (float)Math.Sqrt(ulSq); ux *= invU; uy *= invU; uz *= invU; }
                        float qx = axisX + ux * thick, qy = axisY + uy * thick, qz = axisZ + uz * thick;
                        if (Skin(qx, qy, qz, ux, uy, uz, 2, out hit, out height)) { float back = gap - height; if (back > MaxSkinBack) back = MaxSkinBack; else if (back < -MaxSkinBack) back = -MaxSkinBack; float* hp2 = gp + hit * 6; qx += hp2[3] * back; qy += hp2[4] * back; qz += hp2[5] * back; }
                        nx = qx - x; ny = qy - y; nz = qz - z;
                        float gSq = nx * nx + ny * ny + nz * nz;
                        if (gSq < 1e-12f) skipHeld = true;
                        else { gone = (float)Math.Sqrt(gSq); float invG = 1f / gone; nx *= invG; ny *= invG; nz *= invG; if (gone > MaxWorldDisp) gone = MaxWorldDisp; }
                    }
                    else if (found && height < gap && height > -Reach)
                    {
                        float* hp = gp + hit * 6;
                        float ex = x - hp[0], ey = y - hp[1], ez = z - hp[2];
                        if (ex * ex + ey * ey + ez * ez - height * height > CellSq) skipHeld = true;
                        else { gone = gap - height; nx = hp[3]; ny = hp[4]; nz = hp[5]; }
                    }
                    if (gone <= 1e-5f)
                    {
                        if (!skipHeld && found && height < Reach) { float* hp = gp + hit * 6; Held[i] = true; float hnx = hp[3], hny = hp[4], hnz = hp[5]; Nx[i] = hnx; Ny[i] = hny; Nz[i] = hnz; Need[i] = Dx[i] * hnx + Dy[i] * hny + Dz[i] * hnz - (height - gap); }
                        Wx[i] = x; Wy[i] = y; Wz[i] = z;
                        ptChanged[i] = first || (x != lmx[i] || y != lmy[i] || z != lmz[i]);
                        lmx[i] = x; lmy[i] = y; lmz[i] = z;
                        continue;
                    }
                    if (first && gone > gap + .001f) { underCount++; float dep = gone - gap; if (dep > deepest) deepest = dep; }
                    float ndx = Dx[i] + nx * gone, ndy = Dy[i] + ny * gone, ndz = Dz[i] + nz * gone;
                    float ndSq = ndx * ndx + ndy * ndy + ndz * ndz;
                    if (ndSq > MaxWorldDisp * MaxWorldDisp) { float sc = MaxWorldDisp / (float)Math.Sqrt(ndSq); ndx *= sc; ndy *= sc; ndz *= sc; }
                    Nx[i] = nx; Ny[i] = ny; Nz[i] = nz; Dx[i] = ndx; Dy[i] = ndy; Dz[i] = ndz;
                    Need[i] = ndx * nx + ndy * ny + ndz * nz; Held[i] = true; lastHit[i] = true; hits++;
                    float wxn = Px[i] + ndx, wyn = Py[i] + ndy, wzn = Pz[i] + ndz;
                    Wx[i] = wxn; Wy[i] = wyn; Wz[i] = wzn;
                    ptChanged[i] = true;
                    lmx[i] = wxn; lmy[i] = wyn; lmz[i] = wzn;
                }
            }
            return hits;
        }

        static unsafe void SmoothRange(Cloth c, int startIdx, int endIdx)
        {
            if (startIdx >= endIdx) return;
            fixed (int* start = c.Start, near = c.Near)
            fixed (float* invDeg = c.InvDeg, Need = c.Need, Nx = c.Nx, Ny = c.Ny, Nz = c.Nz,
                dx = c.Dx, dy = c.Dy, dz = c.Dz, tx = c.Tx, ty = c.Ty, tz = c.Tz)
            fixed (bool* Held = c.Held)
            {
                for (int i = startIdx; i < endIdx; i++)
                {
                    int s = start[i], e = start[i + 1];
                    if (s == e) { tx[i] = dx[i]; ty[i] = dy[i]; tz[i] = dz[i]; continue; }
                    float x = 0f, y = 0f, z = 0f;
                    for (int k = s; k < e; k++) { int j = near[k]; x += dx[j]; y += dy[j]; z += dz[j]; }
                    float f = invDeg[i];
                    x = dx[i] * .4f + x * f; y = dy[i] * .4f + y * f; z = dz[i] * .4f + z * f;
                    if (Held[i])
                    {
                        float nx = Nx[i], ny = Ny[i], nz = Nz[i];
                        float lack = Need[i] - (x * nx + y * ny + z * nz);
                        if (lack > 0f) { x += nx * lack; y += ny * lack; z += nz * lack; }
                    }
                    tx[i] = x; ty[i] = y; tz[i] = z;
                }
            }
        }

        static void SwapDisp(Cloth c)
        {
            float[] q = c.Dx; c.Dx = c.Tx; c.Tx = q;
            q = c.Dy; c.Dy = c.Ty; c.Ty = q;
            q = c.Dz; c.Dz = c.Tz; c.Tz = q;
        }

        static void WriteMath(Cloth c, bool any)
        {
            if (!any && !c.Moved) { c.NeedUpload = false; return; }
            float[] Dx = c.Dx, Dy = c.Dy, Dz = c.Dz, Tx = c.Tx, Ty = c.Ty, Tz = c.Tz, M = c.M;
            int count = c.Count;
            for (int k = 0; k < count; k++)
            {
                float x = Dx[k], y = Dy[k], z = Dz[k];
                float dSq = x * x + y * y + z * z;
                if (!(dSq >= 1e-12f) || float.IsInfinity(dSq)) { Tx[k] = Ty[k] = Tz[k] = 0f; continue; }
                int o = k * 9; float a = M[o], b = M[o + 1], d = M[o + 2], e = M[o + 3], f = M[o + 4], g = M[o + 5], h = M[o + 6], i = M[o + 7], j = M[o + 8];
                float sSq = (a * a + b * b + d * d + e * e + f * f + g * g + h * h + i * i + j * j) * (1f / 3f);
                if (!(sSq >= 1e-8f) || float.IsInfinity(sSq)) { Tx[k] = Ty[k] = Tz[k] = 0f; continue; }
                float s = (float)Math.Sqrt(sSq);
                float A = f * j - g * i, B = g * h - e * j, C = e * i - f * h, det = a * A + b * B + d * C;
                float minDet = 0.15f * sSq * s;
                float hx, hy, hz;
                if (det >= minDet || det <= -minDet)
                {
                    float invDet = 1f / det;
                    hx = (A * x + (d * i - b * j) * y + (b * g - d * f) * z) * invDet;
                    hy = (B * x + (a * j - d * h) * y + (d * e - a * g) * z) * invDet;
                    hz = (C * x + (b * h - a * i) * y + (a * f - b * e) * z) * invDet;
                }
                else
                {
                    // Near-singular blended skin matrix (sharp bone bend/twist): solve damped least squares (M^T M + lam I) H = M^T D.
                    float lam = 0.05f * sSq;
                    float n00 = a * a + e * e + h * h + lam;
                    float n01 = a * b + e * f + h * i;
                    float n02 = a * d + e * g + h * j;
                    float n11 = b * b + f * f + i * i + lam;
                    float n12 = b * d + f * g + i * j;
                    float n22 = d * d + g * g + j * j + lam;
                    float rx = a * x + e * y + h * z;
                    float ry = b * x + f * y + i * z;
                    float rz = d * x + g * y + j * z;
                    float c00 = n11 * n22 - n12 * n12;
                    float c01 = n02 * n12 - n01 * n22;
                    float c02 = n01 * n12 - n02 * n11;
                    float c11 = n00 * n22 - n02 * n02;
                    float c12 = n01 * n02 - n00 * n12;
                    float c22 = n00 * n11 - n01 * n01;
                    float ndet = n00 * c00 + n01 * c01 + n02 * c02;
                    if (ndet > 1e-18f)
                    {
                        float invN = 1f / ndet;
                        hx = (c00 * rx + c01 * ry + c02 * rz) * invN;
                        hy = (c01 * rx + c11 * ry + c12 * rz) * invN;
                        hz = (c02 * rx + c12 * ry + c22 * rz) * invN;
                    }
                    else { hx = hy = hz = 0f; }
                }
                float hSq = hx * hx + hy * hy + hz * hz;
                float maxH = 2.5f * (float)Math.Sqrt(dSq) / s;
                float hardH = 0.25f / s;
                if (maxH > hardH) maxH = hardH;
                if (!(hSq >= 0f) || float.IsInfinity(hSq)) { hx = hy = hz = 0f; }
                else if (hSq > maxH * maxH) { float sc = maxH / (float)Math.Sqrt(hSq); hx *= sc; hy *= sc; hz *= sc; }
                Tx[k] = hx; Ty[k] = hy; Tz[k] = hz;
            }
            Vector3[] rest = c.Rest, output = c.Output;
            int[] pointOf = c.PointOf;
            for (int v = 0; v < rest.Length; v++)
            {
                int p = pointOf[v]; if (p < 0) continue;
                Vector3 r = rest[v]; r.x += Tx[p]; r.y += Ty[p]; r.z += Tz[p]; output[v] = r;
            }
            c.NeedUpload = true; c.Moved = any;
            float[] q = c.Hx; c.Hx = Tx; c.Tx = q; q = c.Hy; c.Hy = Ty; c.Ty = q; q = c.Hz; c.Hz = Tz; c.Tz = q;
        }

        public void Dispose()
        {
            foreach (Cloth c in cloths)
            {
                if (c.NativeHandle != IntPtr.Zero) { NativeAccel.ClothDestroy(c.NativeHandle); c.NativeHandle = IntPtr.Zero; }
                if (c.PinWorld.IsAllocated) c.PinWorld.Free();
                if (c.PinWorldIdx.IsAllocated) c.PinWorldIdx.Free();
                if (c.PinOutput.IsAllocated) c.PinOutput.Free();
                if (c.Renderer != null && c.Renderer.sharedMesh == c.Copy) c.Renderer.sharedMesh = c.Original;
                if (c.Copy != null) { Source.Remove(c.Copy); UnityEngine.Object.Destroy(c.Copy); }
            }
            cloths.Clear();
            if (nativeBody != IntPtr.Zero) { NativeAccel.BodyDestroy(nativeBody); nativeBody = IntPtr.Zero; }
        }
    }
}
