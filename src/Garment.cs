using System;
using System.Collections.Generic;
using UnityEngine;
using SkirtGuard.Core;
#if COM3D2
using ChaControl = TBody;
#endif

namespace SkirtGuard
{
    internal sealed class Garment
    {
        public readonly List<BoneAdapter> Bones;
        public readonly Solver Solver = new Solver();
        public readonly List<ColliderBinding> Colliders;
        public readonly string Label;
        Vector3[] localSides;
        Vector3 lastPosition, lastScale;
        Quaternion lastRotation;
        readonly Transform characterRoot;
        float stuckTime, recoveryCooldown;
        bool forceReset;
        bool[] surfaceNodes;
        V3[] lastReference;
        bool hasLastReference;
        float referenceJump=.08f;
        // The rendered-surface budget is consumed on the next solved frame.
        bool surfacePending;
        int solveCount;
        // The fixed-step accumulator, the plugin's copy of native's m_Time.
        float stepTime;
        // Nodes a contact moved during the last step; the rest pose follows them.
        bool[] heldNodes = new bool[0];
        // The rest pose laid over the body for this frame, see LayRest.
        V3[] restPose = new V3[0], drapedPose = new V3[0], hungPose = new V3[0];
        // Chest and back capsules: what a skirt that has fallen over the torso
        // must lie on (Tuning.Hang). Drape only; contacts never use them.
        readonly List<ColliderBinding> torso = new List<ColliderBinding>();
        Capsule[] torsoCaps = new Capsule[0];
        float[] nodeRadius = new float[0];
        Capsule[] drapeCaps = new Capsule[0];
        bool draped;
        const float HeldThreshold = .0005f;
        readonly Dictionary<DynamicBoneCollider, CachedCollider> colliderCache = new Dictionary<DynamicBoneCollider, CachedCollider>(RefComparer<DynamicBoneCollider>.Instance);
        readonly Dictionary<DynamicBoneCollider, Transform> colliderTransforms = new Dictionary<DynamicBoneCollider, Transform>(RefComparer<DynamicBoneCollider>.Instance);
        readonly Dictionary<Transform, Matrix4x4> parentMatrixCache = new Dictionary<Transform, Matrix4x4>(RefComparer<Transform>.Instance);
        readonly Dictionary<Transform, CachedObjTransform> objTransformCache = new Dictionary<Transform, CachedObjTransform>(RefComparer<Transform>.Instance);
        Transform[] sideFrames = new Transform[0];
        Quaternion[] sideFrameRots = new Quaternion[0];
        int[] sideFrameIndex = new int[0];
        readonly Dictionary<Transform, Quaternion> sideFrameCache = new Dictionary<Transform, Quaternion>(RefComparer<Transform>.Instance);
        struct ActiveCap
        {
            public int Index;
            public float Ax, Ay, Az, Dx, Dy, Dz, DSq;
            public float MinX, MaxX, MinY, MaxY, MinZ, MaxZ, RadiusPlusMargin;
            public V3 A, B;
        }
        ActiveCap[] drawnCaps = new ActiveCap[0];
        int drawnCapCount;
        // Pending per-frame state shared between PrepareStep (main thread), ComputeStep (worker), ApplyStep (main thread).
        float pendingMargin, pendingStrength, pendingDeltaTime;
        int pendingSteps;
        bool pendingReset, pendingApply;
        internal bool PendingNative;
        internal IntPtr NativeHandle { get { return nativeGarment; } }
        IntPtr nativeGarment;
        bool nativeSynced;
        SgChainFrame[] natChains = new SgChainFrame[0];
        SgNodeFrame[] natNodes = new SgNodeFrame[0];
        SgCapsuleIn[] natDrapeCaps = new SgCapsuleIn[0];
        SgCapsuleIn[] natTorsoCaps = new SgCapsuleIn[0];
        SgCapsuleIn[] natSyncCaps = new SgCapsuleIn[0];
        SgBodyCollider[] natBodyCols = new SgBodyCollider[128];
        byte[] natHeld = new byte[0];
        byte[] natHasLast = new byte[0];
        float[] natOutPos = new float[0];
        float[] natOutPrev = new float[0];
#if COM3D2
        readonly Calm calm = new Calm();
#endif
        // Live jitter reading for the panel: frame-to-frame shake of the bones
        // relative to their chain roots, smoothed.
        public float JitterMm;
        V3[] jitterPrev1 = new V3[0], jitterPrev2 = new V3[0];
        int[] rootOf = new int[0];
        int defaultIterations;
        public int Recoveries;
        SkinnedSurface surface;
        public double SurfaceSampleMs,SurfaceSolveMs;
        // Where a protected frame's time goes, smoothed (ms per frame).
        public double LayMs, PortMs, SolveMs, ApplyMs;
        static double Ms(long from) { return (System.Diagnostics.Stopwatch.GetTimestamp() - from) * 1000.0 / System.Diagnostics.Stopwatch.Frequency; }
        public int SurfaceSelected { get { return surface==null?0:surface.SelectedVertices; } }
        public int SurfaceSampled { get { return surface==null?0:surface.SampledVertices; } }
        public bool Valid { get { foreach (BoneAdapter b in Bones) if (!b.Valid) return false; return true; } }

        public Garment(ChaControl cc, string label, List<BoneAdapter> bones, bool closed)
        {
            Label = label; Bones = bones; characterRoot = cc.transform; ringClosed = closed;
            Bones.Sort(delegate(BoneAdapter a, BoneAdapter b) { return a.Order.CompareTo(b.Order); });
            int count = 0;
            foreach (BoneAdapter b in Bones) { b.Offset = count; count += b.Particles.Length; }
            Solver.Nodes = new Node[count];
            Solver.Parents = new int[count];
            foreach (BoneAdapter b in Bones) { b.Read(Solver.Nodes); for (int i = 0; i < b.Parents.Length; i++) Solver.Parents[b.Offset + i] = b.Parents[i] >= 0 ? b.Offset + b.Parents[i] : -1; }
            List<Link> links = new List<Link>(); List<Panel> panels = new List<Panel>();
            foreach (BoneAdapter b in Bones)
                for (int i = 0; i < b.Parents.Length; i++)
                    if (b.Parents[i] >= 0)
                    {
                        AddLink(links, b.Offset + b.Parents[i], b.Offset + i, 1);
                        int grandparent=b.Parents[b.Parents[i]];
                        if(grandparent>=0)
                            links.Add(new Link { A=b.Offset+grandparent,B=b.Offset+i,Length=(Solver.Nodes[b.Offset+grandparent].Reference-Solver.Nodes[b.Offset+i].Reference).Length*.85f,Strength=.7f,Bending=true,Rest=.85f });
                    }
            int joins = closed && Bones.Count > 2 ? Bones.Count : Bones.Count - 1;
            for (int c = 0; c < joins; c++)
            {
                BoneAdapter a = Bones[c], b = Bones[(c + 1) % Bones.Count];
                if (!Linear(a) || !Linear(b)) continue;
                int rows = Math.Min(a.Particles.Length, b.Particles.Length);
                for (int r = 1; r < rows; r++)
                {
                    int ai = a.Offset + r, bi = b.Offset + r;
                    // The ring is what makes neighbouring panels read as one garment.
                    // At a third of the chain strength a contact could push one chain
                    // out on its own and the pleats tore open beside it, so it is
                    // strong - but only against being pulled apart. Strong against
                    // being squashed as well, the skirt could not fold when the
                    // dancer bent over and fanned into stiff flat wedges instead.
                    links.Add(new Link { A = ai, B = bi, Strength = 0.8f, TensionOnly = true,
                        Length = (Solver.Nodes[ai].Reference - Solver.Nodes[bi].Reference).Length });
                    panels.Add(new Panel { A = ai - 1, B = ai, C = bi });
                    panels.Add(new Panel { A = ai - 1, B = bi, C = bi - 1 });
                }
            }
            Solver.Links = links.ToArray(); Solver.Panels = panels.ToArray();
            List<Hem> hem = new List<Hem>();
            if (Bones.Count > 2)
                for (int c = 0; c < Bones.Count; c++)
                {
                    int left = c - 1, right = c + 1;
                    if (!closed && (left < 0 || right >= Bones.Count)) continue;
                    left = (left + Bones.Count) % Bones.Count; right = right % Bones.Count;
                    if (!Linear(Bones[c]) || !Linear(Bones[left]) || !Linear(Bones[right])) continue;
                    hem.Add(new Hem { Node = Last(Bones[c]), Left = Last(Bones[left]), Right = Last(Bones[right]) });
                }
            Solver.HemRing = hem.ToArray();
            // Off. Smoothing pulled a hem node toward its neighbours every frame
            // while a contact pushed it back out of the body, and the skirt sat
            // between their two answers on alternate frames. It was added for the
            // high-kick spike; that needs a rule that only acts on fast motion.
            Solver.HemSmoothing = 0f;
            Solver.Iterations=defaultIterations=PerformanceBudget.Iterations(count);
            rootOf=new int[count];
            for(int i=0;i<count;i++){int r=i;while(Solver.Parents[r]>=0)r=Solver.Parents[r];rootOf[i]=r;}
            List<float> localLengths=new List<float>();
            foreach(Link link in Solver.Links)if(!link.Bending && link.Length>0)localLengths.Add(link.Length);
            localLengths.Sort();float localScale=localLengths.Count>0?localLengths[localLengths.Count/2]:.05f;
            Solver.MaxSurfaceCorrection=Mathf.Clamp(localScale*.2f,.003f,.02f);
            Solver.MaxSurfaceExtra=Mathf.Clamp(localScale*.25f,.01f,.03f);
            Solver.MaxSweepCorrection=Mathf.Clamp(localScale*.25f,.004f,.02f);
            Solver.MaxContactCorrection=Mathf.Clamp(localScale*.35f,.008f,.05f);
            // Two link lengths in a single frame is not dancing, it is a cut.
            referenceJump=Mathf.Clamp(localScale*2f,.02f,.25f);
            surfaceNodes=new bool[count];
            lastReference=new V3[count];
            foreach(Panel panel in Solver.Panels) surfaceNodes[panel.A]=surfaceNodes[panel.B]=surfaceNodes[panel.C]=true;
            Colliders = ColliderBinding.Collect(cc, bones); Solver.Colliders = new Capsule[Colliders.Count];
            HashSet<int> seenTorso = new HashSet<int>();
            foreach (BoneAdapter bone in bones)
            {
#if COM3D2
                DynamicBone db = bone.Component as DynamicBone;
                List<DynamicBoneColliderBase> list = db != null ? db.m_Colliders : null;
#else
                DynamicBone db = bone.Component as DynamicBone; DynamicBone_Ver01 db1 = bone.Component as DynamicBone_Ver01;
                List<DynamicBoneCollider> list = db != null ? db.m_Colliders : db1 != null ? db1.m_Colliders : null;
#endif
                if (list == null) continue;
                foreach (DynamicBoneCollider c in list)
                {
                    if (c == null || c.m_Bound != DynamicBoneCollider.Bound.Outside || !seenTorso.Add(c.GetInstanceID())) continue;
                    string name = c.name.ToLowerInvariant();
                    if (name.Contains("spine") || name.Contains("bust")) torso.Add(new ColliderBinding { Native = c });
                }
            }
            for (int c = 0; c < Colliders.Count; c++) Solver.Colliders[c] = Colliders[c].Sample(true);
            List<Side> sideCandidates = new List<Side>(); List<Vector3> localCandidates = new List<Vector3>();
            List<int> sideNodes = new List<int>(); List<int> sideGroups = new List<int>(); List<float> sideDistances = new List<float>();
            BindPose bind = new BindPose(cc,bones);
            foreach (BoneAdapter bone in Bones)
            for (int ni = 0; ni < bone.Particles.Length; ni++)
            {
                int n=bone.Offset+ni;
                Matrix4x4 nodeBind;
                if (!bind.TryGet(bone.Transforms[ni],out nodeBind)) continue;
                V3 reference=Convert.ToV(nodeBind.MultiplyPoint3x4(Vector3.zero));
                for (int c = 0; c < Colliders.Count; c++)
                {
                    Capsule cap = Solver.Colliders[c];
                    string colliderName=Colliders[c].Name.ToLowerInvariant();
                    if (cap.Radius <= 0 || cap.SurfaceOnly || (!colliderName.Contains("thigh") && !colliderName.Contains("leg"))) continue;
                    int sideGroup=SideGroup(colliderName);if(sideGroup<0)continue;
                    Matrix4x4 frameBind; Transform frame=Colliders[c].Frame;
                    if (!bind.TryGet(frame,out frameBind)) continue;
                    Matrix4x4 toBind=frameBind*frame.worldToLocalMatrix;
                    V3 a=Convert.ToV(toBind.MultiplyPoint3x4(Convert.ToUnity(cap.A)));
                    V3 b=Convert.ToV(toBind.MultiplyPoint3x4(Convert.ToUnity(cap.B)));
                    V3 d=reference-Geometry.OnSegment(reference,a,b);
                    if(d.Length-cap.Radius > .25f) continue;
                    float surfaceDistance=System.Math.Abs(d.Length-cap.Radius);
                    V3 axis=(b-a).Unit(new V3(0,1,0));
                    d-=axis*V3.Dot(d,axis);
                    if(d.Length<.001f)continue;
                    Vector3 local=frameBind.inverse.MultiplyVector(Convert.ToUnity(d)).normalized;
                    sideCandidates.Add(new Side { Node=n,Collider=c,Normal=Convert.ToV(frame.TransformDirection(local).normalized) });
                    localCandidates.Add(local);sideNodes.Add(n);sideGroups.Add(sideGroup);sideDistances.Add(surfaceDistance);
                }
            }
            int[] selectedSides=SideSelection.Nearest(sideNodes.ToArray(),sideGroups.ToArray(),sideDistances.ToArray());
            Solver.Sides=new Side[selectedSides.Length];localSides=new Vector3[selectedSides.Length];
            List<Transform> uniqueFrames = new List<Transform>(8);
            Dictionary<Transform, int> frameToIdx = new Dictionary<Transform, int>(RefComparer<Transform>.Instance);
            sideFrameIndex = new int[selectedSides.Length];
            for(int i=0;i<selectedSides.Length;i++)
            {
                Solver.Sides[i]=sideCandidates[selectedSides[i]];
                localSides[i]=localCandidates[selectedSides[i]];
                Transform frame = Colliders[Solver.Sides[i].Collider].Frame;
                if (frame != null)
                {
                    int fi;
                    if (!frameToIdx.TryGetValue(frame, out fi)) { fi = uniqueFrames.Count; frameToIdx[frame] = fi; uniqueFrames.Add(frame); }
                    sideFrameIndex[i] = fi;
                }
                else sideFrameIndex[i] = -1;
            }
            sideFrames = uniqueFrames.ToArray();
            sideFrameRots = new Quaternion[sideFrames.Length];
            surface=new SkinnedSurface(cc,bones,Solver);
            lastPosition = characterRoot.position; lastRotation = characterRoot.rotation; lastScale = characterRoot.lossyScale;
            // Garment physics stays on the verbatim 0.6.0 C# Core solver (parallelized via WorkPool)
            // so contact trajectories match 0.6.0 bit-for-bit without cross-runtime ULP drift.
            // ClothPass (the heavy vertex skinning, spatial grid, and smoothing pass) uses native AVX2.
        }
        void InitNative()
        {
            if (!NativeAccel.Available || Solver.Nodes.Length == 0) return;
            int n = Solver.Nodes.Length;
            int[] localParents = new int[n];
            byte[] surf = new byte[n];
            byte[] hasT = new byte[n];
            for (int i = 0; i < n; i++) surf[i] = surfaceNodes[i] ? (byte)1 : (byte)0;
            SgChainStatic[] chStat = new SgChainStatic[Bones.Count];
            for (int ci = 0; ci < Bones.Count; ci++)
            {
                BoneAdapter b = Bones[ci];
                chStat[ci] = new SgChainStatic
                {
                    Offset = b.Offset,
                    Count = b.Particles.Length,
                    RootParentDirect = b.RootParentDirect ? (byte)1 : (byte)0,
                    RootIsTransform0 = (b.Particles.Length > 0 && object.ReferenceEquals(b.Transforms[0], b.Root)) ? (byte)1 : (byte)0
                };
                for (int i = 0; i < b.Particles.Length; i++)
                {
                    localParents[b.Offset + i] = b.Parents[i];
                    hasT[b.Offset + i] = b.Transforms[i] != null ? (byte)1 : (byte)0;
                }
            }
            SgLink[] lks = new SgLink[Solver.Links.Length];
            for (int i = 0; i < lks.Length; i++)
            {
                Link l = Solver.Links[i];
                lks[i] = new SgLink { A = l.A, B = l.B, Strength = l.Strength, Rest = l.Rest, Bending = l.Bending ? (byte)1 : (byte)0, TensionOnly = l.TensionOnly ? (byte)1 : (byte)0 };
            }
            SgPanel[] pans = new SgPanel[Solver.Panels.Length];
            for (int i = 0; i < pans.Length; i++) pans[i] = new SgPanel { A = Solver.Panels[i].A, B = Solver.Panels[i].B, C = Solver.Panels[i].C };
            SgHem[] hems = new SgHem[Solver.HemRing.Length];
            for (int i = 0; i < hems.Length; i++) hems[i] = new SgHem { Node = Solver.HemRing[i].Node, Left = Solver.HemRing[i].Left, Right = Solver.HemRing[i].Right };
            SgSideStatic[] sides = new SgSideStatic[Solver.Sides.Length];
            for (int i = 0; i < sides.Length; i++)
            {
                Side s = Solver.Sides[i]; Vector3 ls = localSides[i];
                sides[i] = new SgSideStatic { Node = s.Node, Collider = s.Collider, FrameIdx = sideFrameIndex[i], Lx = ls.x, Ly = ls.y, Lz = ls.z };
            }
            byte[] isNat = new byte[Colliders.Count];
            byte[] isLoc = new byte[Colliders.Count];
            for (int c = 0; c < Colliders.Count; c++)
            {
                isNat[c] = !object.ReferenceEquals(Colliders[c].Native, null) ? (byte)1 : (byte)0;
                isLoc[c] = Colliders[c].LocalPatch ? (byte)1 : (byte)0;
            }
            nativeGarment = NativeAccel.GarmentCreate(Solver.Parents, localParents, rootOf, surf, hasT, lks, pans, hems, sides, isNat, isLoc, chStat);
            if (nativeGarment != IntPtr.Zero)
            {
                natChains = new SgChainFrame[Bones.Count];
                natNodes = new SgNodeFrame[n];
                natDrapeCaps = new SgCapsuleIn[Colliders.Count];
                natSyncCaps = new SgCapsuleIn[Colliders.Count];
                natHeld = new byte[n];
                natHasLast = new byte[Colliders.Count];
                natOutPos = new float[n * 3];
                natOutPrev = new float[n * 3];
                nativeSynced = false;
            }
        }
        static int Last(BoneAdapter a) { return a.Offset + a.Particles.Length - 1; }
        static bool Linear(BoneAdapter a)
        { for (int i = 1; i < a.Parents.Length; i++) if (a.Parents[i] != i - 1) return false; return true; }
        static int SideGroup(string name)
        {
            int side=name.Contains("_l")?0:name.Contains("_r")?1:-1;
            int part=name.Contains("thigh")?0:name.Contains("leg")?1:-1;
            return side<0 || part<0?-1:side*2+part;
        }
        void AddLink(List<Link> links, int a, int b, float strength)
        { links.Add(new Link { A = a, B = b, Length = (Solver.Nodes[a].Reference - Solver.Nodes[b].Reference).Length, Strength = strength }); }
        public void RequestRecovery() { forceReset = true; }
        public bool PrepareStep(float margin, float strength, float deltaTime, bool alreadyValid, int frame)
        {
            pendingApply = false;
            PendingNative = false;
            ApplyTuning();
            Vector3 rootPos = characterRoot.position, rootScale = characterRoot.lossyScale;
            Quaternion rootRot = characterRoot.rotation;
            bool teleported = (rootPos - lastPosition).sqrMagnitude > 0.25f || Quaternion.Angle(rootRot, lastRotation) > 75f || (rootScale - lastScale).sqrMagnitude > 0.0025f;
            bool reset = forceReset || teleported;
            lastPosition = rootPos; lastRotation = rootRot; lastScale = rootScale;
            bool active = false;
            objTransformCache.Clear();
            int boneCount = Bones.Count;
            for (int i = 0; i < boneCount; i++) active |= Bones[i].Prepare(objTransformCache, alreadyValid, frame);
            if (!active)
            {
                for (int i = 0; i < boneCount; i++) Bones[i].Read(Solver.Nodes);
                for (int i = 0; i < Colliders.Count; i++) Solver.Colliders[i] = Colliders[i].Sample(true);
                return false;
            }
            int steps = Substeps(deltaTime);
            if (reset && steps == 0) steps = 1;
            if (steps == 0)
            {
                for (int i = 0; i < boneCount; i++) if (Bones[i].Simulated) { Bones[i].Carry(); Bones[i].ResetTransformsForApply(); Bones[i].Accessor.Apply(Bones[i].Component); }
                ClearDrawn();
                return false;
            }
            // Cache per-frame transforms, references, and colliders once on the main thread.
            colliderCache.Clear();
            parentMatrixCache.Clear();
            bool allPortable = true;
            for (int i = 0; i < boneCount; i++)
            {
                Bones[i].CacheFrame(colliderCache, colliderTransforms, parentMatrixCache);
                if (!Bones[i].Portable) allPortable = false;
            }
            int n = Solver.Nodes.Length;
            if (heldNodes.Length != n) heldNodes = new bool[n];
            if (restPose.Length != n) { restPose = new V3[n]; drapedPose = new V3[n]; nodeRadius = new float[n]; }
            int colCount = Colliders.Count;
            if (drapeCaps.Length != colCount) drapeCaps = new Capsule[colCount];
            bool needSurfaceCaps = Solver.UseSurfaceExtra;
            for (int c = 0; c < colCount; c++)
            {
                ColliderBinding cb = Colliders[c];
                if (!needSurfaceCaps && cb.LocalPatch) { drapeCaps[c] = new Capsule(); continue; }
                DynamicBoneCollider nat = cb.Native;
                if (!object.ReferenceEquals(nat, null))
                {
                    CachedCollider entry;
                    if (!colliderCache.TryGetValue(nat, out entry))
                    {
                        if (nat != null) entry = BoneAdapter.SampleDynamicCollider(nat, colliderTransforms);
                        colliderCache[nat] = entry;
                    }
                    if (entry.State == 2)
                        drapeCaps[c] = new Capsule { A = entry.Bc.A, B = entry.Bc.B, OldA = entry.Bc.A, OldB = entry.Bc.B, Radius = entry.Bc.Radius };
                    else
                        drapeCaps[c] = new Capsule();
                }
                else drapeCaps[c] = cb.Current();
            }
            if (Tuning.Active.Hang)
            {
                int tc = torso.Count;
                if (torsoCaps.Length != tc) torsoCaps = new Capsule[tc];
                for (int c = 0; c < tc; c++)
                {
                    DynamicBoneCollider nat = torso[c].Native;
                    if (!object.ReferenceEquals(nat, null))
                    {
                        CachedCollider entry;
                        if (!colliderCache.TryGetValue(nat, out entry))
                        {
                            if (nat != null) entry = BoneAdapter.SampleDynamicCollider(nat, colliderTransforms);
                            colliderCache[nat] = entry;
                        }
                        if (entry.State == 2)
                            torsoCaps[c] = new Capsule { A = entry.Bc.A, B = entry.Bc.B, OldA = entry.Bc.A, OldB = entry.Bc.B, Radius = entry.Bc.Radius };
                        else
                            torsoCaps[c] = new Capsule();
                    }
                    else torsoCaps[c] = torso[c].Current();
                }
            }
            // Compute side normals via exact Unity TransformDirection on the main thread (few dozen per garment).
            Side[] sides = Solver.Sides;
            for (int i = 0; i < sides.Length; i++)
            {
                int fi = sideFrameIndex[i];
                if (fi < 0) continue;
                Transform sf = sideFrames[fi];
                if (sf != null)
                {
                    Side side = sides[i];
                    side.Normal = Convert.ToV(sf.TransformDirection(localSides[i]).normalized);
                    sides[i] = side;
                }
            }
            bool canParallel = allPortable && Coordinator.UsePort && !Coordinator.ShadowPort && !Solver.UseSurfaceExtra;
            pendingMargin = margin; pendingStrength = strength; pendingDeltaTime = deltaTime;
            pendingSteps = steps; pendingReset = reset;
            if (canParallel)
            {
                pendingApply = true;
#if !COM3D2
                if (nativeGarment != IntPtr.Zero && NativeAccel.Available && !Solver.Trace)
                {
                    bool allSim = true;
                    for (int i = 0; i < boneCount; i++) if (!Bones[i].Simulated) { allSim = false; break; }
                    if (allSim)
                    {
                        if (!nativeSynced)
                        {
                            for (int i = 0; i < n; i++) natHeld[i] = heldNodes[i] ? (byte)1 : (byte)0;
                            for (int c = 0; c < colCount; c++)
                            {
                                ColliderBinding cb = Colliders[c];
                                natHasLast[c] = cb.HasLast ? (byte)1 : (byte)0;
                                natSyncCaps[c] = new SgCapsuleIn { Ax = cb.Last.A.X, Ay = cb.Last.A.Y, Az = cb.Last.A.Z, Bx = cb.Last.B.X, By = cb.Last.B.Y, Bz = cb.Last.B.Z, Radius = cb.Last.Radius, SurfaceOnly = cb.Last.SurfaceOnly ? (byte)1 : (byte)0 };
                            }
                            if (lastReference == null || lastReference.Length != n) lastReference = new V3[n];
                            NativeAccel.GarmentSyncIn(nativeGarment, natHeld, natSyncCaps, natHasLast, lastReference, hasLastReference, forceReset, stuckTime, recoveryCooldown, Solver.Recoveries, Recoveries);
                            nativeSynced = true;
                        }
                        int bcCursor = 0;
                        for (int i = 0; i < boneCount; i++)
                        {
                            SgChainFrame cf = new SgChainFrame();
                            Bones[i].FillNative(ref cf, natNodes, ref natBodyCols, ref bcCursor);
                            natChains[i] = cf;
                        }
                        for (int c = 0; c < colCount; c++)
                        {
                            Capsule cap = drapeCaps[c];
                            natDrapeCaps[c] = new SgCapsuleIn { Ax = cap.A.X, Ay = cap.A.Y, Az = cap.A.Z, Bx = cap.B.X, By = cap.B.Y, Bz = cap.B.Z, Radius = cap.Radius, SurfaceOnly = cap.SurfaceOnly ? (byte)1 : (byte)0 };
                        }
                        int torsoCount = Tuning.Active.Hang ? torso.Count : 0;
                        if (torsoCount > natTorsoCaps.Length) natTorsoCaps = new SgCapsuleIn[torsoCount];
                        for (int c = 0; c < torsoCount; c++)
                        {
                            Capsule cap = torsoCaps[c];
                            natTorsoCaps[c] = new SgCapsuleIn { Ax = cap.A.X, Ay = cap.A.Y, Az = cap.A.Z, Bx = cap.B.X, By = cap.B.Y, Bz = cap.B.Z, Radius = cap.Radius, SurfaceOnly = cap.SurfaceOnly ? (byte)1 : (byte)0 };
                        }
                        SgGarmentParams gp;
                        gp.Margin = margin; gp.Strength = strength; gp.DeltaTime = deltaTime;
                        gp.DrapeSlack = Tuning.Active.DrapeSlack; gp.StuckDepth = Tuning.Active.StuckDepth;
                        gp.StuckSeconds = Tuning.Active.StuckSeconds; gp.RecoveryCooldown = Tuning.Active.RecoveryCooldown;
                        gp.MaxContactCorrection = Solver.MaxContactCorrection; gp.MaxSweepCorrection = Solver.MaxSweepCorrection;
                        gp.MaxSurfaceExtra = Solver.MaxSurfaceExtra; gp.HemSmoothing = Solver.HemSmoothing;
                        gp.ReferenceJump = referenceJump;
                        gp.Steps = steps; gp.Iterations = Solver.Iterations; gp.Substeps = Solver.Substeps;
                        gp.SideFrameCount = sideFrameRots.Length; gp.TorsoCount = torsoCount; gp.BodyColliderTotal = bcCursor;
                        gp.Reset = reset ? (byte)1 : (byte)0; gp.Drape = Tuning.Active.Drape ? (byte)1 : (byte)0;
                        gp.Hang = Tuning.Active.Hang ? (byte)1 : (byte)0; gp.AllowDeficit = Tuning.Active.AllowDeficit ? (byte)1 : (byte)0;
                        gp.OneSide = Tuning.Active.OneSide ? (byte)1 : (byte)0; gp.HeldRelax = Tuning.Active.HeldRelax ? (byte)1 : (byte)0;
                        gp.Settle = Solver.SettleEnabled ? (byte)1 : (byte)0; gp.NodeCollision = Solver.NodeCollision ? (byte)1 : (byte)0;
                        gp.PanelCollision = Solver.IncludePanelCollision ? (byte)1 : (byte)0; gp.ParentSide = Solver.ParentSideRule ? (byte)1 : (byte)0;
                        gp.UseSides = Solver.UseSides ? (byte)1 : (byte)0; gp.UseBending = Solver.UseBending ? (byte)1 : (byte)0;
                        gp.UseSeams = Solver.UseSeams ? (byte)1 : (byte)0; gp.UseSurfaceExtra = 0;
                        gp.P0 = gp.P1 = 0;
                        NativeAccel.GarmentPrepare(nativeGarment, ref gp, natChains, natNodes, natDrapeCaps, natTorsoCaps, sideFrameRots, natBodyCols);
                        PendingNative = true;
                    }
                    else nativeSynced = false;
                }
                else nativeSynced = false;
#endif
                return true;
            }
            nativeSynced = false;
            for (int i = 0; i < boneCount; i++) Bones[i].FinishCacheMath();
            // Fallback: non-portable DynamicBone_Ver01, ShadowPort, or SurfaceExtra sampling runs on main thread.
            long timer = System.Diagnostics.Stopwatch.GetTimestamp();
            draped = Tuning.Active.Drape && Coordinator.UsePort && LayRestMath(margin);
            double lay = Ms(timer), port = 0, solve = 0;
            if (!draped) { for (int i = 0; i < Solver.Deficit.Length; i++) Solver.Deficit[i] = 0; Solver.Outward = new V3[0]; }
            Solver.UseOutward = Tuning.Active.OneSide;
            for (int step = 0; step < steps; step++)
            {
                timer = System.Diagnostics.Stopwatch.GetTimestamp();
#if COM3D2
                calm.Restore(Bones);
#endif
                foreach (BoneAdapter b in Bones) b.Substep(heldNodes, draped ? restPose : null, draped ? drapedPose : null);
                port += Ms(timer); timer = System.Diagnostics.Stopwatch.GetTimestamp();
                SolveOnce(margin, strength, reset && step == 0);
                solve += Ms(timer);
            }
            LayMs += (lay - LayMs) * .05; PortMs += (port - PortMs) * .05; SolveMs += (solve - SolveMs) * .05;
            return false;
        }
        void UpdateSideNormals()
        {
            Side[] sides = Solver.Sides;
            for (int i = 0; i < sides.Length; i++)
            {
                int fi = sideFrameIndex[i];
                if (fi < 0) continue;
                Quaternion q = sideFrameRots[fi];
                Vector3 v = localSides[i];
                float num = q.x * 2f, num2 = q.y * 2f, num3 = q.z * 2f;
                float num4 = q.x * num, num5 = q.y * num2, num6 = q.z * num3;
                float num7 = q.x * num2, num8 = q.x * num3, num9 = q.y * num3;
                float num10 = q.w * num, num11 = q.w * num2, num12 = q.w * num3;
                float nx = (1f - (num5 + num6)) * v.x + (num7 - num12) * v.y + (num8 + num11) * v.z;
                float ny = (num7 + num12) * v.x + (1f - (num4 + num6)) * v.y + (num9 - num10) * v.z;
                float nz = (num8 - num11) * v.x + (num9 + num10) * v.y + (1f - (num4 + num5)) * v.z;
                float lSq = nx * nx + ny * ny + nz * nz;
                Side side = sides[i];
                if (lSq > 1e-10f) { float inv = 1f / (float)Math.Sqrt(lSq); side.Normal = new V3(nx * inv, ny * inv, nz * inv); }
                else side.Normal = new V3();
                sides[i] = side;
            }
        }
        // Pure-math physics execution, safe to run on a background worker thread.
        public void ComputeStep()
        {
            PendingNative = false;
            nativeSynced = false;
            long timer = System.Diagnostics.Stopwatch.GetTimestamp();
            for (int i = 0; i < Bones.Count; i++) Bones[i].FinishCacheMath();
            draped = Tuning.Active.Drape && LayRestMath(pendingMargin);
            double lay = Ms(timer), port = 0, solve = 0;
            if (!draped) { for (int i = 0; i < Solver.Deficit.Length; i++) Solver.Deficit[i] = 0; Solver.Outward = new V3[0]; }
            Solver.UseOutward = Tuning.Active.OneSide;
            // Precompute link rest lengths once per frame from cached references.
            // For seam links (TensionOnly), allow the draped ring circumference around the body
            // so thicker bodies or wide stances do not fight the colliders and twist the skirt.
            for (int i = 0; i < Bones.Count; i++) Bones[i].Read(Solver.Nodes);
            bool hasDraped = draped && drapedPose.Length == Solver.Nodes.Length;
            for (int i = 0; i < Solver.Links.Length; i++)
            {
                Link link = Solver.Links[i];
                float refLen = (Solver.Nodes[link.A].Reference - Solver.Nodes[link.B].Reference).Length;
                if (link.Bending) link.Length = refLen * link.Rest;
                else if (link.TensionOnly && hasDraped)
                {
                    float drapeLen = (drapedPose[link.A] - drapedPose[link.B]).Length;
                    link.Length = drapeLen > refLen ? drapeLen : refLen;
                }
                else link.Length = refLen;
                Solver.Links[i] = link;
            }
            for (int step = 0; step < pendingSteps; step++)
            {
                timer = System.Diagnostics.Stopwatch.GetTimestamp();
#if COM3D2
                calm.Restore(Bones);
#endif
                for (int i = 0; i < Bones.Count; i++) Bones[i].SubstepMath(heldNodes, draped ? restPose : null, draped ? drapedPose : null);
                port += Ms(timer); timer = System.Diagnostics.Stopwatch.GetTimestamp();
                SolveOnceMath(pendingMargin, pendingStrength, pendingReset && step == 0, pendingDeltaTime);
                solve += Ms(timer);
            }
            LayMs += (lay - LayMs) * .05; PortMs += (port - PortMs) * .05; SolveMs += (solve - SolveMs) * .05;
        }
        public void ApplyStep()
        {
            if (!pendingApply) return;
            pendingApply = false;
            if (PendingNative)
            {
                PendingNative = false;
                int n = Solver.Nodes.Length, colCount = Colliders.Count, slots = colCount * n;
                bool wantDrape = Tuning.Active.RigidFinish || Tuning.Active.HemFall;
                if (wantDrape)
                {
                    if (Solver.Deficit.Length != slots) Solver.Deficit = new float[slots];
                    if (Solver.Outward.Length != slots) Solver.Outward = new V3[slots];
                }
                SgGarmentOut gOut;
                NativeAccel.GarmentReadOut(nativeGarment, out gOut, natOutPos, natOutPrev, natHeld, Solver.Deficit, Solver.Outward, wantDrape);
                Solver.Margin = pendingMargin;
                Solver.Strength = pendingStrength;
                draped = gOut.Draped != 0;
                Solver.UseOutward = Tuning.Active.OneSide;
                if (wantDrape && !draped && Solver.Outward.Length != 0) Solver.Outward = new V3[0];
                for (int i = 0; i < Bones.Count; i++) Bones[i].ApplyNativeParticles(natOutPos, natOutPrev);
                Node[] nodes = Solver.Nodes;
                for (int i = 0; i < n; i++)
                {
                    int o = i * 3;
                    nodes[i].Position = new V3(natOutPos[o], natOutPos[o + 1], natOutPos[o + 2]);
                    nodes[i].Previous = new V3(natOutPrev[o], natOutPrev[o + 1], natOutPrev[o + 2]);
                    heldNodes[i] = natHeld[i] != 0;
                }
                Capsule[] sCaps = Solver.Colliders;
                for (int c = 0; c < colCount; c++)
                {
                    ColliderBinding cb = Colliders[c];
                    if (cb.LocalPatch) { sCaps[c] = new Capsule(); continue; }
                    sCaps[c] = cb.SampleFrom(drapeCaps[c], pendingReset);
                }
                Solver.Contacts = gOut.Contacts;
                Solver.Recoveries = gOut.SolverRecoveries;
                Recoveries = gOut.GarmentRecoveries;
                forceReset = gOut.ForceReset != 0;
                stuckTime = gOut.StuckTime;
                recoveryCooldown = gOut.RecoveryCooldown;
                LayMs += (gOut.LayMs - LayMs) * .05;
                PortMs += (gOut.PortMs - PortMs) * .05;
                SolveMs += (gOut.SolveMs - SolveMs) * .05;
                for (int i = 0; i < Bones.Count; i++)
                {
                    BoneAdapter b = Bones[i];
                    b.ResetTransformsForApply();
                    b.Accessor.Apply(b.Component);
                }
                ClearDrawn();
                MeasureJitter();
                return;
            }
            for (int i = 0; i < Bones.Count; i++)
            {
                BoneAdapter b = Bones[i];
                if (!b.Simulated) continue;
                b.Accessor.Apply(b.Component);
            }
            ClearDrawn();
        }
        public void Step(float margin, float strength)
        {
            if (PrepareStep(margin, strength, Time.deltaTime, false, Time.frameCount))
            {
                ComputeStep();
                ApplyStep();
            }
        }
        // Pure-math drape using per-frame cached rest poses and capsules.
        bool LayRestMath(float margin)
        {
            int n = Solver.Nodes.Length;
            if (n == 0 || Colliders.Count == 0) return false;
            for (int bi = 0; bi < Bones.Count; bi++)
            {
                BoneAdapter b = Bones[bi];
                for (int i = 0; i < b.Particles.Length; i++) restPose[b.Offset + i] = Convert.ToV(b.Reference(i));
            }
            Capsule[] obstacles = null;
            if (Tuning.Active.Hang)
            {
                if (hungPose.Length != n) hungPose = new V3[n];
                Drape.Hang(restPose, Solver.Parents, new V3(0, -1, 0), hungPose);
                System.Array.Copy(hungPose, restPose, n);
                obstacles = torsoCaps;
            }
            for (int i = 0; i < n; i++) nodeRadius[i] = surfaceNodes[i] ? 0 : Solver.Nodes[i].Radius;
            int slots = drapeCaps.Length * n;
            if (Solver.Deficit.Length != slots) Solver.Deficit = new float[slots];
            float drapeMargin = margin + Tuning.Active.DrapeSlack * .001f;
            float[] extra = Solver.UseSurfaceExtra ? Solver.SurfaceExtra : null;
            Drape.Resolve(restPose, Solver.Parents, drapeCaps, nodeRadius, drapeMargin, margin, extra, drapedPose, Solver.Deficit, obstacles);
            if (!Tuning.Active.AllowDeficit) for (int i = 0; i < slots; i++) Solver.Deficit[i] = 0;
            if (Solver.Outward.Length != slots) Solver.Outward = new V3[slots];
            Drape.Sides(drapedPose, drapeCaps, Solver.Outward);
            return true;
        }
        void SolveOnceMath(float margin, float strength, bool reset, float deltaTime)
        {
            for (int i = 0; i < Bones.Count; i++) Bones[i].Read(Solver.Nodes);
            reset |= ReferenceJumped();
            for (int i = 0; i < surfaceNodes.Length; i++) if (surfaceNodes[i]) Solver.Nodes[i].Radius = 0;
            for (int i = 0; i < Colliders.Count; i++)
            {
                if (!Solver.UseSurfaceExtra && Colliders[i].LocalPatch) { Solver.Colliders[i] = new Capsule(); continue; }
                Solver.Colliders[i] = Colliders[i].SampleFrom(drapeCaps[i], reset);
            }
            Solver.Margin = margin; Solver.Strength = strength;
            if (reset)
            {
                Solver.Recover(); forceReset = false;
                if (draped && drapedPose.Length == Solver.Nodes.Length)
                    for (int i = 0; i < Solver.Nodes.Length; i++)
                        if (Solver.Nodes[i].InverseMass > 0 && drapedPose[i].Finite) Solver.Nodes[i].Position = Solver.Nodes[i].Previous = drapedPose[i];
            }
            if (heldNodes.Length != Solver.Nodes.Length) heldNodes = new bool[Solver.Nodes.Length];
            Solver.HeldLastStep = heldNodes;
            Solver.Solve();
#if COM3D2
            calm.Run(Solver.Nodes, reset);
#endif
            for (int i = 0; i < heldNodes.Length; i++) heldNodes[i] = Solver.Held(i, HeldThreshold);
            int penetrating = 0, free = 0;
            float stuckDepth = Tuning.Active.StuckDepth * .001f;
            for (int i = 0; i < Solver.Nodes.Length; i++)
            {
                Node node = Solver.Nodes[i]; if (node.InverseMass <= 0) continue;
                free++;
                for (int c = 0; c < Solver.Colliders.Length; c++)
                {
                    Capsule cap = Solver.Colliders[c]; if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                    float lim = cap.Radius + node.Radius - stuckDepth;
                    if (lim <= 0f) continue;
                    V3 np = node.Position;
                    if (np.X < (cap.A.X < cap.B.X ? cap.A.X : cap.B.X) - lim || np.X > (cap.A.X > cap.B.X ? cap.A.X : cap.B.X) + lim
                        || np.Y < (cap.A.Y < cap.B.Y ? cap.A.Y : cap.B.Y) - lim || np.Y > (cap.A.Y > cap.B.Y ? cap.A.Y : cap.B.Y) + lim
                        || np.Z < (cap.A.Z < cap.B.Z ? cap.A.Z : cap.B.Z) - lim || np.Z > (cap.A.Z > cap.B.Z ? cap.A.Z : cap.B.Z) + lim) continue;
                    if ((np - Geometry.OnSegment(np, cap.A, cap.B)).LengthSquared < lim * lim) { penetrating++; break; }
                }
            }
            recoveryCooldown = recoveryCooldown > deltaTime ? recoveryCooldown - deltaTime : 0f;
            bool stuck = free > 0 && penetrating * 4 >= free;
            stuckTime = stuck ? stuckTime + deltaTime : 0f;
            if (stuckTime > Tuning.Active.StuckSeconds && recoveryCooldown <= 0f) { forceReset = true; stuckTime = 0f; recoveryCooldown = Tuning.Active.RecoveryCooldown; Recoveries++; }
#if COM3D2
            calm.Show(Solver.Nodes);
#endif
            for (int i = 0; i < Bones.Count; i++) Bones[i].Write(Solver.Nodes);
            MeasureJitter();
        }
        void ApplyTuning()
        {
            Solver.Iterations = Tuning.Active.Iterations > 0 ? Tuning.Active.Iterations : defaultIterations;
            Solver.SettleEnabled = Tuning.Active.Settle;
            Solver.NodeCollision = Tuning.Active.NodeCollision;
            Solver.IncludePanelCollision = Tuning.Active.PanelCollision;
            Solver.ParentSideRule = Tuning.Active.ParentSide;
            Solver.UseSides = Tuning.Active.SidePlanes;
            Solver.UseBending = Tuning.Active.Bending;
            Solver.UseSeams = Tuning.Active.Seams;
            // The cloth pass clears the cloth itself, so the bones are not asked to.
            Solver.UseSurfaceExtra = Tuning.Active.SurfaceClearance && !(Tuning.Active.ClothPass && Tuning.StopClipping.Value);
            Solver.MaxContactCorrection = Tuning.Active.ContactCap * .001f;
            Solver.MaxSweepCorrection = Tuning.Active.SweepCap * .001f;
            Solver.MaxSurfaceExtra = Tuning.Active.SurfaceCap * .001f;
            Solver.SurfaceExtraBlend = Tuning.Active.SurfaceBlend * .01f;
            Solver.HemSmoothing = Tuning.Active.HemSmoothing * .01f;
            Coordinator.UsePort = Tuning.Active.UsePort;
        }
        void MeasureJitter()
        {
            int n = Solver.Nodes.Length;
            if (jitterPrev1.Length != n) { jitterPrev1 = new V3[n]; jitterPrev2 = new V3[n]; for (int i = 0; i < n; i++) jitterPrev1[i] = jitterPrev2[i] = Relative(i); return; }
            float worst = 0;
            for (int i = 0; i < n; i++)
            {
                V3 now = Relative(i);
                float a = (now - jitterPrev1[i] * 2 + jitterPrev2[i]).Length;
                if (a > worst) worst = a;
                jitterPrev2[i] = jitterPrev1[i]; jitterPrev1[i] = now;
            }
            if (worst > .5f) return;
            JitterMm += (worst * 1000 - JitterMm) * .05f;
        }
        V3 Relative(int i) { return rootOf.Length == Solver.Nodes.Length ? Solver.Nodes[i].Position - Solver.Nodes[rootOf[i]].Position : Solver.Nodes[i].Position; }
        // Native's own rule: steps owed by the accumulated frame time, at most
        // three, and the remainder dropped when three are owed.
        int Substeps(float deltaTime)
        {
            float rate = Bones.Count > 0 ? Bones[0].Rate : 60;
            if (rate <= 0) return 1;
            float period = 1f / rate;
            if (deltaTime < 0 || float.IsNaN(deltaTime) || float.IsInfinity(deltaTime)) deltaTime = 0;
            stepTime += deltaTime;
            int steps = 0;
            while (stepTime >= period)
            {
                stepTime -= period;
                if (++steps >= Mathf.Clamp(Tuning.Active.MaxSteps, 1, 3)) { stepTime = 0; break; }
            }
            return steps;
        }
        void SolveOnce(float margin, float strength, bool reset)
        {
            foreach (BoneAdapter b in Bones) b.Read(Solver.Nodes);
            // A scene load, an animation change or a scrub moves the whole skeleton
            // without moving the character object, so the root test above sees
            // nothing. The particles are then left a body-length behind the rig and
            // the garment spends the next second folding itself back - which reads,
            // correctly, as the skirt exploding every time the user touches the
            // animation. The rig's own rest pose is what jumped, so watch that.
            reset |= ReferenceJumped();
            // Native radii approximate a patch with a sphere. Explicit panels use the clearance instead.
            for(int i=0;i<surfaceNodes.Length;i++) if(surfaceNodes[i]) Solver.Nodes[i].Radius=0;
            for (int i = 0; i < Colliders.Count; i++) Solver.Colliders[i] = Colliders[i].Sample(reset);
            Solver.Margin = margin; Solver.Strength = strength;
            bool hasDraped = draped && drapedPose.Length == Solver.Nodes.Length;
            for (int i = 0; i < Solver.Links.Length; i++)
            {
                Link link = Solver.Links[i];
                float refLen = (Solver.Nodes[link.A].Reference - Solver.Nodes[link.B].Reference).Length;
                if (link.Bending) link.Length = refLen * link.Rest;
                else if (link.TensionOnly && hasDraped)
                {
                    float drapeLen = (drapedPose[link.A] - drapedPose[link.B]).Length;
                    link.Length = drapeLen > refLen ? drapeLen : refLen;
                }
                else link.Length = refLen;
                Solver.Links[i] = link;
            }
            for (int i = 0; i < Solver.Sides.Length; i++)
            {
                Side side = Solver.Sides[i]; Transform frame = Colliders[side.Collider].Frame;
                if (frame != null) { side.Normal = Convert.ToV(frame.TransformDirection(localSides[i]).normalized); Solver.Sides[i] = side; }
            }
            if (reset)
            {
                // Contacts sampled from the old shape have nothing to say about the
                // recovered one; Recover drops them and the next sample rebuilds them.
                Solver.Recover(); forceReset = false;
                // Recovered onto the rig's rest pose, a seated skirt starts inside
                // both thighs; the draped pose is the same shape, already outside.
                if (draped && drapedPose.Length == Solver.Nodes.Length)
                    for (int i = 0; i < Solver.Nodes.Length; i++)
                        if (Solver.Nodes[i].InverseMass > 0 && drapedPose[i].Finite) Solver.Nodes[i].Position = Solver.Nodes[i].Previous = drapedPose[i];
            }

            // Panel collision is cheap. Running it on the rendered-surface budget
            // delivered it as the same periodic shove, so it runs every frame.
            if (heldNodes.Length != Solver.Nodes.Length) heldNodes = new bool[Solver.Nodes.Length];
            Solver.HeldLastStep = heldNodes;
            // On a rendered-surface frame, measure the extra clearance each
            // node's cloth needs first, so this solve already honours it.
            // The rendered surface is measured every Nth physics step, not on a
            // wall-clock budget. On wall time the sample landed on a different
            // step depending on how fast frames were drawn, the clearance it
            // feeds changed on a beat between the frame rate and the 60 Hz
            // step, and the skirt shook in that beat on a character sitting
            // still (a five-step cycle at 144 FPS).
            float rate = Bones.Count > 0 ? Bones[0].Rate : 60;
            int every = Mathf.Max(1, Mathf.RoundToInt((rate > 0 ? rate : 60) / Mathf.Max(1, Tuning.Active.SurfaceRate)));
            bool sample = surfacePending || (++solveCount % every) == 0;
            if(sample && Solver.UseSurfaceExtra)
            {
                surfacePending=false;
                long started=System.Diagnostics.Stopwatch.GetTimestamp();
                foreach (BoneAdapter b in Bones) b.Write(Solver.Nodes);
                foreach (BoneAdapter b in Bones) if (b.Simulated) b.Accessor.Apply(b.Component);
                surface.Sample();
                double sampleMs=(System.Diagnostics.Stopwatch.GetTimestamp()-started)*1000.0/System.Diagnostics.Stopwatch.Frequency;
                SurfaceSampleMs+=(sampleMs-SurfaceSampleMs)*.05;
            }
            Solver.Solve();
#if COM3D2
            calm.Run(Solver.Nodes, reset);
#endif
            for (int i = 0; i < heldNodes.Length; i++) heldNodes[i] = Solver.Held(i, HeldThreshold);
            // Recovery exists for invalid motion and teleports. Cloth lying against a
            // body sits a few millimetres inside a capsule all the time, and treating
            // that as stuck snapped the whole garment back to its reference every two
            // seconds - motion with no cause, on a character standing still.
            int penetrating = 0, free = 0;
            for (int i = 0; i < Solver.Nodes.Length; i++)
            {
                Node node = Solver.Nodes[i]; if (node.InverseMass <= 0) continue;
                free++;
                for (int c = 0; c < Solver.Colliders.Length; c++)
                {
                    Capsule cap = Solver.Colliders[c]; if (cap.Radius <= 0) continue;
                    if ((node.Position - Geometry.OnSegment(node.Position, cap.A, cap.B)).Length < cap.Radius + node.Radius - Tuning.Active.StuckDepth * .001f) { penetrating++; break; }
                }
            }
            recoveryCooldown = Mathf.Max(0, recoveryCooldown - Time.deltaTime);
            bool stuck = free > 0 && penetrating * 4 >= free;
            stuckTime = stuck ? stuckTime + Time.deltaTime : 0;
            if (stuckTime > Tuning.Active.StuckSeconds && recoveryCooldown <= 0) { forceReset = true; stuckTime = 0; recoveryCooldown = Tuning.Active.RecoveryCooldown; Recoveries++; }
#if COM3D2
            calm.Show(Solver.Nodes);
#endif
            foreach (BoneAdapter b in Bones) b.Write(Solver.Nodes);
            foreach (BoneAdapter b in Bones) if (b.Simulated) b.Accessor.Apply(b.Component);
            ClearDrawn();
            MeasureJitter();
        }
        // The skirt is drawn by bones of fixed length. The solver keeps the
        // particles out of the body, but where a contact won by stretching a
        // chain the drawn bone still hangs at its rest length from its parent
        // and lands back inside the thigh; and bones past the last simulated
        // one (cf_j_sk_xx_04 and _05 on the official pleats) stick out at their
        // rest angle whatever the leg does. With the rigid finish on, each drawn
        // bone, from the waist down, is turned about its parent just enough
        // that its child clears the leg, on the side the solver uses for it.
        // Display only: the particles are untouched, so the physics is the
        // same as without it and nothing here can feed back into the next step.
        //
        // The hem falls (Tuning.HemFall, both levels). The game never aims the
        // LAST simulated bone: it keeps its rest angle to the link above it, and
        // the cloth skinned past it (the hem) carries on in that link's
        // direction. Where the last link climbs over a leg - a front panel on a
        // crossed thigh, which rises toward the knee - the hem carries on
        // climbing and stands up off the lap like a fin. Cloth resting on the
        // body falls past the contact instead. So where a chain's last node
        // rests on or near the body, the hem is turned down with gravity until
        // it points at least a little below level, then cleared out of the legs
        // like any drawn bone, so it lies along the thigh. A hem swinging in
        // open air, away from the body, is left alone.
        void ClearDrawn()
        {
            if (!Tuning.Active.RigidFinish && !Tuning.Active.HemFall) return;
            if (drawn == null)
            {
                drawn = new Transform[Bones.Count][]; drawnNode = new int[Bones.Count][]; drawnTurn = new Quaternion[Bones.Count][];
                for (int k = 0; k < Bones.Count; k++)
                {
                    BoneAdapter b = Bones[k];
                    List<Transform> chain = new List<Transform>(); List<int> nodes = new List<int>();
                    bool linear = true;
                    for (int i = 1; i < b.Parents.Length; i++) if (b.Parents[i] != i - 1) linear = false;
                    if (linear)
                    {
                        for (int i = 0; i < b.Transforms.Length; i++) { chain.Add(b.Transforms[i]); nodes.Add(b.Offset + i); }
                        Transform last = b.Transforms.Length > 0 ? b.Transforms[b.Transforms.Length - 1] : null;
                        for (Transform t = last; t != null && t.childCount > 0; ) { t = t.GetChild(0); chain.Add(t); nodes.Add(b.Offset + b.Transforms.Length - 1); }
                    }
                    if (chain.Contains(null)) chain.Clear();
                    drawn[k] = chain.ToArray(); drawnNode[k] = nodes.ToArray();
                    drawnTurn[k] = new Quaternion[chain.Count];
                    for (int j = 0; j < chain.Count; j++) drawnTurn[k][j] = Quaternion.identity;
                }
            }
            int n = Solver.Nodes.Length, chains = Bones.Count, levels = 0;
            for (int k = 0; k < chains; k++) if (drawn[k].Length > levels) levels = drawn[k].Length;
            if (levels <= 1) return;
            if (drawnWant.Length != chains) drawnWant = new Quaternion[chains];
            if (levelHasTurn.Length != levels) levelHasTurn = new bool[levels];
            bool rigid = Tuning.Active.RigidFinish, fall = Tuning.Active.HemFall;
            // Fast check in Medium mode: if no chain has a tail bone and no prior turn exists, nothing to do.
            if (!rigid)
            {
                bool anyTail = false;
                for (int k = 0; k < chains; k++) if (drawn[k].Length > Bones[k].Transforms.Length) { anyTail = true; break; }
                if (!anyTail) return;
            }
            // Pre-filter active non-surface colliders with precomputed AABB & segment vectors once per ClearDrawn.
            Capsule[] allCaps = Solver.Colliders;
            if (drawnCaps.Length < allCaps.Length) drawnCaps = new ActiveCap[allCaps.Length];
            int acCount = 0;
            float sMargin = Solver.Margin;
            for (int c = 0; c < allCaps.Length; c++)
            {
                Capsule cap = allCaps[c];
                if (cap.Radius <= 0f || cap.SurfaceOnly) continue;
                ActiveCap ac;
                ac.Index = c; ac.A = cap.A; ac.B = cap.B;
                ac.Ax = cap.A.X; ac.Ay = cap.A.Y; ac.Az = cap.A.Z;
                ac.Dx = cap.B.X - ac.Ax; ac.Dy = cap.B.Y - ac.Ay; ac.Dz = cap.B.Z - ac.Az;
                ac.DSq = ac.Dx * ac.Dx + ac.Dy * ac.Dy + ac.Dz * ac.Dz;
                ac.MinX = ac.Ax < cap.B.X ? ac.Ax : cap.B.X; ac.MaxX = ac.Ax > cap.B.X ? ac.Ax : cap.B.X;
                ac.MinY = ac.Ay < cap.B.Y ? ac.Ay : cap.B.Y; ac.MaxY = ac.Ay > cap.B.Y ? ac.Ay : cap.B.Y;
                ac.MinZ = ac.Az < cap.B.Z ? ac.Az : cap.B.Z; ac.MaxZ = ac.Az > cap.B.Z ? ac.Az : cap.B.Z;
                ac.RadiusPlusMargin = cap.Radius + sMargin;
                drawnCaps[acCount++] = ac;
            }
            drawnCapCount = acCount;
            bool useSurf = Solver.UseSurfaceExtra, useOut = Solver.UseOutward;
            float[] surfExtra = Solver.SurfaceExtra, deficit = Solver.Deficit;
            V3[] outward = Solver.Outward;
            int surfLen = surfExtra.Length, defLen = deficit.Length, outLen = outward.Length;
            // The garment's centre, for the one direction a straight-up hem has
            // no other reason to fall toward: outward.
            V3 centre = new V3(); int roots = 0;
            for (int i = 0; i < n; i++) if (Solver.Parents[i] < 0) { centre += Solver.Nodes[i].Position; roots++; }
            if (roots > 0) centre = centre / roots;
            // Level by level from the waist, all chains together: first what each
            // chain's bone wants, then each chain takes the largest of its own
            // turn and half of each neighbour's. A chain turned out of the leg on
            // its own stretched the cloth between it and the next chain into a
            // strip that cut across the thigh; dragged along, the neighbours keep
            // the panel whole.
            for (int j = 1; j < levels; j++)
            {
                bool anyWant = false;
                for (int k = 0; k < chains; k++)
                {
                    drawnWant[k] = Quaternion.identity;
                    if (!Bones[k].Simulated || j >= drawn[k].Length) continue;
                    Transform[] chain = drawn[k];
                    // Only simulated bones are reset to their rest pose every frame;
                    // a turn put on a tail bone would pile up frame after frame. So
                    // a tail point is cleared by turning the last simulated bone.
                    int simulated = Bones[k].Transforms.Length;
                    // Medium touches only the hem past the last simulated bone,
                    // and only where it rests on the body; High every drawn bone.
                    bool firstTail = j == simulated;
                    if (!rigid && !(fall && firstTail)) continue;
                    Transform pivot = chain[j - 1 < simulated - 1 ? j - 1 : simulated - 1], child = chain[j];
                    int node = drawnNode[k][j];
                    V3 pv = Convert.ToV(pivot.position), start = Convert.ToV(child.position), x = start;
                    float length = (start - pv).Length;
                    bool moved = false;
                    if (fall && firstTail)
                    {
                        x = Fall(pv, x, length, Touch(Solver.Nodes[node].Position, node, n), centre, node, n);
                        moved = (x - start).LengthSquared > 1e-10f;
                        // Medium only lowers the hem, and only until it meets the
                        // body: pushing it back out of a leg can send it out on
                        // the far side, which on a crossed thigh is straight up.
                        if (!rigid)
                        {
                            if (!moved || !x.Finite) continue;
                            Vector3 f = Convert.ToUnity(start - pv), t = Convert.ToUnity(x - pv);
                            if (f.sqrMagnitude > 1e-10f && t.sqrMagnitude > 1e-10f) { drawnWant[k] = Quaternion.FromToRotation(f, t); anyWant = true; }
                            continue;
                        }
                    }
                    // Every capsule in turn, then back onto the bone's length from
                    // its pivot - the drape's own iteration, which moves smoothly
                    // as the leg moves. Taking only the deepest capsule flipped
                    // between overlapping thigh capsules from frame to frame.
                    for (int pass = 0; pass < 3; pass++)
                    {
                        bool inside = false;
                        for (int ci = 0; ci < acCount; ci++)
                        {
                            ActiveCap ac = drawnCaps[ci];
                            int slot = ac.Index * n + node;
                            float ex = useSurf && slot < surfLen ? surfExtra[slot] : 0f;
                            if (slot < defLen) ex -= deficit[slot];
                            float r = ac.RadiusPlusMargin + ex;
                            if (r <= 0f) continue;
                            if (x.X < ac.MinX - r || x.X > ac.MaxX + r
                                || x.Y < ac.MinY - r || x.Y > ac.MaxY + r
                                || x.Z < ac.MinZ - r || x.Z > ac.MaxZ + r) continue;
                            float qx = ac.Ax, qy = ac.Ay, qz = ac.Az;
                            if (ac.DSq > 1e-12f)
                            {
                                float u = ((x.X - ac.Ax) * ac.Dx + (x.Y - ac.Ay) * ac.Dy + (x.Z - ac.Az) * ac.Dz) / ac.DSq;
                                if (u > 1f) u = 1f;
                                if (u > 0f) { qx += ac.Dx * u; qy += ac.Dy * u; qz += ac.Dz * u; }
                            }
                            float rx = x.X - qx, ry = x.Y - qy, rz = x.Z - qz;
                            float radSq = rx * rx + ry * ry + rz * rz;
                            if (radSq >= r * r) continue;
                            V3 axis = new V3(qx, qy, qz), radial = new V3(rx, ry, rz);
                            V3 side = useOut && slot < outLen ? outward[slot] : new V3();
                            bool hasSide = side.X * side.X + side.Y * side.Y + side.Z * side.Z > 0f;
                            V3 normal = hasSide ? Drape.Mirror(radial, side) : Drape.OutsideNormal(pv, ac.A, ac.B, radial);
                            if (hasSide) { float w = (float)Math.Sqrt(radSq) / r; if (w > 1f) w = 1f; normal = new V3(normal.X * w + side.X * (1f - w), normal.Y * w + side.Y * (1f - w), normal.Z * w + side.Z * (1f - w)).Unit(side); }
                            x = new V3(qx + normal.X * r, qy + normal.Y * r, qz + normal.Z * r);
                            inside = true;
                        }
                        float hx = x.X - pv.X, hy = x.Y - pv.Y, hz = x.Z - pv.Z;
                        float l = (float)Math.Sqrt(hx * hx + hy * hy + hz * hz);
                        if (length > 1e-6f && l > 1e-7f) { float s = length / l; x = new V3(pv.X + hx * s, pv.Y + hy * s, pv.Z + hz * s); }
                        if (!inside) break;
                        moved = true;
                    }
                    // Cleared onto the top of a leg, the hem still falls past it.
                    if (fall && firstTail && x.Finite)
                    {
                        V3 fallen = Fall(pv, x, length, Touch(Solver.Nodes[node].Position, node, n), centre, node, n);
                        if ((fallen - x).LengthSquared > 1e-10f) { x = fallen; moved = true; }
                    }
                    if (!moved || !x.Finite) continue;
                    Vector3 from = Convert.ToUnity(start - pv), to = Convert.ToUnity(x - pv);
                    if (from.sqrMagnitude > 1e-10f && to.sqrMagnitude > 1e-10f) { drawnWant[k] = Quaternion.FromToRotation(from, to); anyWant = true; }
                }
                if (!anyWant && !levelHasTurn[j]) continue;
                bool stillHasTurn = false;
                for (int k = 0; k < chains; k++)
                {
                    if (!Bones[k].Simulated || j >= drawn[k].Length) continue;
                    Quaternion world = drawnWant[k];
                    float best = Quaternion.Angle(world, Quaternion.identity);
                    int simulated = Bones[k].Transforms.Length;
                    Transform pivot = drawn[k][j - 1 < simulated - 1 ? j - 1 : simulated - 1];
                    // A neighbour's turn is taken to keep the panel whole - but at
                    // the hem, not one that would lift this chain's hem higher
                    // than its own answer: half of a neighbour turned up over a
                    // crossed thigh stood this hem up off the lap as a fin.
                    bool hem = fall && j >= simulated;
                    Vector3 tail = hem ? drawn[k][j].position - pivot.position : Vector3.zero;
                    float ownRise = hem ? (world * tail).y : 0f;
                    for (int side = -1; side <= 1; side += 2)
                    {
                        int m = k + side;
                        if (m < 0 || m >= chains) { if (!ringClosed) continue; m = (m + chains) % chains; }
                        Quaternion half = Quaternion.Slerp(Quaternion.identity, drawnWant[m], .5f);
                        float angle = Quaternion.Angle(half, Quaternion.identity);
                        if (hem && (half * tail).y > ownRise + 1e-4f) continue;
                        if (angle > best) { best = angle; world = half; }
                    }
                    // The turn is kept in the pivot's own frame and may change by a
                    // bounded angle a frame, so where the leg's "outside" flips
                    // (a thigh sliding right under a chain) the bone swings round
                    // instead of jumping a thigh's width in one frame.
                    Quaternion rot = pivot.rotation;
                    Quaternion target = Quaternion.Inverse(rot) * world * rot;
                    Quaternion turn = Quaternion.RotateTowards(drawnTurn[k][j], target, TurnRate * Mathf.Max(Time.deltaTime, 1f / 240f));
                    drawnTurn[k][j] = turn;
                    if (Quaternion.Angle(turn, Quaternion.identity) > .01f) { pivot.rotation = rot * turn; stillHasTurn = true; }
                    else if (Quaternion.Angle(turn, Quaternion.identity) > 1e-4f) stillHasTurn = true;
                }
                levelHasTurn[j] = stillHasTurn;
            }
        }
        // 1 where a node rests on a body capsule, falling to 0 at 30 mm away.
        float Touch(V3 p, int node, int n)
        {
            float best = HemTouchRange;
            bool useSurf = Solver.UseSurfaceExtra;
            float[] surfExtra = Solver.SurfaceExtra, deficit = Solver.Deficit;
            int surfLen = surfExtra.Length, defLen = deficit.Length;
            for (int ci = 0; ci < drawnCapCount; ci++)
            {
                ActiveCap ac = drawnCaps[ci];
                int slot = ac.Index * n + node;
                float ex = useSurf && slot < surfLen ? surfExtra[slot] : 0f;
                if (slot < defLen) ex -= deficit[slot];
                float r = ac.RadiusPlusMargin + ex;
                float maxR = r + best;
                if (maxR <= 0f) continue;
                if (p.X < ac.MinX - maxR || p.X > ac.MaxX + maxR
                    || p.Y < ac.MinY - maxR || p.Y > ac.MaxY + maxR
                    || p.Z < ac.MinZ - maxR || p.Z > ac.MaxZ + maxR) continue;
                float qx = ac.Ax, qy = ac.Ay, qz = ac.Az;
                if (ac.DSq > 1e-12f)
                {
                    float u = ((p.X - ac.Ax) * ac.Dx + (p.Y - ac.Ay) * ac.Dy + (p.Z - ac.Az) * ac.Dz) / ac.DSq;
                    if (u > 1f) u = 1f;
                    if (u > 0f) { qx += ac.Dx * u; qy += ac.Dy * u; qz += ac.Dz * u; }
                }
                float rx = p.X - qx, ry = p.Y - qy, rz = p.Z - qz;
                float dSq = rx * rx + ry * ry + rz * rz;
                if (dSq >= maxR * maxR) continue;
                float gap = (float)Math.Sqrt(dSq) - r;
                if (gap < best) best = gap;
            }
            return best >= HemTouchRange ? 0f : (best <= 0f ? 1f : 1f - best / HemTouchRange);
        }
        // The hem point x, hanging `length` from pv, turned toward gravity until
        // it points HemDroop below level - by `touch` of the way - and no further
        // than where it first meets a body capsule. A hem already inside one is
        // left for the contacts.
        V3 Fall(V3 pv, V3 x, float length, float touch, V3 centre, int node, int n)
        {
            if (Inside(x, node, n)) return x;
            V3 full = Fall(pv, x, length, touch, centre);
            if ((full - x).LengthSquared < 1e-10f || !Inside(full, node, n)) return full;
            float lo = 0f, hi = 1f;
            for (int i = 0; i < 6; i++)
            {
                float mid = (lo + hi) * .5f;
                if (Inside(Fall(pv, x, length, touch * mid, centre), node, n)) hi = mid; else lo = mid;
            }
            return Fall(pv, x, length, touch * lo, centre);
        }
        bool Inside(V3 p, int node, int n)
        {
            for (int c = 0; c < Solver.Colliders.Length; c++)
            {
                Capsule cap = Solver.Colliders[c];
                if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                float r = cap.Radius + Solver.Margin + Solver.Extra(c, node);
                if ((p - Geometry.OnSegment(p, cap.A, cap.B)).LengthSquared < r * r) return true;
            }
            return false;
        }
        static V3 Fall(V3 pv, V3 x, float length, float touch, V3 centre)
        { return Drape.Fall(pv, x, length, touch, centre, new V3(0, -1, 0), HemDroop); }
        const float HemTouchRange = .03f, HemDroop = 10f;
        Quaternion[] drawnWant = new Quaternion[0];
        bool[] levelHasTurn = new bool[0];
        readonly bool ringClosed;
        Transform[][] drawn;
        int[][] drawnNode;
        Quaternion[][] drawnTurn;
        // Degrees a second a drawn bone's turn may change.
        const float TurnRate = 360f;
        bool ReferenceJumped()
        {
            if(lastReference==null || lastReference.Length!=Solver.Nodes.Length)
            {lastReference=new V3[Solver.Nodes.Length];hasLastReference=false;}
            bool jumped=false;float limit=referenceJump*referenceJump;
            for(int i=0;i<Solver.Nodes.Length;i++)
            {
                V3 reference=Solver.Nodes[i].Reference;
                if(hasLastReference && reference.Finite && lastReference[i].Finite
                   && (reference-lastReference[i]).LengthSquared>limit)jumped=true;
                lastReference[i]=reference;
            }
            bool first=!hasLastReference;hasLastReference=true;
            // The first frame has nothing to compare against, and the particles have
            // only just been read from the rig, so there is nothing to recover from.
            return jumped && !first;
        }
        public void Release()
        {
            if (nativeGarment != IntPtr.Zero) { NativeAccel.GarmentDestroy(nativeGarment); nativeGarment = IntPtr.Zero; }
            if(surface!=null)surface.Dispose();
            foreach (BoneAdapter b in Bones)
                try { if (b.Component != null && b.Valid) b.Accessor.Reset(b.Component); }
                catch (Exception e) { Plugin.Log.LogDebug("A removed skirt rig could not reset: " + e.Message); }
        }
    }
}
