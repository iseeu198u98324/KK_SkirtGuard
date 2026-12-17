using System;
using System.Collections.Generic;
using UnityEngine;
using SkirtGuard.Core;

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
                DynamicBone db = bone.Component as DynamicBone; DynamicBone_Ver01 db1 = bone.Component as DynamicBone_Ver01;
                List<DynamicBoneCollider> list = db != null ? db.m_Colliders : db1 != null ? db1.m_Colliders : null;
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
            for(int i=0;i<selectedSides.Length;i++){Solver.Sides[i]=sideCandidates[selectedSides[i]];localSides[i]=localCandidates[selectedSides[i]];}
            surface=new SkinnedSurface(cc,bones,Solver);
            lastPosition = characterRoot.position; lastRotation = characterRoot.rotation; lastScale = characterRoot.lossyScale;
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
        public void Step(float margin, float strength)
        {
            ApplyTuning();
            bool teleported = (characterRoot.position - lastPosition).sqrMagnitude > 0.25f || Quaternion.Angle(characterRoot.rotation, lastRotation) > 75 || (characterRoot.lossyScale - lastScale).sqrMagnitude > 0.0025f;
            bool reset = forceReset || teleported;
            lastPosition = characterRoot.position; lastRotation = characterRoot.rotation; lastScale = characterRoot.lossyScale;
            bool active = false;
            foreach (BoneAdapter b in Bones) active |= b.Prepare();
            if (!active)
            {
                foreach (BoneAdapter b in Bones) b.Read(Solver.Nodes);
                for (int i = 0; i < Colliders.Count; i++) Solver.Colliders[i] = Colliders[i].Sample(true);
                return;
            }
            int steps = Substeps(Time.deltaTime);
            if (reset && steps == 0) steps = 1;
            if (steps == 0)
            {
                foreach (BoneAdapter b in Bones) if (b.Simulated) { b.Carry(); b.Accessor.Apply(b.Component); }
                ClearDrawn();
                return;
            }
            if (heldNodes.Length != Solver.Nodes.Length) heldNodes = new bool[Solver.Nodes.Length];
            // The body does not move between the steps of one frame, so the
            // draped rest pose is laid once and serves all of them.
            long timer = System.Diagnostics.Stopwatch.GetTimestamp();
            draped = Tuning.Active.Drape && Coordinator.UsePort && LayRest(margin);
            double lay = Ms(timer), port = 0, solve = 0;
            if (!draped) { for (int i = 0; i < Solver.Deficit.Length; i++) Solver.Deficit[i] = 0; Solver.Outward = new V3[0]; }
            Solver.UseOutward = Tuning.Active.OneSide;
            for (int step = 0; step < steps; step++)
            {
                timer = System.Diagnostics.Stopwatch.GetTimestamp();
                foreach (BoneAdapter b in Bones) b.Substep(heldNodes, draped ? restPose : null, draped ? drapedPose : null);
                port += Ms(timer); timer = System.Diagnostics.Stopwatch.GetTimestamp();
                SolveOnce(margin, strength, reset && step == 0);
                solve += Ms(timer);
            }
            LayMs += (lay - LayMs) * .05; PortMs += (port - PortMs) * .05; SolveMs += (solve - SolveMs) * .05;
        }
        // The rig's rest pose for every node, and that pose laid over the body
        // (Core.Drape). False when there is nothing to lay it on.
        bool LayRest(float margin)
        {
            int n = Solver.Nodes.Length;
            if (n == 0 || Colliders.Count == 0) return false;
            if (restPose.Length != n) { restPose = new V3[n]; drapedPose = new V3[n]; nodeRadius = new float[n]; }
            if (drapeCaps.Length != Colliders.Count) drapeCaps = new Capsule[Colliders.Count];
            foreach (BoneAdapter b in Bones) for (int i = 0; i < b.Particles.Length; i++) restPose[b.Offset + i] = Convert.ToV(b.Reference(i));
            Capsule[] obstacles = null;
            if (Tuning.Active.Hang)
            {
                if (hungPose.Length != n) hungPose = new V3[n];
                Drape.Hang(restPose, Solver.Parents, new V3(0, -1, 0), hungPose);
                System.Array.Copy(hungPose, restPose, n);
                if (torsoCaps.Length != torso.Count) torsoCaps = new Capsule[torso.Count];
                for (int c = 0; c < torso.Count; c++) torsoCaps[c] = torso[c].Current();
                obstacles = torsoCaps;
            }
            for (int c = 0; c < Colliders.Count; c++) drapeCaps[c] = Colliders[c].Current();
            // The same clearance a contact asks for, so the spring's target and
            // the contact's target are one place and neither has to win.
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
            for (int i = 0; i < Solver.Links.Length; i++)
            {
                Link link = Solver.Links[i]; link.Length = (Solver.Nodes[link.A].Reference - Solver.Nodes[link.B].Reference).Length*(link.Bending?link.Rest:1); Solver.Links[i] = link;
            }
            for (int i = 0; i < Solver.Sides.Length; i++)
            {
                Side side = Solver.Sides[i]; Transform frame = Colliders[side.Collider].Frame;
                if (frame != null) side.Normal = Convert.ToV(frame.TransformDirection(localSides[i]).normalized);
                Solver.Sides[i] = side;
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
            for (int k = 0; k < chains; k++) levels = Mathf.Max(levels, drawn[k].Length);
            if (drawnWant.Length != chains) drawnWant = new Quaternion[chains];
            bool rigid = Tuning.Active.RigidFinish, fall = Tuning.Active.HemFall;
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
                    Transform pivot = chain[Mathf.Min(j - 1, simulated - 1)], child = chain[j];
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
                            if (f.sqrMagnitude > 1e-10f && t.sqrMagnitude > 1e-10f) drawnWant[k] = Quaternion.FromToRotation(f, t);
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
                        for (int c = 0; c < Solver.Colliders.Length; c++)
                        {
                            Capsule cap = Solver.Colliders[c];
                            if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                            float r = cap.Radius + Solver.Margin + Solver.Extra(c, node);
                            if (r <= 0) continue;
                            V3 axis = Geometry.OnSegment(x, cap.A, cap.B), radial = x - axis;
                            if (radial.LengthSquared >= r * r) continue;
                            int slot = c * n + node;
                            V3 side = Solver.UseOutward && slot < Solver.Outward.Length ? Solver.Outward[slot] : new V3();
                            V3 normal = side.LengthSquared > 0f ? Drape.Mirror(radial, side) : Drape.OutsideNormal(pv, cap.A, cap.B, radial);
                            // Deep inside, the radial is a few millimetres long and
                            // swings with every small move; there the side decides.
                            if (side.LengthSquared > 0f) { float w = Mathf.Clamp01(radial.Length / r); normal = (normal * w + side * (1f - w)).Unit(side); }
                            x = axis + normal * r;
                            inside = true;
                        }
                        V3 hang = x - pv; float l = hang.Length;
                        if (length > 1e-6f && l > 1e-7f) x = pv + hang * (length / l);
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
                    if (from.sqrMagnitude > 1e-10f && to.sqrMagnitude > 1e-10f) drawnWant[k] = Quaternion.FromToRotation(from, to);
                }
                for (int k = 0; k < chains; k++)
                {
                    if (!Bones[k].Simulated || j >= drawn[k].Length) continue;
                    Quaternion world = drawnWant[k];
                    float best = Quaternion.Angle(world, Quaternion.identity);
                    int simulated = Bones[k].Transforms.Length;
                    Transform pivot = drawn[k][Mathf.Min(j - 1, simulated - 1)];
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
                    Quaternion target = Quaternion.Inverse(pivot.rotation) * world * pivot.rotation;
                    Quaternion turn = Quaternion.RotateTowards(drawnTurn[k][j], target, TurnRate * Mathf.Max(Time.deltaTime, 1f / 240f));
                    drawnTurn[k][j] = turn;
                    if (Quaternion.Angle(turn, Quaternion.identity) > .01f) pivot.rotation = pivot.rotation * turn;
                }
            }
        }
        // 1 where a node rests on a body capsule, falling to 0 at 30 mm away.
        float Touch(V3 p, int node, int n)
        {
            float best = 1e9f;
            for (int c = 0; c < Solver.Colliders.Length; c++)
            {
                Capsule cap = Solver.Colliders[c];
                if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                float gap = (p - Geometry.OnSegment(p, cap.A, cap.B)).Length - cap.Radius - Solver.Margin - Solver.Extra(c, node);
                if (gap < best) best = gap;
            }
            return Mathf.Clamp01(1f - best / HemTouchRange);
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
            if(surface!=null)surface.Dispose();
            foreach (BoneAdapter b in Bones)
                try { if (b.Component != null && b.Valid) b.Accessor.Reset(b.Component); }
                catch (Exception e) { Plugin.Log.LogDebug("A removed skirt rig could not reset: " + e.Message); }
        }
    }
}
