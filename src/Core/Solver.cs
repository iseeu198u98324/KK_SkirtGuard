namespace SkirtGuard.Core
{
    public struct Node
    {
        public V3 Position, Previous, Reference;
        public float InverseMass, Radius;
    }
    public struct Capsule
    {
        public V3 A, B, OldA, OldB;
        public float Radius;
        public bool SurfaceOnly;
    }
    public struct Link
    {
        public int A, B;
        public float Length, Strength;
        // A bending tie is a strut: it only pushes, so it resists folding.
        public bool Bending;
        // A seam only pulls, so it resists tearing but never resists folding.
        // Cloth behaves this way, and a two-sided seam does not: held rigid in
        // both directions the ring cannot collapse when the body bends, and the
        // panels fan out into flat wings instead of draping.
        public bool TensionOnly;
        // Fraction of the reference separation a bending tie holds open.
        public float Rest;
    }
    public struct Panel { public int A, B, C; }
    // One node of the hem and the two that sit beside it around the ring.
    public struct Hem { public int Node, Left, Right; }
    public struct Side { public int Node, Collider; public V3 Normal; }
    public struct SurfaceContact { public int A,B,C,Collider; public V3 Weights,Offset; }
    public sealed class Solver
    {
        public Node[] Nodes = new Node[0];
        // Chain parent of each node, or -1. A contact pushes a node out on the
        // side of the body its parent is on.
        public int[] Parents = new int[0];
        public Capsule[] Colliders = new Capsule[0];
        public Link[] Links = new Link[0];
        public Panel[] Panels = new Panel[0];
        public Side[] Sides = new Side[0];
        public SurfaceContact[] SurfaceContacts = new SurfaceContact[0];
        public Hem[] HemRing = new Hem[0];
        // Extra clearance a node needs from each capsule so the rendered cloth
        // around it clears the body: index [collider*Nodes.Length+node]. The
        // rendered-surface sample measures it; every contact pass honours it.
        // Bone contacts and mesh contacts used to be two solvers whose targets
        // could not both hold on a thigh, and the skirt sat between their two
        // answers on alternate frames. Now there is one contact solver.
        public float[] SurfaceExtra = new float[0];
        // A bone is asked for at most this much clearance on behalf of its
        // cloth. A pleat can hang 50 mm below its bone; asking the bone to sit
        // 50 mm off the thigh is a demand the links and the rest pose cannot
        // meet, and an unmeetable demand oscillates. Deeper cloth than this is
        // accepted rather than fought.
        public float MaxSurfaceExtra = .025f;
        // Measured clearance is blended in over samples, not rewritten: a
        // requirement that jumps at the sample rate reads as a pop.
        public float SurfaceExtraBlend = .35f;
        // How far each node may stay inside each capsule, same layout as
        // SurfaceExtra: the depth at which the draped rest pose (Core.Drape)
        // itself had to leave it, because no position at its rest length from
        // its parent is outside. A contact asked for more fights the chain's
        // own length every step. Zero everywhere the garment can clear.
        public float[] Deficit = new float[0];
        public float Extra(int collider, int node)
        {
            int i = collider * Nodes.Length + node;
            float extra = UseSurfaceExtra && i < SurfaceExtra.Length ? SurfaceExtra[i] : 0f;
            return i < Deficit.Length ? extra - Deficit[i] : extra;
        }
        // How far the hem is pulled back towards its neighbours each frame. A fast
        // limb sweeping past drives one hem node much further out than the two
        // beside it, and the edge reads as a spike rather than a flare. Straighten
        // it a little, then push anything that move put inside the body back out.
        public float HemSmoothing;
        // Nodes a contact held on the previous step (set by the garment). Hem
        // smoothing leaves them alone: a hem node lying against the body is
        // where the body put it, not a spike, and smoothing it toward its
        // neighbours only set up a fight with the contact that put it there.
        public bool[] HeldLastStep = new bool[0];
        public int SurfaceCount;
        public float Margin = 0.003f;
        public int Iterations = 4;
        public int SurfaceIterations = 1;
        public int Substeps = 4;
        public float MaxSweepCorrection = .025f;
        public float MaxSurfaceCorrection;
        public float MaxContactCorrection;
        public float Strength = 1;
        public int Contacts;
        public int Recoveries;
        public int FullCollisionPasses;
        public bool IncludePanelCollision=true;
        // Switches for the panel: each mechanism can be turned off to see what it does.
        public bool SettleEnabled=true, NodeCollision=true, ParentSideRule=true, UseSides=true, UseBending=true, UseSeams=true, UseSurfaceExtra=true;
        V3[] sweepStarts = new V3[0];
        V3[] surfaceStarts = new V3[0];
        V3[] surfaceCorrections = new V3[0];
        V3[] contactCorrections = new V3[0];
        // Diagnostics, off unless Trace: per node, how far each pass moved it in
        // the last solve. [node*6 + pass], pass 0 node, 1 edge, 2 panel, 3 side,
        // 4 sweep, 5 surface.
        public static bool Trace;
        public int SolveIndex;
        public float[] ByPass = new float[0];
        int pass;
        V3[] panelNormalSeen = new V3[0], nodeNormalSeen = new V3[0];
        int[] panelSeenAt = new int[0], nodeSeenAt = new int[0];
        void Seen(ref V3[] normals, ref int[] stamps, int key, int size, V3 normal, ref int flips)
        {
            if (normals.Length != size) { normals = new V3[size]; stamps = new int[size]; }
            if (key < 0 || key >= size) return;
            if (stamps[key] >= SolveIndex - 1 && stamps[key] > 0 && V3.Dot(normals[key], normal) < 0) flips++;
            normals[key] = normal; stamps[key] = SolveIndex;
        }
        // Whether a contact - body capsule, sweep or rendered surface - moved
        // this node during the last pass by more than the threshold.
        public bool Held(int i, float threshold)
        {
            return contactCorrections.Length == Nodes.Length && contactCorrections[i].Length > threshold;
        }
        void BeginContacts()
        {
            if(contactCorrections.Length!=Nodes.Length)contactCorrections=new V3[Nodes.Length];
            else for(int i=0;i<contactCorrections.Length;i++)contactCorrections[i]=new V3();
        }
        public void RefineSurface()
        {
            if(SurfaceCount==0)return;
            BeginContacts();
            if(surfaceStarts.Length!=Nodes.Length)surfaceStarts=new V3[Nodes.Length];
            for(int i=0;i<Nodes.Length;i++)surfaceStarts[i]=Nodes[i].Position;
            BeginSurface();
            ProjectSurface();
            // Surface projection can move a neighboring node into the body.
            Collide(1,true);
            Settle(surfaceStarts);
        }
        void BeginSurface()
        {
            if(surfaceCorrections.Length!=Nodes.Length)surfaceCorrections=new V3[Nodes.Length];
            else for(int i=0;i<surfaceCorrections.Length;i++)surfaceCorrections[i]=new V3();
        }
        // Push the rendered surface out of the body through the cached contacts.
        // Called inside the main iteration loop as well, so links, node
        // collision and surface contacts converge together within one frame;
        // run only after the loop, the surface pass and the node pass could
        // each undo the other on alternate frames and the skirt sat between
        // their two answers.
        void ProjectSurface()
        {
            if(SurfaceCount==0)return;
            pass=5;
            int iterations=System.Math.Max(1,System.Math.Min(3,SurfaceIterations));
            for(int iteration=0;iteration<iterations;iteration++)
            {
                for(int i=0;i<SurfaceCount;i++)
                {
                    SurfaceContact contact=SurfaceContacts[i];Capsule cap=Colliders[contact.Collider];
                    V3 weights=contact.Weights;
                    V3 point=Nodes[contact.A].Position*weights.X+Nodes[contact.B].Position*weights.Y+Nodes[contact.C].Position*weights.Z+contact.Offset;
                    V3 axis=Geometry.OnSegment(point,cap.A,cap.B);
                    V3 radial=point-axis;float distance=radial.Length;
                    float radius=cap.Radius+Margin;
                    if(distance>=radius)continue;
                    // Same side rule as the node and panel passes. With the surface
                    // pushing along the plain radial while the node pass pushed
                    // toward the parent's side, the two disagreed on one node and
                    // the skirt alternated between their answers every frame.
                    int lead=weights.X>=weights.Y&&weights.X>=weights.Z?contact.A:weights.Y>=weights.Z?contact.B:contact.C;
                    V3 normal=ContactNormal(contact.Collider,contact.A,contact.B,contact.C,weights,lead,cap.A,cap.B,radial);
                    DistributeSurface(contact.A,contact.B,contact.C,weights,axis+normal*radius-point);
                }
            }
        }
        public void Solve()
        {
            Contacts = 0;
            SolveIndex++;
            if(Trace){if(ByPass.Length!=Nodes.Length*6)ByPass=new float[Nodes.Length*6];else for(int k=0;k<ByPass.Length;k++)ByPass[k]=0;}
            FullCollisionPasses=0;
            BeginContacts();
            for (int n = 0; n < Nodes.Length; n++)
                if (!Nodes[n].Position.Finite || !Nodes[n].Previous.Finite) { Recover(); break; }
            int steps = 1;
            if(sweepStarts.Length!=Nodes.Length)sweepStarts=new V3[Nodes.Length];
            for(int i=0;i<Nodes.Length;i++)sweepStarts[i]=Nodes[i].Position;
            foreach (Capsule cap in Colliders)
                if (cap.Radius > 0 && !cap.SurfaceOnly)
                {
                    float travel = System.Math.Max((cap.A-cap.OldA).Length, (cap.B-cap.OldB).Length);
                    steps = System.Math.Max(steps, (int)System.Math.Ceiling(travel / System.Math.Max(cap.Radius * .5f, .001f)));
                }
            steps = System.Math.Max(1, System.Math.Min(System.Math.Min(4, Substeps), steps));
            int iterations = System.Math.Max(1, System.Math.Min(16, Iterations));
            int totalPasses = System.Math.Max(iterations, steps);
            int passesPerStep = totalPasses / steps;
            int extraPasses = totalPasses % steps;
            for (int step = 1; step <= steps; step++)
            {
                float previousT = (step - 1f) / steps, t = (float)step / steps;
                pass=4;
                for (int c = 0; c < Colliders.Length; c++) Sweep(c, previousT, t);
                int stepPasses = passesPerStep + (step <= extraPasses ? 1 : 0);
                for (int iteration = 0; iteration < stepPasses; iteration++)
                {
                    if ((iteration & 1) == 0)
                        for (int l = 0; l < Links.Length; l++) SolveLink(Links[l]);
                    else
                        for (int l = Links.Length - 1; l >= 0; l--) SolveLink(Links[l]);
                    Collide(t,false);
                }
            }
            // No length projection follows this pass: contacts have priority.
            Collide(1,IncludePanelCollision);
            if(SmoothHem())Collide(1,false);
            Settle(sweepStarts);
        }

        // Every projection above moves Position and Previous together, so the
        // velocity Dynamic Bone integrates next step is untouched. When the
        // correction is one the garment keeps needing - a resting contact, a
        // link native disagrees with - that velocity is native's own pull back
        // toward its rest, and re-integrating it every step turns a 5 mm
        // disagreement into a 17 mm hammer: native moves the node in, this
        // solver moves it out, and the stored momentum keeps both strokes at
        // full size for as long as the character stands there. A contact
        // already discards the part of the velocity that points into the body;
        // this discards, for every node, the part that points against the net
        // correction it just received. Motion across the constraint survives,
        // so a swinging hem still swings; motion the constraint has already
        // refused does not come back next frame as inertia.
        void Settle(V3[] starts)
        {
            if(!SettleEnabled || starts.Length!=Nodes.Length)return;
            for(int i=0;i<Nodes.Length;i++)
            {
                if(Nodes[i].InverseMass<=0)continue;
                V3 correction=Nodes[i].Position-starts[i];
                if(correction.LengthSquared<1e-14f)continue;
                V3 normal=correction.Unit(new V3());
                V3 velocity=Nodes[i].Position-Nodes[i].Previous;
                float against=V3.Dot(velocity,normal);
                if(against<0)Nodes[i].Previous+=normal*against;
            }
        }

        bool SmoothHem()
        {
            if(HemSmoothing<=0 || HemRing.Length==0)return false;
            bool moved=false;
            for(int i=0;i<HemRing.Length;i++)
            {
                Hem hem=HemRing[i];
                if(Nodes[hem.Node].InverseMass<=0)continue;
                if(HeldLastStep.Length==Nodes.Length && HeldLastStep[hem.Node])continue;
                if(contactCorrections.Length==Nodes.Length && contactCorrections[hem.Node].LengthSquared>1e-10f)continue;
                V3 position=Nodes[hem.Node].Position;
                V3 target=(Nodes[hem.Left].Position+Nodes[hem.Right].Position)*.5f;
                V3 delta=(target-position)*HemSmoothing;
                if(!delta.Finite)continue;
                Move(hem.Node,delta);moved=true;
            }
            return moved;
        }

        public void Recover()
        {
            Recoveries++;
            // Contacts were sampled from the shape being discarded.
            SurfaceCount=0;
            for (int i = 0; i < Nodes.Length; i++)
            {
                V3 rest = Nodes[i].Reference;
                if (!rest.Finite) rest = new V3();
                Nodes[i].Position = Nodes[i].Previous = rest;
            }
        }

        void Move(int i, V3 delta)
        {
            if (Nodes[i].InverseMass <= 0 || !delta.Finite) return;
            Nodes[i].Position += delta;
            // Preserve the incoming velocity instead of adding the projection.
            Nodes[i].Previous += delta;
        }
        void ContactMove(int i,V3 delta)
        {
            if(Nodes[i].InverseMass<=0 || !delta.Finite)return;
            // Every other correction path is bounded per frame. This one was not,
            // so a deep contact could fling one panel corner out on its own and the
            // hem read as a flap tearing off. A capped contact resolves over a few
            // frames instead of snapping.
            if(contactCorrections.Length==Nodes.Length)
            {
                V3 total=contactCorrections[i]+delta;
                if(MaxContactCorrection>0 && total.Length>MaxContactCorrection)total=total.Unit(new V3())*MaxContactCorrection;
                delta=total-contactCorrections[i];contactCorrections[i]=total;
                if(delta.Length<=0)return;
            }
            Move(i,delta);
            if(Trace){if(ByPass.Length!=Nodes.Length*6)ByPass=new float[Nodes.Length*6];ByPass[i*6+pass]+=delta.Length;}
            V3 normal=delta.Unit(new V3());
            V3 velocity=Nodes[i].Position-Nodes[i].Previous;
            float inward=V3.Dot(velocity,normal);
            if(inward<0) Nodes[i].Previous+=normal*inward;
        }
        void SweepMove(int i,V3 delta)
        {
            if(Nodes[i].InverseMass<=0 || !delta.Finite)return;
            V3 target=Nodes[i].Position+delta;
            V3 correction=target-sweepStarts[i];
            if(MaxSweepCorrection>0 && correction.Length>MaxSweepCorrection)
                target=sweepStarts[i]+correction.Unit(new V3())*MaxSweepCorrection;
            ContactMove(i,target-Nodes[i].Position);
        }

        void SolveLink(Link link)
        {
            if ((link.Bending && !UseBending) || (link.TensionOnly && !UseSeams)) return;
            V3 d = Nodes[link.B].Position - Nodes[link.A].Position;
            float length = d.Length, mass = Nodes[link.A].InverseMass + Nodes[link.B].InverseMass;
            if (length < 1e-7f || mass <= 0) return;
            if(link.Bending && length>=link.Length)return;
            if(link.TensionOnly && length<=link.Length)return;
            V3 change = d * ((length - link.Length) / length * link.Strength * Strength / mass);
            Move(link.A, change * Nodes[link.A].InverseMass);
            Move(link.B, -change * Nodes[link.B].InverseMass);
        }

        void Sweep(int colliderIndex, float oldT, float t)
        {
            Capsule c = Colliders[colliderIndex];
            if (c.Radius <= 0 || c.SurfaceOnly) return;
            V3 a0 = V3.Lerp(c.OldA, c.A, oldT), b0 = V3.Lerp(c.OldB, c.B, oldT);
            V3 a1 = V3.Lerp(c.OldA, c.A, t), b1 = V3.Lerp(c.OldB, c.B, t);
            float travel=System.Math.Max((a1-a0).Length,(b1-b0).Length);
            if(travel<System.Math.Min(c.Radius*.2f,.01f))return;
            foreach (Link link in Links) if(!link.Bending) SweepSurface(a0,b0,a1,b1,c.Radius,link.A,link.B,-1);
            foreach (Panel panel in Panels) SweepSurface(a0,b0,a1,b1,c.Radius,panel.A,panel.B,panel.C);
            for (int i = 0; i < Nodes.Length; i++)
            {
                if (Nodes[i].InverseMass <= 0) continue;
                V3 point = Nodes[i].Position;
                float radius = c.Radius + Nodes[i].Radius + Margin + Extra(colliderIndex, i);
                if (!SweepNear(a0,b0,a1,b1,radius,point,point,point)) continue;
                V3 q0 = Geometry.OnSegment(point, a0, b0), q1 = Geometry.OnSegment(point, a1, b1);
                V3 normal = (point - q0).Unit((q1 - q0).Unit(new V3(0, 0, 1)));
                V3 closest = Geometry.OnSegment(point, q0, q1);
                if ((point - closest).LengthSquared > radius * radius || V3.Dot(q1 - q0, normal) <= 0) continue;
                if ((point - q0).Length < radius - 0.001f) continue;
                V3 target = q1 + normal * radius;
                SweepMove(i, target - point); Contacts++;
            }
        }

        void SweepSurface(V3 a0, V3 b0, V3 a1, V3 b1, float radius, int i, int j, int k)
        {
            float speed = System.Math.Max((a1-a0).Length,(b1-b0).Length);
            if (speed < 1e-7f) return;
            radius += Margin + System.Math.Max(Nodes[i].Radius, System.Math.Max(Nodes[j].Radius,k>=0?Nodes[k].Radius:0));
            V3 third=k>=0?Nodes[k].Position:Nodes[j].Position;
            if(!SweepNear(a0,b0,a1,b1,radius,Nodes[i].Position,Nodes[j].Position,third))return;
            float t=0;
            for (int attempt=0;attempt<24;attempt++)
            {
                V3 a=V3.Lerp(a0,a1,t), b=V3.Lerp(b0,b1,t), point,axis,weights;
                if(k>=0) Geometry.SegmentTriangle(a,b,Nodes[i].Position,Nodes[j].Position,Nodes[k].Position,out point,out axis,out weights);
                else
                {
                    float u,v; Geometry.Segments(Nodes[i].Position,Nodes[j].Position,a,b,out u,out v,out point,out axis);
                    weights=new V3(1-u,u,0);
                }
                float distance=(point-axis).Length;
                // Resting contacts are handled by the discrete pass.
                if(t==0 && distance<radius) return;
                if(distance <= radius+0.00001f)
                {
                    float axisT; Geometry.OnSegment(axis,a,b,out axisT);
                    V3 end=V3.Lerp(a1,b1,axisT);
                    V3 motion=end-axis;
                    V3 normal=(point-axis).Unit(motion.Unit(new V3(0,0,1)));
                    if(V3.Dot(motion,normal)>0) DistributeSweep(i,j,k,weights,normal*System.Math.Max(0,V3.Dot(end-point,normal)+radius));
                    return;
                }
                if(attempt==23)
                {
                    // An unfinished conservative search must not report a clear path.
                    V3 normal=(point-axis).Unit(new V3(0,0,1));
                    float push=System.Math.Max(V3.Dot(a1-point,normal),V3.Dot(b1-point,normal))+radius;
                    if(push>0)DistributeSweep(i,j,k,weights,normal*push);
                    return;
                }
                t += System.Math.Max((distance-radius)*.9f/speed,0.000001f);
                if(t>1) return;
            }
        }

        V3 Fallback(V3 reference, V3 a, V3 b)
        {
            V3 d = reference - Geometry.OnSegment(reference, a, b);
            return d.Unit(new V3(0, 0, 1));
        }

        // Which way out of a capsule a node should go. Straight out along its
        // own radial is right for a node that has just brushed the surface, and
        // wrong for a chain lying across a thigh: on a seated character the rest
        // pose runs straight through the leg, so nodes below the thigh's axis
        // were pushed down and under it while the nodes above went up, the chain
        // was torn across the leg, and the links fought the contacts every step.
        // Cloth wraps over the side its parent is on. So when a node's own
        // radial points away from its parent's side, take the parent's radial
        // instead, and the whole chain drapes over the same face of the body.
        // The side of each capsule each node belongs on, [capsule*nodes + node],
        // a unit vector square to the capsule's axis, or zero where unknown. Set
        // once a frame from the draped rest pose (Core.Drape), so it is the
        // skeleton's answer and not the particles'. Every contact pass reads the
        // same one: the node pass, the edge pass and the panel pass each used to
        // pick "out" from a different neighbour's parent, and on a thigh those
        // were different faces - one bone was shoved about 100 mm back and
        // forth inside a single solve, and the frame showed whichever pass ran
        // last.
        public V3[] Outward = new V3[0];
        public bool UseOutward = true;
        V3 OutwardOf(int c, int a, int b, int k, V3 w)
        {
            if (!UseOutward) return new V3();
            int n = Nodes.Length, size = Outward.Length;
            V3 s = new V3();
            if (c * n + a < size) s += Outward[c * n + a] * w.X;
            if (b >= 0 && c * n + b < size) s += Outward[c * n + b] * w.Y;
            if (k >= 0 && c * n + k < size) s += Outward[c * n + k] * w.Z;
            return s;
        }
        V3 ContactNormal(int c, int a, int b, int k, V3 w, int lead, V3 p0, V3 p1, V3 radial)
        {
            V3 side = OutwardOf(c, a, b, k, w);
            if (side.LengthSquared > 1e-6f) return Drape.Mirror(radial, side.Unit(new V3()));
            return ContactNormal(lead, p0, p1, radial);
        }
        V3 ContactNormal(int n, V3 a, V3 b, V3 radial)
        {
            int parent = ParentSideRule && Parents.Length == Nodes.Length ? Parents[n] : -1;
            if (parent >= 0)
            {
                V3 pp = Nodes[parent].Position;
                V3 side = pp - Geometry.OnSegment(pp, a, b);
                V3 axis = b - a;
                if (axis.LengthSquared > 1e-12f) { axis = axis.Unit(new V3()); side -= axis * V3.Dot(side, axis); }
                if (side.LengthSquared > 1e-10f && (radial.LengthSquared < 1e-10f || V3.Dot(radial, side) < 0))
                    return side.Unit(new V3(0, 0, 1));
            }
            return radial.Unit(Fallback(Nodes[n].Reference, a, b));
        }

        void Collide(float t,bool includeSurfaces)
        {
            if(includeSurfaces)FullCollisionPasses++;
            for (int c = 0; c < Colliders.Length; c++)
            {
                Capsule cap = Colliders[c];
                if (cap.Radius <= 0 || cap.SurfaceOnly) continue;
                V3 a = V3.Lerp(cap.OldA, cap.A, t), b = V3.Lerp(cap.OldB, cap.B, t);
                if(includeSurfaces)
                {
                    pass=1;
                    for (int l = 0; l < Links.Length; l++)
                    {
                        Link link = Links[l];
                        if(link.Bending)continue;
                        float bound=cap.Radius+Margin+System.Math.Max(Nodes[link.A].Radius+Extra(c,link.A),Nodes[link.B].Radius+Extra(c,link.B));
                        if(!Near(a,b,bound,Nodes[link.A].Position,Nodes[link.B].Position,Nodes[link.B].Position))continue;
                        float u, v; V3 point, axis;
                        Geometry.Segments(Nodes[link.A].Position, Nodes[link.B].Position, a, b, out u, out v, out point, out axis);
                        float r = cap.Radius + Margin + (Nodes[link.A].Radius + Extra(c, link.A)) * (1 - u) + (Nodes[link.B].Radius + Extra(c, link.B)) * u;
                        V3 d = point - axis; float length = d.Length;
                        if (length >= r) continue;
                        V3 normal = ContactNormal(c, link.A, link.B, -1, new V3(1 - u, u, 0), link.B, a, b, d);
                        Distribute(link.A, link.B, -1, new V3(1 - u, u, 0), axis + normal * r - point);
                    }
                    pass=2;
                    for (int p = 0; p < Panels.Length; p++)
                    {
                        Panel face = Panels[p]; V3 point, axis, bary;
                        float bound=cap.Radius+Margin+System.Math.Max(Nodes[face.A].Radius+Extra(c,face.A),System.Math.Max(Nodes[face.B].Radius+Extra(c,face.B),Nodes[face.C].Radius+Extra(c,face.C)));
                        if(!Near(a,b,bound,Nodes[face.A].Position,Nodes[face.B].Position,Nodes[face.C].Position))continue;
                        Geometry.SegmentTriangle(a, b, Nodes[face.A].Position, Nodes[face.B].Position, Nodes[face.C].Position, out point, out axis, out bary);
                        float radius = cap.Radius + Margin + (Nodes[face.A].Radius + Extra(c, face.A)) * bary.X + (Nodes[face.B].Radius + Extra(c, face.B)) * bary.Y + (Nodes[face.C].Radius + Extra(c, face.C)) * bary.Z;
                        V3 d = point - axis; float length = d.Length;
                        if (length >= radius) continue;
                        V3 normal = ContactNormal(c, face.A, face.B, face.C, bary, face.B, a, b, d);
                        Distribute(face.A, face.B, face.C, bary, axis + normal * radius - point);
                    }
                }
                pass=0;
                for (int n = 0; NodeCollision && n < Nodes.Length; n++)
                {
                    if (Nodes[n].InverseMass <= 0) continue;
                    float radius = cap.Radius + Margin + Nodes[n].Radius + Extra(c, n);
                    V3 point = Nodes[n].Position;
                    if(!Near(a,b,radius,point,point,point))continue;
                    V3 axis = Geometry.OnSegment(point, a, b);
                    V3 delta = point - axis; float distance = delta.Length;
                    if (distance < radius)
                    {
                        V3 normal = ContactNormal(c, n, -1, -1, new V3(1, 0, 0), n, a, b, delta);
                        ContactMove(n, axis + normal * radius - point); Contacts++;
                    }
                }
            }
            pass=3;
            for (int i = 0; UseSides && i < Sides.Length; i++)
            {
                Side side = Sides[i];
                if (side.Collider < 0 || side.Collider >= Colliders.Length || Nodes[side.Node].InverseMass <= 0) continue;
                Capsule c = Colliders[side.Collider]; V3 point = Nodes[side.Node].Position;
                if (c.Radius <= 0 || c.SurfaceOnly) continue;
                V3 axis = Geometry.OnSegment(point, V3.Lerp(c.OldA, c.A, t), V3.Lerp(c.OldB, c.B, t));
                V3 radial = point - axis;
                float radius = c.Radius + Nodes[side.Node].Radius + Margin;
                int slot = side.Collider * Nodes.Length + side.Node;
                if (slot < Deficit.Length) radius -= Deficit[slot];
                float along = V3.Dot(radial, side.Normal);
                // A retained side is a contact constraint, not an infinite plane.
                // Sweeps handle crossings. Separated cloth must remain free to move.
                if (radial.LengthSquared <= (radius+.0001f)*(radius+.0001f) && along < 0)
                {
                    V3 tangent=radial-side.Normal*along;
                    float height=(float)System.Math.Sqrt(System.Math.Max(0,radius*radius-tangent.LengthSquared));
                    ContactMove(side.Node, side.Normal * (height-along)); Contacts++;
                }
            }
        }

        void Distribute(int a, int b, int c, V3 weights, V3 delta)
        {
            float wa = Nodes[a].InverseMass, wb = Nodes[b].InverseMass, wc = c >= 0 ? Nodes[c].InverseMass : 0;
            float den = wa * weights.X * weights.X + wb * weights.Y * weights.Y + wc * weights.Z * weights.Z;
            if (den < 1e-9f) return;
            // Near a fixed waist, tiny free weights cannot resolve the contact.
            // Limit their amplification instead of stretching a whole chain.
            den = System.Math.Max(den, 0.1f);
            ContactMove(a, delta * (wa * weights.X / den)); ContactMove(b, delta * (wb * weights.Y / den));
            if (c >= 0) ContactMove(c, delta * (wc * weights.Z / den));
            Contacts++;
        }

        void SurfaceMove(int i,V3 delta)
        {
            if(Nodes[i].InverseMass<=0 || !delta.Finite)return;
            V3 target=surfaceCorrections[i]+delta;
            if(MaxSurfaceCorrection>0 && target.Length>MaxSurfaceCorrection)
                target=target.Unit(new V3())*MaxSurfaceCorrection;
            V3 allowed=target-surfaceCorrections[i];surfaceCorrections[i]=target;ContactMove(i,allowed);
        }

        void DistributeSurface(int a,int b,int c,V3 weights,V3 delta)
        {
            float wa=Nodes[a].InverseMass,wb=Nodes[b].InverseMass,wc=c>=0?Nodes[c].InverseMass:0;
            float den=wa*weights.X*weights.X+wb*weights.Y*weights.Y+wc*weights.Z*weights.Z;
            if(den<1e-9f)return;
            den=System.Math.Max(den,.1f);
            SurfaceMove(a,delta*(wa*weights.X/den));SurfaceMove(b,delta*(wb*weights.Y/den));
            if(c>=0)SurfaceMove(c,delta*(wc*weights.Z/den));
            Contacts++;
        }

        void DistributeSweep(int a,int b,int c,V3 weights,V3 delta)
        {
            float wa=Nodes[a].InverseMass,wb=Nodes[b].InverseMass,wc=c>=0?Nodes[c].InverseMass:0;
            float den=wa*weights.X*weights.X+wb*weights.Y*weights.Y+wc*weights.Z*weights.Z;
            if(den<1e-9f)return;
            den=System.Math.Max(den,.1f);
            SweepMove(a,delta*(wa*weights.X/den));SweepMove(b,delta*(wb*weights.Y/den));
            if(c>=0)SweepMove(c,delta*(wc*weights.Z/den));
            Contacts++;
        }

        static bool Near(V3 a,V3 b,float r,V3 x,V3 y,V3 z)
        {
            return System.Math.Max(System.Math.Max(x.X,y.X),z.X)>=System.Math.Min(a.X,b.X)-r && System.Math.Min(System.Math.Min(x.X,y.X),z.X)<=System.Math.Max(a.X,b.X)+r
                && System.Math.Max(System.Math.Max(x.Y,y.Y),z.Y)>=System.Math.Min(a.Y,b.Y)-r && System.Math.Min(System.Math.Min(x.Y,y.Y),z.Y)<=System.Math.Max(a.Y,b.Y)+r
                && System.Math.Max(System.Math.Max(x.Z,y.Z),z.Z)>=System.Math.Min(a.Z,b.Z)-r && System.Math.Min(System.Math.Min(x.Z,y.Z),z.Z)<=System.Math.Max(a.Z,b.Z)+r;
        }

        static bool SweepNear(V3 a0,V3 b0,V3 a1,V3 b1,float r,V3 x,V3 y,V3 z)
        {
            float minX=System.Math.Min(System.Math.Min(a0.X,b0.X),System.Math.Min(a1.X,b1.X))-r;
            float maxX=System.Math.Max(System.Math.Max(a0.X,b0.X),System.Math.Max(a1.X,b1.X))+r;
            float minY=System.Math.Min(System.Math.Min(a0.Y,b0.Y),System.Math.Min(a1.Y,b1.Y))-r;
            float maxY=System.Math.Max(System.Math.Max(a0.Y,b0.Y),System.Math.Max(a1.Y,b1.Y))+r;
            float minZ=System.Math.Min(System.Math.Min(a0.Z,b0.Z),System.Math.Min(a1.Z,b1.Z))-r;
            float maxZ=System.Math.Max(System.Math.Max(a0.Z,b0.Z),System.Math.Max(a1.Z,b1.Z))+r;
            return System.Math.Max(System.Math.Max(x.X,y.X),z.X)>=minX && System.Math.Min(System.Math.Min(x.X,y.X),z.X)<=maxX
                && System.Math.Max(System.Math.Max(x.Y,y.Y),z.Y)>=minY && System.Math.Min(System.Math.Min(x.Y,y.Y),z.Y)<=maxY
                && System.Math.Max(System.Math.Max(x.Z,y.Z),z.Z)>=minZ && System.Math.Min(System.Math.Min(x.Z,y.Z),z.Z)<=maxZ;
        }
    }
}
