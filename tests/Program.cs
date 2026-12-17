using System;
using System.Reflection;
using SkirtGuard.Core;

static class Program
{
    static int passed, failed;
    static readonly V3 Gravity = new V3(0, -1, 0);
    static void Check(bool ok, string message) { if (!ok) throw new Exception(message); }
    static void Run(string name, Action test)
    {
        try { test(); passed++; Console.WriteLine("PASS " + name); }
        catch (Exception e) { failed++; Console.WriteLine("FAIL " + name + ": " + e.Message); }
    }
    static Node Point(float x, float y, float z)
    {
        V3 p = new V3(x, y, z);
        return new Node { Position = p, Previous = p, Reference = p, InverseMass = 1 };
    }
    static Capsule Ball(V3 p, float r) { return new Capsule { A = p, B = p, OldA = p, OldB = p, Radius = r }; }
    static Solver Body(params Node[] nodes) { return new Solver { Nodes = nodes, Colliders = new[] { Ball(new V3(), 1) }, Margin = 0 }; }
    static int Main()
    {
        Run("Overlap at collider center gets a finite escape", delegate {
            Solver s = Body(Point(0, 0, 0)); s.Nodes[0].Reference = new V3(0, 0, 2); s.Solve();
            Check(s.Nodes[0].Position.Finite && s.Nodes[0].Position.Z >= 0.999f, "point remained inside");
        });
        Run("Collision correction does not add velocity", delegate {
            Solver s = Body(Point(0, 0, 0.3f)); s.Solve();
            Check(s.Nodes[0].Position.Z >= 0.999f, "point remained inside");
            Check((s.Nodes[0].Position - s.Nodes[0].Previous).Length < 0.0001f, "correction added velocity");
        });
        Run("A pinned waist does not move", delegate {
            Solver s = Body(Point(0, 0, 0)); s.Nodes[0].InverseMass = 0; s.Solve();
            Check(s.Nodes[0].Position.Length == 0, "pinned point moved");
        });
        Run("Contact removes inward motion and preserves sliding", delegate {
            Solver s=Body(Point(0,0,.9f)); s.Nodes[0].Previous=new V3(-.1f,0,1.1f);s.Solve();
            V3 velocity=s.Nodes[0].Position-s.Nodes[0].Previous;
            Check(System.Math.Abs(velocity.X-.1f)<.00001f && System.Math.Abs(velocity.Z)<.00001f,"bad contact velocity");
        });
        Run("Collision wins over an infeasible length constraint", delegate {
            Solver s = Body(Point(0, 0, 0), Point(0, 0, 0.2f)); s.Nodes[0].InverseMass = 0;
            s.Links = new[] { new Link { A = 0, B = 1, Length = 0.2f, Strength = 1 } }; s.Solve();
            Check(s.Nodes[1].Position.Z >= 0.999f, "length projection reintroduced penetration");
        });
        Run("Bone segment contact catches clear endpoints", delegate {
            Solver s = Body(Point(-2, 0, 0.2f), Point(2, 0, 0.2f));
            s.Links = new[] { new Link { A = 0, B = 1, Length = 4, Strength = 1 } }; s.Solve();
            Check((s.Nodes[0].Position.Z + s.Nodes[1].Position.Z) * 0.5f >= 0.999f, "segment still cuts through body");
        });
        Run("Panel interior contact catches clear edges", delegate {
            Solver s = Body(Point(-3, -2, 0.1f), Point(3, -2, 0.1f), Point(0, 4, 0.1f));
            s.Panels = new[] { new Panel { A = 0, B = 1, C = 2 } }; s.Solve();
            float z = (s.Nodes[0].Position.Z + s.Nodes[1].Position.Z + s.Nodes[2].Position.Z) / 3;
            Check(z >= 0.99f, "panel remained inside");
        });
        Run("Fast moving collider contact does not carry cloth across its whole path", delegate {
            Solver s = new Solver { Nodes = new[] { Point(0, 0, 0) }, Margin = 0 };
            s.Colliders = new[] { new Capsule { OldA = new V3(0, 0, -2), OldB = new V3(0, 0, -2), A = new V3(0, 0, 2), B = new V3(0, 0, 2), Radius = 0.5f } };
            s.Solve();
            Check(s.Contacts>0,"crossing contact was not detected");
            Check(System.Math.Abs(s.Nodes[0].Position.Z)<.051f,"crossing carried the cloth along the collider path");
            Check((s.Nodes[0].Position-new V3(0,0,2)).Length>=.499f,"cloth ended inside the collider");
        });
        Run("Collider motion subdivisions share one iteration budget", delegate {
            Solver s = new Solver { Nodes = new[] { Point(0, 0, 0), Point(0, 0, 1) }, Margin = 0, Iterations = 6, Substeps = 4 };
            s.Nodes[0].InverseMass = 0;
            s.Links = new[] { new Link { A = 0, B = 1, Length = .2f, Strength = 1 } };
            s.Colliders = new[] {
                Ball(new V3(), 1),
                new Capsule { OldA = new V3(10, 0, 0), OldB = new V3(10, 0, 0), A = new V3(14, 0, 0), B = new V3(14, 0, 0), Radius = .5f }
            };
            s.Solve();
            Check(s.Nodes[1].Position.Z >= .999f, "iteration budget lost body clearance");
            Check(s.Contacts <= 8, "substeps multiplied the full iteration budget: " + s.Contacts);
        });
        Run("Main solve performs one full segment and panel collision pass",delegate {
            Solver s=Body(Point(-3,-2,.1f),Point(3,-2,.1f),Point(0,4,.1f));
            s.Panels=new[]{new Panel{A=0,B=1,C=2}};s.Iterations=8;s.Solve();
            Check(s.FullCollisionPasses==1,"full cloth collision repeated with every relaxation pass: "+s.FullCollisionPasses);
        });
        Run("Cadence can defer cloth surfaces without deferring node collision",delegate {
            Solver s=Body(Point(0,0,.2f));s.IncludePanelCollision=false;s.Solve();
            Check(s.Nodes[0].Position.Z>=.999f,"cadence skipped node collision");
            Check(s.FullCollisionPasses==0,"cadence ran a full cloth surface pass");
        });
        Run("Default relaxation budgets remain bounded",delegate {
            Solver s=new Solver();
            Check(s.Iterations==4,"main solve uses an excessive default iteration budget");
            FieldInfo surface=typeof(Solver).GetField("SurfaceIterations",BindingFlags.Instance|BindingFlags.Public);
            Check(surface!=null,"surface iteration budget is unavailable");
            Check((int)surface.GetValue(s)==1,"surface refinement repeats the whole garment solve");
        });
        Run("Large garments receive a smaller fixed solve budget",delegate {
            Check(PerformanceBudget.Iterations(48)==4,"normal skirt lost its shape budget");
            Check(PerformanceBudget.Iterations(80)==3,"medium garment did not adapt");
            Check(PerformanceBudget.Iterations(132)==2,"large garment kept the expensive budget");
        });
        Run("Rendered surface cadence stays near thirty hertz",delegate {
            float elapsed=0;int samples=0;
            for(int i=0;i<120;i++)if(PerformanceBudget.SurfaceDue(ref elapsed,1f/120))samples++;
            Check(samples>=29 && samples<=31,"surface cadence was not time based: "+samples);
            elapsed=0;samples=0;
            for(int i=0;i<30;i++)if(PerformanceBudget.SurfaceDue(ref elapsed,1f/30))samples++;
            Check(samples==30,"thirty FPS skipped required surface checks");
        });
        Run("Wrong-side particle returns to its assigned side", delegate {
            Solver s = Body(Point(0, 0, -0.8f)); s.Sides = new[] { new Side { Node = 0, Collider = 0, Normal = new V3(0, 0, 1) } };
            s.Solve(); Check(s.Nodes[0].Position.Z >= 0.999f, "point escaped through the wrong side");
        });
        Run("A separated skirt point is not dragged across a leg plane",delegate {
            Solver s=Body(Point(0,0,-4));s.Sides=new[]{new Side{Node=0,Collider=0,Normal=new V3(0,0,1)}};
            s.Solve();Check(s.Nodes[0].Position.Z==-4,"clear cloth was dragged across the leg");
        });
        Run("Side contact follows the round surface without a flat shelf",delegate {
            Solver s=Body(Point(.8f,0,-.1f));s.Sides=new[]{new Side{Node=0,Collider=0,Normal=new V3(0,0,1)}};
            s.Solve();Check(s.Nodes[0].Position.Z>0 && s.Nodes[0].Position.Length<1.001f,"side recovery inflated the surface");
        });
        Run("Invalid motion recovers without retaining a NaN", delegate {
            Solver s = Body(Point(0, 0, 2)); s.Nodes[0].Position = new V3(float.NaN, 0, 0); s.Solve();
            Check(s.Nodes[0].Position.Finite && s.Nodes[0].Previous.Finite && s.Recoveries > 0, "invalid state survived");
        });
        Run("Manual recovery clears stale motion", delegate {
            Solver s = Body(Point(0, 0, 2)); s.Nodes[0].Position = new V3(0, 0, -4); s.Recover();
            Check(s.Nodes[0].Position.Z == 2 && s.Nodes[0].Previous.Z == 2, "recovery retained stale motion");
        });
        Run("A distant garment is not dragged by the body", delegate {
            Solver s = Body(Point(5, 0, 0)); s.Solve();
            Check(s.Nodes[0].Position.X == 5 && s.Nodes[0].Position.Y == 0, "noncontact position changed");
        });
        Run("Moving collider contact does not carry a panel across its whole path", delegate {
            Solver s = new Solver { Nodes = new[]{Point(-3,-2,0),Point(3,-2,0),Point(0,4,0)}, Margin=0 };
            s.Panels = new[]{new Panel{ A=0,B=1,C=2 }};
            s.Colliders = new[]{new Capsule{ OldA=new V3(0,0,-2.3f),OldB=new V3(0,0,-2.3f),A=new V3(0,0,1.7f),B=new V3(0,0,1.7f),Radius=.1f }};
            s.Solve();
            float z=(s.Nodes[0].Position.Z+s.Nodes[1].Position.Z+s.Nodes[2].Position.Z)/3;
            Check(s.Contacts>0,"panel crossing was missed");
            Check(System.Math.Abs(z)<.051f,"crossing carried the panel along the collider path");
            Check(System.Math.Abs(z-1.7f)>=.099f,"panel ended inside the collider");
        });
        Run("Contact near a pinned vertex has bounded displacement", delegate {
            Solver s=Body(Point(0,0,0),Point(20,0,0.1f),Point(0,20,0.1f)); s.Nodes[0].InverseMass=0;
            s.Panels=new[]{new Panel{A=0,B=1,C=2}};
            s.Colliders=new[]{Ball(new V3(.01f,.01f,.1f),.2f)};
            s.Solve();
            Check((s.Nodes[1].Position-s.Nodes[1].Reference).Length<1 && (s.Nodes[2].Position-s.Nodes[2].Reference).Length<1,"pinned contact caused explosive stretch");
        });
        Run("Shallow diagonal sweep remains conservative", delegate {
            Solver s=new Solver{Nodes=new[]{Point(-3,-2,0),Point(3,-2,0),Point(0,4,0)},Margin=0};
            s.Panels=new[]{new Panel{A=0,B=1,C=2}};
            s.Colliders=new[]{new Capsule{OldA=new V3(-2,0,-.23f),OldB=new V3(-2,0,-.23f),A=new V3(2,0,.17f),B=new V3(2,0,.17f),Radius=.01f}};
            s.Solve();Check(s.Contacts>0,"advancement silently missed contact");
        });
        Run("Swept bounds reject distant cloth without rejecting a crossing", delegate {
            MethodInfo near=typeof(Solver).GetMethod("SweepNear",BindingFlags.Static|BindingFlags.NonPublic);
            Check(near!=null,"sweep broad phase is unavailable");
            object[] far={new V3(-1,0,0),new V3(-1,0,0),new V3(1,0,0),new V3(1,0,0),.1f,new V3(5,5,5),new V3(6,5,5),new V3(5,6,5)};
            object[] crossing={new V3(-1,0,0),new V3(-1,0,0),new V3(1,0,0),new V3(1,0,0),.1f,new V3(0,-1,0),new V3(0,1,0),new V3(0,0,.05f)};
            Check(!(bool)near.Invoke(null,far),"distant surface entered narrow phase");
            Check((bool)near.Invoke(null,crossing),"crossing surface was rejected");
        });
        Run("Capsule bounds reject distant surface points conservatively",delegate {
            MethodInfo near=typeof(Geometry).GetMethod("NearCapsuleBounds",BindingFlags.Static|BindingFlags.Public);
            Check(near!=null,"point broad phase is unavailable");
            Capsule cap=new Capsule{A=new V3(0,-1,0),B=new V3(0,1,0),Radius=.5f};
            Check((bool)near.Invoke(null,new object[]{new V3(.55f,0,0),cap,.1f}),"near surface point was rejected");
            Check(!(bool)near.Invoke(null,new object[]{new V3(3,0,0),cap,.1f}),"distant surface point entered narrow phase");
        });
        Run("Bending limit opens a folded chain without tightening a straight chain",delegate {
            Solver s=new Solver{Nodes=new[]{Point(0,0,0),Point(.1f,0,0)},Links=new[]{new Link{A=0,B=1,Length=.5f,Strength=1,Bending=true}}};
            s.Nodes[0].InverseMass=0;s.Solve();Check(s.Nodes[1].Position.X>.49f,"fold remains");
            s.Nodes[1].Position=new V3(1,0,0);s.Solve();Check(s.Nodes[1].Position.X==1,"bend link pulled straight chain");
        });
        Run("Hem smoothing pulls a spike back without dragging its neighbours", delegate {
            Solver s=new Solver{
                Nodes=new[]{Point(-1,0,0),Point(0,0,1),Point(1,0,0)},
                HemRing=new[]{new Hem{Node=1,Left=0,Right=2}},HemSmoothing=.25f};
            s.Nodes[0].InverseMass=0;s.Nodes[2].InverseMass=0;
            s.Solve();
            Check(s.Nodes[1].Position.Z<.99f && s.Nodes[1].Position.Z>.5f,"the spike was not eased back");
            Check(s.Nodes[0].Position.X==-1 && s.Nodes[2].Position.X==1,"smoothing moved the neighbours");
        });
        Run("A seam resists tearing but lets the garment fold", delegate {
            Solver s=new Solver{Nodes=new[]{Point(0,0,0),Point(.5f,0,0)},
                Links=new[]{new Link{A=0,B=1,Length=.2f,Strength=1,TensionOnly=true}}};
            s.Nodes[0].InverseMass=0;s.Solve();
            Check(s.Nodes[1].Position.X<.25f,"a stretched seam did not pull the panels together");
            s.Nodes[1].Position=s.Nodes[1].Previous=new V3(.05f,0,0);s.Solve();
            Check(s.Nodes[1].Position.X<.06f,"a folded seam pushed the panels apart");
        });
        Run("Duplicate names with different transforms stay independent", delegate {
            int[] owners=Ownership.Resolve(new[]{new[]{1,2,3},new[]{4,5,6}},new[]{true,true});
            Check(owners[0]==0 && owners[1]==1,"separate rigs merged");
        });
        Run("Duplicate writers get one owner", delegate {
            int[] owners=Ownership.Resolve(new[]{new[]{1,2,3},new[]{1,2,3}},new[]{true,true});
            Check(owners[0]==0 && owners[1]==0,"duplicate writer survived");
        });
        Run("Partial overlap and exclusions remain outside ownership", delegate {
            int[] owners=Ownership.Resolve(new[]{new[]{1,2,3},new[]{1,2,3},new[]{3,4}},new[]{true,true,true});
            Check(owners[0]==-1 && owners[1]==-1 && owners[2]==-1,"partial shared rig enrolled");
            owners=Ownership.Resolve(new[]{new[]{1,2},new[]{1,2}},new[]{true,false});
            Check(owners[0]==-1 && owners[1]==-1,"excluded writer still conflicts");
        });
        Run("Official skirt and one-piece roots enroll in garment order",delegate {
            int order;Check(SkirtName.TryOrder("cf_j_sk_03_00",out order) && order==3,"standard skirt missed");
            Check(SkirtName.TryOrder("cf_d_sk_07_00",out order) && order==7,"official one-piece dress missed");
        });
        Run("Legacy name hints reject hair and malformed roots",delegate {
            int order;Check(!SkirtName.TryOrder("cf_d_hair_03_00",out order),"hair enrolled");
            Check(!SkirtName.TryOrder("custom_skirt",out order),"custom rig enrolled");
            Check(!SkirtName.TryOrder("cf_d_sk_bad_00",out order),"malformed order accepted");
        });
        Run("An existing capsule does not hide a gap in body coverage",delegate {
            V3[] surface={new V3(1.02f,0,0)};
            Check(Coverage.NeedsProxy(surface,new[]{Ball(new V3(),1)},.004f),"present but undersized collider accepted");
            Check(!Coverage.NeedsProxy(surface,new[]{Ball(new V3(),1.03f)},.004f),"fully covered body requested a duplicate proxy");
        });
        Run("Private proxy radius covers the outer surface samples",delegate {
            V3[] surface={new V3(.1f,0,0),new V3(.12f,.5f,0),new V3(float.NaN,0,0)};
            Check(Coverage.Radius(surface,new V3(0,0,0),new V3(0,1,0),.07f)>=.12f,"surface tail was discarded");
        });
        Run("A garment resting on the body settles instead of buzzing",delegate {
            // The loop Dynamic Bone runs around us: Verlet, then a pull toward the
            // animated rest pose, then our contact solve. The rest pose is INSIDE
            // the collider, so the pull and the push oppose each other every frame -
            // exactly a skirt lying against a thigh. It has to come to a stop.
            Solver s=Body(Point(0,0,1.4f));
            V3 rest=new V3(0,0,.9f);
            V3 position=new V3(0,0,1.4f),previous=new V3(0,0,1.4f);
            float low=float.MaxValue,high=float.MinValue;
            for(int frame=0;frame<400;frame++)
            {
                V3 velocity=position-previous;
                previous=position;
                position+=velocity*.85f;
                position+=(rest-position)*.1f;
                s.Nodes[0].Position=position;s.Nodes[0].Previous=previous;s.Nodes[0].Reference=rest;
                s.Solve();
                position=s.Nodes[0].Position;previous=s.Nodes[0].Previous;
                if(frame>=350){low=System.Math.Min(low,position.Z);high=System.Math.Max(high,position.Z);}
            }
            Check(high-low<.001f,"a resting contact never stopped moving: it swings "+(high-low));
        });
        Run("One contact cannot fling a single node across the garment",delegate {
            Solver s=Body(Point(0,0,.02f));
            s.MaxContactCorrection=.01f;s.Iterations=8;s.Solve();
            float moved=(s.Nodes[0].Position-new V3(0,0,.02f)).Length;
            Check(moved<=.0105f,"a bounded contact still moved a node the whole way in one solve");
            Check(moved>.001f,"the bound stopped the contact correcting at all");
        });
        Run("A joint neighbour does not set the radius for a whole limb",delegate {
            // A shaft of samples at 4cm plus a heel sitting 9cm off the axis at the
            // ankle end. The capsule must describe the shaft, not the heel.
            var surface=new System.Collections.Generic.List<V3>();
            for(int i=1;i<20;i++)surface.Add(new V3(.04f,i*.02f,0));
            surface.Add(new V3(.09f,.39f,0));
            float radius=Coverage.Radius(surface.ToArray(),new V3(0,0,0),new V3(0,.4f,0),.07f);
            Check(radius<.05f,"an outlier beside the joint inflated the limb capsule");
            Check(radius>=.04f,"the limb shaft is no longer covered");
        });
        Run("A local body gap does not inflate the whole thigh",delegate {
            V3 point=new V3(.117f,.2f,0);
            Capsule[] patches=Coverage.Patches(new[]{point},new[]{new Capsule{A=new V3(),B=new V3(0,.4f,0),Radius=.1f}},.002f);
            Check(patches.Length==1,"missing local patch");
            Capsule patch=patches[0];
            Check((point-patch.A).Length<=patch.Radius,"patch missed the body sample");
            Check((new V3(.11f,.38f,0)-patch.A).Length>patch.Radius,"local gap inflated distant cloth");
            Check(patch.A.X+patch.Radius<=point.X+.0021f,"patch added excess clearance");
        });
        Run("Covered and invalid body samples add no local patches",delegate {
            Check(Coverage.Patches(new[]{new V3(.09f,0,0),new V3(float.NaN,0,0)},new[]{Ball(new V3(),.1f)},.002f).Length==0,"unneeded patch");
        });
        Run("A larger local patch removes a contained patch",delegate {
            V3[] surface={new V3(.11f,0,0),new V3(.13f,.01f,0)};
            Capsule[] patches=Coverage.Patches(surface,new[]{Ball(new V3(),.1f)},.002f);
            Check(patches.Length==1,"contained local patch was retained");
            foreach(V3 point in surface)Check((point-patches[0].A).Length<=patches[0].Radius+.0001f,"pruned coverage missed a body sample");
        });
        Run("Surface-only coverage does not push the bone lattice",delegate {
            FieldInfo flag=typeof(Capsule).GetField("SurfaceOnly",BindingFlags.Instance|BindingFlags.Public);
            Check(flag!=null,"surface-only collider flag is unavailable");
            object boxed=Ball(new V3(),1);flag.SetValue(boxed,true);Capsule patch=(Capsule)boxed;
            Solver s=new Solver{Nodes=new[]{Point(0,0,0)},Colliders=new[]{patch},Margin=0};
            s.Solve();Check(s.Nodes[0].Position.Length==0,"surface patch moved a bone node");
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=0,C=0,Collider=0,Weights=new V3(1,0,0)}};s.SurfaceCount=1;
            s.RefineSurface();Check(s.Nodes[0].Position.Length>=.999f,"surface patch did not correct rendered contact");
        });
        Run("Skinned surface contact corrects an inset mesh with clear bone panels",delegate {
            Solver s=Body(Point(-.2f,0,1.02f),Point(.2f,0,1.02f),Point(0,.2f,1.02f));
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=1,C=2,Collider=0,Weights=new V3(.5f,.5f,0),Offset=new V3(0,0,-.04f)}};s.SurfaceCount=1;
            s.RefineSurface();
            V3 point=(s.Nodes[0].Position+s.Nodes[1].Position)*.5f+new V3(0,0,-.04f);
            Check(point.Length>=.999f,"render surface remained inside despite clear bone panels");
            Check((s.Nodes[0].Position-s.Nodes[0].Reference).Length<.021f,"local contact overcorrected shape");
            Check((s.Nodes[0].Position-s.Nodes[0].Previous).Length<.0001f,"surface correction added velocity");
            Check((s.Nodes[2].Position-s.Nodes[2].Reference).Length==0,"unrelated point moved");
        });
        Run("Surface refinement finishes with body clearance",delegate {
            Solver s=new Solver{Nodes=new[]{Point(.9f,0,0)},Margin=0};
            s.Colliders=new[]{Ball(new V3(),1),Ball(new V3(1.5f,0,0),.5f)};
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=0,C=0,Collider=0,Weights=new V3(1,0,0),Offset=new V3(-.1f,0,0)}};
            s.SurfaceCount=1;s.RefineSurface();
            Check(System.Math.Abs(s.Nodes[0].Position.X-1.5f)>=.499f,"surface projection introduced a body collision");
        });
        Run("Repeated rendered contacts share one local correction budget",delegate {
            Solver s=new Solver{Nodes=new[]{Point(.2f,0,0)},Margin=0,MaxSurfaceCorrection=.025f};
            Capsule patch=Ball(new V3(),1);patch.SurfaceOnly=true;s.Colliders=new[]{patch};
            s.SurfaceContacts=new[]{
                new SurfaceContact{A=0,B=0,C=0,Collider=0,Weights=new V3(1,0,0)},
                new SurfaceContact{A=0,B=0,C=0,Collider=0,Weights=new V3(1,0,0)}
            };
            s.SurfaceCount=2;s.RefineSurface();
            Check((s.Nodes[0].Position-s.Nodes[0].Reference).Length<=.0251f,"surface contacts inflated one node past its frame budget");
        });
        Run("Folded neighboring cloth does not steal a skin contact",delegate {
            Node[] nodes={Point(-1,0,1),Point(1,0,1),Point(0,1,1),Point(-1,0,.9f),Point(1,0,.9f),Point(0,1,.9f)};
            Panel[] panels={new Panel{A=3,B=4,C=5},new Panel{A=0,B=1,C=2}};SurfaceContact contact;
            Check(SurfaceMapping.Find(new V3(0,.2f,.91f),0,nodes,panels,out contact),"owned panel was missed");
            Check(contact.A==0 && contact.B==1 && contact.C==2,"closer unrelated fold stole the correction");
        });
        Run("Surface sampling keeps only owned vertex indices",delegate {
            MethodInfo selected=typeof(SurfaceMapping).GetMethod("SelectedIndices",BindingFlags.Static|BindingFlags.Public);
            Check(selected!=null,"selected-index cache is unavailable");
            int[] indices=(int[])selected.Invoke(null,new object[]{new[]{-1,3,-1,5}});
            Check(indices.Length==2 && indices[0]==1 && indices[1]==3,"owned vertices were not selected exactly");
            indices=(int[])selected.Invoke(null,new object[]{new[]{-1,-1}});
            Check(indices.Length==0,"unowned renderer remained active");
        });
        Run("Dense rendered surfaces keep bounded distributed samples",delegate {
            int[] owners=new int[10000];for(int i=0;i<owners.Length;i++)owners[i]=i%32;
            int[] indices=SurfaceMapping.SampledIndices(owners,2048);
            Check(indices.Length==2048,"dense surface ignored the sample budget");
            bool[] represented=new bool[32];int previous=-1;
            foreach(int index in indices){Check(index>previous,"surface samples are not ordered and unique");previous=index;represented[owners[index]]=true;}
            foreach(bool present in represented)Check(present,"an owned skirt node lost all rendered samples");
            int[] small=SurfaceMapping.SampledIndices(new[]{-1,2,-1,3},2048);
            Check(small.Length==2 && small[0]==1 && small[1]==3,"small surface was unnecessarily resampled");
        });
        Run("Surface ownership rejects sparse shared-bone renderers",delegate {
            MethodInfo include=typeof(SurfaceMapping).GetMethod("IncludeRenderer",BindingFlags.Static|BindingFlags.Public);
            Check(include!=null,"renderer ownership filter is unavailable");
            Check((bool)include.Invoke(null,new object[]{1086,1456,1086,1456}),"dominant skirt renderer was rejected");
            Check(!(bool)include.Invoke(null,new object[]{311,3914,1086,1456}),"sparse jacket renderer was accepted");
            Check((bool)include.Invoke(null,new object[]{150,1000,150,1000}),"single integrated dress renderer was rejected");
            Check((bool)include.Invoke(null,new object[]{300,1000,600,1000}),"second substantial skirt renderer was rejected");
        });
        Run("Surface contacts collapse by panel and collider",delegate {
            MethodInfo find=typeof(SurfaceMapping).GetMethod("FindManifold",BindingFlags.Static|BindingFlags.Public);
            Check(find!=null,"surface manifold lookup is unavailable");
            SurfaceContact[] contacts={
                new SurfaceContact{A=1,B=2,C=3,Collider=4},
                new SurfaceContact{A=2,B=3,C=4,Collider=4}
            };
            int same=(int)find.Invoke(null,new object[]{contacts,2,new SurfaceContact{A=1,B=2,C=3,Collider=4}});
            int otherCollider=(int)find.Invoke(null,new object[]{contacts,2,new SurfaceContact{A=1,B=2,C=3,Collider=5}});
            Check(same==0,"matching surface manifold was missed");
            Check(otherCollider<0,"different collider was merged into the manifold");
        });
        Run("Rendered surface uses one bounded pass per frame",delegate {
            PropertyInfo limit=typeof(SurfaceMapping).GetProperty("PassLimit",BindingFlags.Static|BindingFlags.Public);
            Check(limit!=null,"surface pass budget is unavailable");
            Check((int)limit.GetValue(null,null)==1,"surface work is multiplied within one frame");
        });
        Run("Repeated surface refinement is idempotent",delegate {
            // The plugin now re-projects the cached contacts on every solved frame,
            // so a second projection against the same target must move nothing.
            Solver s=new Solver{Nodes=new[]{Point(.99f,0,0),Point(.99f,.1f,0),Point(.99f,0,.1f)},Margin=.004f,MaxSurfaceCorrection=.05f};
            s.Colliders=new[]{Ball(new V3(),1)};
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=1,C=2,Collider=0,Weights=new V3(1f/3,1f/3,1f/3),Offset=new V3(-.01f,0,0)}};
            s.SurfaceCount=1;s.RefineSurface();
            V3 point=(s.Nodes[0].Position+s.Nodes[1].Position+s.Nodes[2].Position)*(1f/3)+s.SurfaceContacts[0].Offset;
            Check(point.Length>=1.004f-.0005f,"surface point was left inside the body");
            V3[] before={s.Nodes[0].Position,s.Nodes[1].Position,s.Nodes[2].Position};
            s.RefineSurface();
            float moved=0;for(int i=0;i<3;i++)moved=System.Math.Max(moved,(s.Nodes[i].Position-before[i]).Length);
            Check(moved<1e-5f,"a second projection against the same contact moved the panel by "+moved);
        });
        Run("A held surface contact does not ratchet across frames",delegate {
            // Emulates the frame loop: native pulls each node a tenth of the way
            // back to its reference, then the cached contact is projected again.
            // The distance from reference must settle, never grow frame on frame.
            Solver s=new Solver{Nodes=new[]{Point(.95f,0,0),Point(.95f,.1f,0),Point(.95f,0,.1f)},Margin=.004f,MaxSurfaceCorrection=.02f};
            s.Colliders=new[]{Ball(new V3(),1)};
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=1,C=2,Collider=0,Weights=new V3(1f/3,1f/3,1f/3),Offset=new V3()}};
            s.SurfaceCount=1;
            float last=0;
            for(int frame=0;frame<40;frame++)
            {
                for(int i=0;i<3;i++){Node n=s.Nodes[i];V3 pull=(n.Reference-n.Position)*.1f;n.Position+=pull;n.Previous+=pull;s.Nodes[i]=n;}
                s.RefineSurface();
                float deviation=(s.Nodes[0].Position-s.Nodes[0].Reference).Length;
                Check(deviation<=.06f,"contact ratcheted the node out to "+deviation+" on frame "+frame);
                if(frame>5)Check(System.Math.Abs(deviation-last)<.002f,"contact kept moving the node frame to frame");
                last=deviation;
            }
        });
        Run("A refused correction leaves no momentum against it",delegate {
            // B is pulled back to the link length; its velocity along the pull is
            // gone afterwards, its velocity across the pull is kept.
            Node a=Point(0,0,0);a.InverseMass=0;
            Node b=Point(.12f,0,0);b.Previous=new V3(.10f,-.01f,0);
            Solver s=new Solver{Nodes=new[]{a,b},Colliders=new Capsule[0],Margin=0,Iterations=8};
            s.Links=new[]{new Link{A=0,B=1,Length=.1f,Strength=1}};
            s.Solve();
            V3 velocity=s.Nodes[1].Position-s.Nodes[1].Previous;
            Check(System.Math.Abs(s.Nodes[1].Position.X-.1f)<.002f,"link was not enforced");
            Check(velocity.X<=1e-5f,"momentum against the link survived: "+velocity.X);
            Check(System.Math.Abs(velocity.Y-.01f)<1e-5f,"momentum across the link was lost");
        });
        Run("A contact reports the node it held",delegate {
            Solver s=Body(Point(.5f,0,0),Point(2,0,0));
            s.Solve();
            Check(s.Held(0,.0005f),"pushed node was not reported as held");
            Check(!s.Held(1,.0005f),"free node was reported as held");
        });
        Run("A contact pushes a node out on its parent's side",delegate {
            // Parent sits above a horizontal capsule; the child has ended up just
            // below the axis. It must come out on top, next to its parent, not
            // out through the underside.
            Node parent=Point(0,1.3f,0);parent.InverseMass=0;
            Node child=Point(0,-.2f,0);
            Solver s=new Solver{Nodes=new[]{parent,child},Parents=new[]{-1,0},Margin=0,MaxContactCorrection=5};
            s.Colliders=new[]{new Capsule{A=new V3(-1,0,0),B=new V3(1,0,0),OldA=new V3(-1,0,0),OldB=new V3(1,0,0),Radius=1}};
            s.Solve();
            Check(s.Nodes[1].Position.Y>.99f,"child was pushed under the capsule: y="+s.Nodes[1].Position.Y);
        });
        Run("Ported integrator keeps length, applies elasticity and clears a capsule",delegate {
            ChainParticle[] chain=new ChainParticle[3];
            for(int i=0;i<3;i++){chain[i].Parent=i-1;chain[i].Rest=new V3(0,-.1f*i,0);chain[i].Position=chain[i].Rest;chain[i].Previous=chain[i].Rest;chain[i].RestLength=i>0?.1f:0;chain[i].Damping=.1f;chain[i].Elasticity=.1f;chain[i].Stiffness=.5f;chain[i].Radius=.01f;}
            chain[2].Position=new V3(.05f,-.2f,0);chain[2].Previous=chain[2].Position;
            NativeStep.Integrate(chain,new V3(),new V3(0,-.001f,0),new V3());
            NativeStep.Constrain(chain,1,1,new BodyCollider[0]);
            float len=(chain[2].Position-chain[1].Position).Length;
            Check(System.Math.Abs(len-.1f)<1e-4f,"rest length was not kept: "+len);
            Check(chain[2].Position.X<.05f,"elasticity did not pull the tip toward rest");
            BodyCollider ball=new BodyCollider{A=new V3(0,-.3f,0),B=new V3(0,-.3f,0),Radius=.12f};
            V3 inside=new V3(0,-.25f,0);NativeStep.Collide(ref inside,.01f,ball);
            Check((inside-ball.A).Length>=.13f-1e-5f,"outside sphere did not push the particle out");
            BodyCollider cap=new BodyCollider{A=new V3(-1,0,0),B=new V3(1,0,0),Radius=.5f};
            V3 near=new V3(.2f,.1f,0);NativeStep.Collide(ref near,0,cap);
            Check(System.Math.Abs(near.Y-.5f)<1e-5f && System.Math.Abs(near.X-.2f)<1e-5f,"outside capsule did not push radially: "+near.X+","+near.Y);
        });
        Run("Recovery drops sampled surface contacts",delegate {
            Solver s=new Solver{Nodes=new[]{Point(.9f,0,0)},Margin=0};
            s.SurfaceContacts=new[]{new SurfaceContact{A=0,B=0,C=0,Collider=0,Weights=new V3(1,0,0)}};
            s.SurfaceCount=1;s.Recover();
            Check(s.SurfaceCount==0,"stale contacts survived a recovery");
        });
        Run("Side retention keeps the nearest collider per body region",delegate {
            Type selection=typeof(Solver).Assembly.GetType("SkirtGuard.Core.SideSelection");
            MethodInfo nearest=selection==null?null:selection.GetMethod("Nearest",BindingFlags.Static|BindingFlags.Public);
            Check(nearest!=null,"side constraint reduction is unavailable");
            int[] chosen=(int[])nearest.Invoke(null,new object[]{new[]{0,0,0,1},new[]{0,0,1,0},new[]{.2f,.05f,.1f,.03f}});
            Check(chosen.Length==3,"side regions were discarded or duplicated");
            Check(Array.IndexOf(chosen,1)>=0 && Array.IndexOf(chosen,2)>=0 && Array.IndexOf(chosen,3)>=0,"nearest side constraint was not retained");
        });
        Run("Garment geometry enrolls a nonstandard skirt without a name",delegate {
            ChainEvidence[] chains=new ChainEvidence[8];
            for(int i=0;i<chains.Length;i++)
            {
                double angle=i*System.Math.PI*2/chains.Length;
                V3 anchor=new V3((float)System.Math.Sin(angle)*.2f,0,(float)System.Math.Cos(angle)*.2f);
                chains[i]=new ChainEvidence{Anchor=anchor,Root=anchor,Tip=new V3(anchor.X,-.45f,anchor.Z),Particles=5,OwnedVertices=90};
            }
            Check(GarmentDetection.Automatic(chains,720,1000),"garment-like rig required a standard name");
            Check(GarmentDetection.Automatic(chains,60,1000),"integrated dress renderer was rejected for sharing body-weighted vertices");
            Check(GarmentDetection.Closed(chains),"complete skirt ring was treated as open");
            Check(GarmentDetection.Length(chains)>.44f,"skirt length was not measured from geometry");
        });
        Run("Hair and isolated accessories do not auto-enroll",delegate {
            ChainEvidence[] hair=new ChainEvidence[8];
            for(int i=0;i<hair.Length;i++)hair[i]=new ChainEvidence{Anchor=new V3(i*.02f,.9f,0),Root=new V3(0,1,0),Tip=new V3(0,.2f,0),Particles=6,OwnedVertices=100};
            Check(!GarmentDetection.Automatic(hair,800,1000),"head-level chains enrolled as a skirt");
            ChainEvidence[] ribbon={new ChainEvidence{Anchor=new V3(0,0,0),Root=new V3(0,0,0),Tip=new V3(0,-.2f,0),Particles=4,OwnedVertices=100}};
            Check(!GarmentDetection.Automatic(ribbon,100,120),"isolated accessory enrolled as a skirt");
        });
        Run("Open skirt chains keep geometry order without closing the seam",delegate {
            ChainEvidence[] chains=new ChainEvidence[5];
            for(int i=0;i<chains.Length;i++)
            {
                double angle=-System.Math.PI*.5+i*System.Math.PI/(chains.Length-1);
                V3 anchor=new V3((float)System.Math.Sin(angle)*.2f,0,(float)System.Math.Cos(angle)*.2f);
                chains[i]=new ChainEvidence{Anchor=anchor,Root=anchor,Tip=new V3(anchor.X,-.3f,anchor.Z),Particles=4,OwnedVertices=60};
            }
            Check(GarmentDetection.Automatic(chains,300,500),"open garment was rejected");
            Check(!GarmentDetection.Closed(chains),"open garment seam was closed");
            int[] order=GarmentDetection.Order(chains);
            Check(order.Length==5,"geometry ordering lost a chain");
            bool[] seen=new bool[5];foreach(int index in order){Check(index>=0 && index<5 && !seen[index],"geometry ordering duplicated a chain");seen[index]=true;}
        });
        // A chain hanging straight down through a horizontal thigh, as a skirt's
        // rest pose does on a seated character.
        V3[] seatedRest = { new V3(0, .30f, .02f), new V3(0, .20f, .02f), new V3(0, .10f, .02f), new V3(0, .00f, .02f) };
        int[] seatedParents = { -1, 0, 1, 2 };
        Capsule thigh = new Capsule { A = new V3(-.2f, .12f, 0), B = new V3(.2f, .12f, 0), Radius = .06f };
        thigh.OldA = thigh.A; thigh.OldB = thigh.B;
        Run("Draped rest pose clears the thigh and keeps every rest length", delegate {
            V3[] draped = new V3[4];
            Drape.Resolve(seatedRest, seatedParents, new[] { thigh }, new float[4], .004f, null, draped);
            Check(draped[0].Y == .30f, "the pinned root moved");
            for (int i = 1; i < 4; i++)
            {
                float length = (draped[i] - draped[i - 1]).Length;
                Check(System.Math.Abs(length - .1f) < .0005f, "rest length changed at node " + i);
                V3 axis = Geometry.OnSegment(draped[i], thigh.A, thigh.B);
                Check((draped[i] - axis).Length >= .06f + .004f - .0005f, "draped node " + i + " is inside the thigh");
            }
            // The chain hangs from above, so it goes over the thigh's front, not under it.
            Check(draped[2].Z > .02f, "chain was not laid over the thigh's face");
        });
        Run("Draped rest pose is the rest pose where nothing is in the way", delegate {
            V3[] draped = new V3[4];
            Capsule far = thigh; far.A = new V3(-.2f, .12f, .5f); far.B = new V3(.2f, .12f, .5f);
            Drape.Resolve(seatedRest, seatedParents, new[] { far }, new float[4], .004f, null, draped);
            for (int i = 0; i < 4; i++) Check((draped[i] - seatedRest[i]).Length < 1e-6f, "standing rest pose changed at node " + i);
        });
        // Continuous while the thigh stays on one side of the chain. Where a
        // thigh passes right under the line the chain hangs on, the draped pose
        // changes sides in one step: a function of the pose alone cannot know
        // which side the cloth was on.
        Run("Draped rest pose moves continuously as the thigh moves", delegate {
            V3[] before = new V3[4], after = new V3[4];
            float worst = 0;
            for (int k = 0; k < 30; k++)
            {
                Capsule moving = thigh; float z = -.10f + k * .003f;
                moving.A = new V3(-.2f, .12f, z); moving.B = new V3(.2f, .12f, z);
                Drape.Resolve(seatedRest, seatedParents, new[] { moving }, new float[4], .004f, null, after);
                if (k > 0) for (int i = 0; i < 4; i++) worst = System.Math.Max(worst, (after[i] - before[i]).Length);
                System.Array.Copy(after, before, 4);
            }
            Check(worst < .05f, "the draped pose jumped " + worst + " m for a 3 mm thigh move");
        });
        Run("Mirroring a contact normal is continuous and lands on the given side", delegate {
            V3 side = new V3(0, 0, 1);
            V3 a = Drape.Mirror(new V3(1, 0, -.001f), side), b = Drape.Mirror(new V3(1, 0, .001f), side);
            Check((a - b).Length < .01f, "mirror jumped at a right angle");
            Check(V3.Dot(Drape.Mirror(new V3(0, 0, -1), side), side) > .999f, "opposite radial did not land on the side");
            Check(System.Math.Abs(Drape.Mirror(new V3(.6f, 0, -.8f), side).Length - 1) < 1e-4f, "mirror is not unit length");
        });
        Run("An unsatisfiable drape reports how deep the node must stay", delegate {
            // Root inside a big hip capsule: no point at rest length is outside.
            Capsule hip = new Capsule { A = new V3(-.1f, .3f, 0), B = new V3(.1f, .3f, 0), Radius = .3f };
            V3[] draped = new V3[4]; float[] deficit = new float[4];
            Drape.Resolve(seatedRest, seatedParents, new[] { hip }, new float[4], .004f, .004f, null, draped, deficit);
            Check(deficit[1] > 0, "a node that cannot clear reported no deficit");
            Check(System.Math.Abs((draped[1] - draped[0]).Length - .1f) < .0005f, "the chain was stretched to clear");
        });
        Run("Hang leaves a hanging chain alone and drops an upturned one", delegate {
            V3[] down = { new V3(0, 1, 0), new V3(0, .9f, .02f), new V3(0, .8f, .04f) }, outDown = new V3[3];
            Drape.Hang(down, new[] { -1, 0, 1 }, new V3(0, -1, 0), outDown);
            for (int i = 0; i < 3; i++) Check((outDown[i] - down[i]).Length < 1e-5f, "hanging chain moved");
            V3[] up = { new V3(0, 1, 0), new V3(0, 1.1f, .01f), new V3(0, 1.2f, .02f) }, outUp = new V3[3];
            Drape.Hang(up, new[] { -1, 0, 1 }, new V3(0, -1, 0), outUp);
            Check(outUp[2].Y < outUp[0].Y, "upturned chain did not fall");
            Check(System.Math.Abs((outUp[1] - outUp[0]).Length - (up[1] - up[0]).Length) < 1e-4f, "segment length changed");
        });
        Run("Hang is continuous as a chain tips past level", delegate {
            V3[] before = new V3[2], after = new V3[2]; float worst = 0;
            for (int k = 0; k <= 180; k++)
            {
                float a = k * (float)System.Math.PI / 180f;
                V3[] chain = { new V3(), new V3((float)System.Math.Sin(a) * .1f, -(float)System.Math.Cos(a) * .1f, 0) };
                Drape.Hang(chain, new[] { -1, 0 }, new V3(0, -1, 0), after);
                if (k > 0) worst = System.Math.Max(worst, (after[1] - before[1]).Length);
                System.Array.Copy(after, before, 2);
            }
            Check(worst < .02f, "hang jumped " + worst + " m for a one-degree tip");
        });
        Run("Hem fall turns a climbing hem down to the droop angle and keeps its length", delegate {
            V3 pv = new V3(0, 0, 0), x = new V3(0, .05f, .1f); float length = x.Length;
            V3 y = Drape.Fall(pv, x, length, 1f, new V3(0, 0, -1), Gravity, 10f);
            float rise = (y - pv).Y / (y - pv).Length;
            Check(System.Math.Abs((y - pv).Length - length) < 1e-4f, "length changed");
            Check(System.Math.Abs(rise + (float)System.Math.Sin(10 * System.Math.PI / 180)) < 1e-3f, "rise " + rise);
            Check((y - pv).Z > .09f, "the hem did not keep its forward direction");
        });
        Run("Hem fall leaves a hanging hem and an untouched hem alone", delegate {
            V3 pv = new V3(), hanging = new V3(0, -.1f, .02f), climbing = new V3(0, .05f, .1f);
            Check((Drape.Fall(pv, hanging, hanging.Length, 1f, new V3(), Gravity, 10f) - hanging).Length < 1e-6f, "hanging hem moved");
            Check((Drape.Fall(pv, climbing, climbing.Length, 0f, new V3(), Gravity, 10f) - climbing).Length < 1e-6f, "hem away from the body moved");
        });
        Run("Hem fall is partial with partial touch and continuous", delegate {
            V3 pv = new V3(), x = new V3(0, .05f, .1f); float length = x.Length;
            V3 half = Drape.Fall(pv, x, length, .5f, new V3(), Gravity, 10f), full = Drape.Fall(pv, x, length, 1f, new V3(), Gravity, 10f);
            Check(half.Y < x.Y && half.Y > full.Y, "half touch is not between none and full");
            float worst = 0; V3 last = x;
            for (int k = 1; k <= 100; k++) { V3 y = Drape.Fall(pv, x, length, k / 100f, new V3(), Gravity, 10f); worst = System.Math.Max(worst, (y - last).Length); last = y; }
            Check(worst < .01f, "fall jumped " + worst);
        });
        Run("Hem fall of a straight-up hem falls outward from the centre", delegate {
            V3 centre = new V3(0, 0, 0), pv = new V3(.1f, 0, 0), x = new V3(.1f, .1f, 0);
            V3 y = Drape.Fall(pv, x, .1f, 1f, centre, Gravity, 10f);
            Check(y.Finite && y.X > pv.X + .05f, "straight-up hem did not fall outward: " + y.X);
        });
        Run("Thick body ring with draped seam lengths does not corkscrew twist", delegate {
            // 8 chains of 3 nodes around a thick hip/pelvis capsule (r=0.145) wider than rest ring (r=0.11..0.13).
            int chains = 8, segs = 3, total = chains * segs;
            V3[] rest = new V3[total], draped = new V3[total];
            int[] parents = new int[total];
            for (int c = 0; c < chains; c++)
            {
                double ang = c * System.Math.PI * 2.0 / chains;
                float ca = (float)System.Math.Cos(ang), sa = (float)System.Math.Sin(ang);
                for (int s = 0; s < segs; s++)
                {
                    int idx = c * segs + s;
                    float rad = 0.11f + s * 0.01f;
                    rest[idx] = new V3(ca * rad, 0.30f - s * 0.10f, sa * rad);
                    parents[idx] = s == 0 ? -1 : idx - 1;
                }
            }
            Capsule hips = new Capsule { A = new V3(0, 0.22f, 0), B = new V3(0, 0.05f, 0), Radius = 0.145f };
            hips.OldA = hips.A; hips.OldB = hips.B;
            Capsule[] caps = new[] { hips };
            float[] deficit = new float[total];
            Drape.Resolve(rest, parents, caps, new float[total], 0.006f, 0.004f, null, draped, deficit);
            Solver solver = new Solver {
                Nodes = new Node[total], Parents = parents, Colliders = caps,
                Deficit = deficit, Outward = new V3[total], UseOutward = true,
                Margin = 0.004f, Strength = 1f, Iterations = 6, Substeps = 1,
                IncludePanelCollision = false, UseSeams = true, UseBending = false
            };
            Drape.Sides(draped, caps, solver.Outward);
            System.Collections.Generic.List<Link> links = new System.Collections.Generic.List<Link>();
            for (int c = 0; c < chains; c++)
            {
                int next = (c + 1) % chains;
                for (int s = 1; s < segs; s++)
                {
                    int a = c * segs + s, b = next * segs + s;
                    float refLen = (rest[a] - rest[b]).Length;
                    float drapeLen = (draped[a] - draped[b]).Length;
                    links.Add(new Link { A = a, B = b, Length = drapeLen > refLen ? drapeLen : refLen, Strength = 0.7f, TensionOnly = true });
                }
                for (int s = 1; s < segs; s++)
                {
                    int p = c * segs + s - 1, q = c * segs + s;
                    links.Add(new Link { A = p, B = q, Length = (rest[q] - rest[p]).Length, Strength = 1f });
                }
            }
            solver.Links = links.ToArray();
            for (int i = 0; i < total; i++)
                solver.Nodes[i] = new Node { Position = draped[i], Previous = draped[i], Reference = rest[i], InverseMass = parents[i] >= 0 ? 1f : 0f };
            for (int frame = 0; frame < 120; frame++) solver.Solve();
            float maxTwistDeg = 0f;
            for (int c = 0; c < chains; c++)
            {
                int tip = c * segs + (segs - 1);
                double a0 = System.Math.Atan2(rest[tip].Z, rest[tip].X);
                double a1 = System.Math.Atan2(solver.Nodes[tip].Position.Z, solver.Nodes[tip].Position.X);
                double diff = a1 - a0;
                while (diff > System.Math.PI) diff -= System.Math.PI * 2.0;
                while (diff < -System.Math.PI) diff += System.Math.PI * 2.0;
                float deg = (float)System.Math.Abs(diff * 180.0 / System.Math.PI);
                if (deg > maxTwistDeg) maxTwistDeg = deg;
            }
            Check(maxTwistDeg < 2.0f, "thick ring twisted by " + maxTwistDeg.ToString("F2") + " deg");
        });
        Console.WriteLine(passed + " passed; " + failed + " failed"); return failed == 0 ? 0 : 1;
    }
}
