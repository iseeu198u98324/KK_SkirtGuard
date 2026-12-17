namespace SkirtGuard.Core
{
    public static class Coverage
    {
        public static Capsule[] Patches(V3[] surface,Capsule[] capsules,float clearance)
        {
            var patches=new System.Collections.Generic.List<Capsule>();
            foreach(V3 p in surface)
            {
                if(!p.Finite)continue;
                float gap=float.MaxValue; V3 direction=new V3(1,0,0);
                foreach(Capsule c in capsules)
                {
                    if(c.Radius<=0)continue;
                    V3 radial=p-Geometry.OnSegment(p,c.A,c.B);float d=radial.Length-c.Radius;
                    if(d<gap){gap=d;direction=radial.Unit(direction);}
                }
                if(gap<=clearance || gap==float.MaxValue)continue;
                bool covered=false;
                foreach(Capsule patch in patches)
                    if((p-patch.A).Length<=patch.Radius-clearance*.5f){covered=true;break;}
                if(covered)continue;
                float radius=System.Math.Max(.012f,System.Math.Min(.035f,gap*1.5f+clearance));
                V3 center=p-direction*(radius-clearance);
                patches.Add(new Capsule{A=center,B=center,OldA=center,OldB=center,Radius=radius});
            }
            for(int i=patches.Count-1;i>=0;i--)
                for(int j=0;j<patches.Count;j++)
                {
                    if(i==j)continue;
                    if((patches[i].A-patches[j].A).Length+patches[i].Radius<=patches[j].Radius+.00001f)
                    {patches.RemoveAt(i);break;}
                }
            return patches.ToArray();
        }
        public static bool NeedsProxy(V3[] surface,Capsule[] capsules,float clearance)
        {
            foreach(V3 p in surface)
            {
                if(!p.Finite)continue;
                bool covered=false;
                foreach(Capsule c in capsules)
                    if(c.Radius>0 && (p-Geometry.OnSegment(p,c.A,c.B)).Length<=c.Radius+clearance){covered=true;break;}
                if(!covered)return true;
            }
            return false;
        }
        // A joint's neighbouring geometry - the heel behind an ankle, the buttock
        // above a thigh - sits far from the limb axis. Fitting a capsule to the
        // worst sample let one of those set the radius for the whole limb, and the
        // oversized cap then reached past the joint into the garment. Fit from the
        // shaft, and from a high sample rather than the extreme.
        public static float Radius(V3[] surface,V3 a,V3 b,float fallback)
        {
            V3 axis=b-a;float length=axis.Length;
            var shaft=new System.Collections.Generic.List<float>();
            var every=new System.Collections.Generic.List<float>();
            foreach(V3 p in surface)
            {
                if(!p.Finite)continue;
                float distance=(p-Geometry.OnSegment(p,a,b)).Length;
                every.Add(distance);
                if(length<=1e-6f){shaft.Add(distance);continue;}
                float along=V3.Dot(p-a,axis)/(length*length);
                if(along>=.1f && along<=.9f)shaft.Add(distance);
            }
            var samples=shaft.Count>0?shaft:every;
            if(samples.Count==0)return fallback;
            samples.Sort();
            float radius=samples[(int)((samples.Count-1)*.9f)]+.002f;
            // A limb is never as thick as it is long.
            return length>1e-6f?System.Math.Min(radius,length*.3f):radius;
        }
    }
}
