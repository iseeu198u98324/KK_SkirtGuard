namespace SkirtGuard.Core
{
    public static class SurfaceMapping
    {
        public static int PassLimit { get { return 1; } }

        public static int[] SelectedIndices(int[] owners)
        {
            var selected=new System.Collections.Generic.List<int>();
            for(int i=0;i<owners.Length;i++)if(owners[i]>=0)selected.Add(i);
            return selected.ToArray();
        }

        public static int[] SampledIndices(int[] owners,int limit)
        {
            int[] selected=SelectedIndices(owners);
            if(limit<=0 || selected.Length<=limit)return selected;
            bool[] keep=new bool[owners.Length];int count=0;
            var represented=new System.Collections.Generic.Dictionary<int,bool>();
            for(int i=0;i<selected.Length && count<limit;i++)
            {
                int index=selected[i],owner=owners[index];
                if(represented.ContainsKey(owner))continue;
                represented.Add(owner,true);keep[index]=true;count++;
            }
            for(int sample=0;sample<limit && count<limit;sample++)
            {
                int position=(int)((long)sample*(selected.Length-1)/System.Math.Max(1,limit-1));
                int index=selected[position];if(keep[index])continue;keep[index]=true;count++;
            }
            for(int i=0;i<selected.Length && count<limit;i++)
            {int index=selected[i];if(!keep[index]){keep[index]=true;count++;}}
            int[] result=new int[count];int output=0;
            for(int i=0;i<keep.Length;i++)if(keep[i])result[output++]=i;
            return result;
        }

        public static bool IncludeRenderer(int selected,int total,int bestSelected,int bestTotal)
        {
            if(selected<=0 || total<=0 || bestSelected<=0 || bestTotal<=0)return false;
            float fraction=selected/(float)total,bestFraction=bestSelected/(float)bestTotal;
            return fraction>=.25f || (fraction>=bestFraction*.5f && selected*2>=bestSelected);
        }

        public static int FindManifold(SurfaceContact[] contacts,int count,SurfaceContact candidate)
        {
            for(int i=0;i<count;i++)
            {
                SurfaceContact current=contacts[i];
                if(current.A==candidate.A && current.B==candidate.B && current.C==candidate.C && current.Collider==candidate.Collider)return i;
            }
            return -1;
        }

        public static bool Find(V3 point,int owner,Node[] nodes,Panel[] panels,out SurfaceContact contact)
        {
            contact=new SurfaceContact();float closest=float.MaxValue;bool found=false;
            foreach(Panel panel in panels)
            {
                if(panel.A!=owner && panel.B!=owner && panel.C!=owner)continue;
                V3 q,axis,w;Node a=nodes[panel.A],b=nodes[panel.B],c=nodes[panel.C];
                Geometry.SegmentTriangle(point,point,a.Position,b.Position,c.Position,out q,out axis,out w);
                float mass=a.InverseMass*w.X*w.X+b.InverseMass*w.Y*w.Y+c.InverseMass*w.Z*w.Z;
                if(mass<.15f)continue;
                float distance=(q-point).LengthSquared;if(distance>=closest)continue;
                closest=distance;found=true;
                contact=new SurfaceContact{A=panel.A,B=panel.B,C=panel.C,Weights=w,Offset=point-q};
            }
            return found;
        }
    }
}
