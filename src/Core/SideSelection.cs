namespace SkirtGuard.Core
{
    public static class SideSelection
    {
        public static int[] Nearest(int[] nodes,int[] groups,float[] distances)
        {
            if(nodes.Length!=groups.Length || nodes.Length!=distances.Length)return new int[0];
            var selected=new System.Collections.Generic.List<int>();
            var byRegion=new System.Collections.Generic.Dictionary<long,int>();
            for(int i=0;i<nodes.Length;i++)
            {
                long key=((long)nodes[i]<<32)|(uint)groups[i];
                int current;
                if(!byRegion.TryGetValue(key,out current))
                {
                    byRegion[key]=i;selected.Add(i);
                }
                else if(distances[i]<distances[current])
                {
                    byRegion[key]=i;
                    selected[selected.IndexOf(current)]=i;
                }
            }
            return selected.ToArray();
        }
    }
}
