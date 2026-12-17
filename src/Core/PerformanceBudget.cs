namespace SkirtGuard.Core
{
    public static class PerformanceBudget
    {
        const float SurfacePeriod=1f/30f;
        public static int Iterations(int nodes)
        {
            if(nodes>96)return 2;
            if(nodes>64)return 3;
            return 4;
        }
        public static bool SurfaceDue(ref float elapsed,float deltaTime){return SurfaceDue(ref elapsed,deltaTime,SurfacePeriod);}
        public static bool SurfaceDue(ref float elapsed,float deltaTime,float period)
        {
            if(period<=0)period=SurfacePeriod;
            if(deltaTime<0 || float.IsNaN(deltaTime) || float.IsInfinity(deltaTime))deltaTime=0;
            elapsed+=deltaTime;
            if(elapsed+0.000001f<period)return false;
            elapsed-=period;if(elapsed>period)elapsed=period;
            return true;
        }
    }
}
