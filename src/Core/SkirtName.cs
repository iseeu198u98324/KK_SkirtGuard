using System;
namespace SkirtGuard.Core
{
    public static class SkirtName
    {
        public static bool TryOrder(string name,out int order)
        {
            order=0;if(name==null)return false;
            string[] pieces=name.Split('_');
            bool prefix=name.StartsWith("cf_j_sk_",StringComparison.OrdinalIgnoreCase) || name.StartsWith("cf_d_sk_",StringComparison.OrdinalIgnoreCase);
            return prefix && pieces.Length>=5 && int.TryParse(pieces[3],out order);
        }
    }
}
