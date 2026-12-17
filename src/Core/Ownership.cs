namespace SkirtGuard.Core
{
    public static class Ownership
    {
        // Any unselected or partial writer prevents ownership of the shared rig.
        public static int[] Resolve(int[][] particles, bool[] selected)
        {
            int count = particles.Length;
            int[] owners = new int[count]; bool[] blocked = new bool[count];
            for (int i = 0; i < count; i++) { owners[i] = i; blocked[i] = !selected[i] || particles[i].Length == 0; }
            for (int i = 0; i < count; i++)
                for (int j = 0; j < i; j++)
                {
                    int shared = 0;
                    foreach (int id in particles[i]) if (System.Array.IndexOf(particles[j], id) >= 0) shared++;
                    if (shared == 0) continue;
                    if (shared == particles[i].Length && shared == particles[j].Length && selected[i] && selected[j]) owners[i] = owners[j];
                    else blocked[i] = blocked[j] = true;
                }
            // Propagate conflicts through aliases and partially shared chains.
            bool changed;
            do
            {
                changed = false;
                for (int i = 0; i < count; i++)
                    for (int j = 0; j < i; j++)
                    {
                        if (blocked[i] == blocked[j]) continue;
                        foreach (int id in particles[i])
                            if (System.Array.IndexOf(particles[j], id) >= 0) { blocked[i] = blocked[j] = true; changed = true; break; }
                    }
            } while (changed);
            for (int i = 0; i < count; i++) if (blocked[i]) owners[i] = -1;
            return owners;
        }
    }
}
