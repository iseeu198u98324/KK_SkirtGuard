using System;
using System.Threading;

namespace SkirtGuard
{
    // Persistent, zero-GC worker pool for .NET 3.5 / Unity 5.6.
    // Uses a brief hybrid spin-wait between consecutive frame phases to cut wake
    // latency from ~200 us (OS kernel event) to ~2 us, then sleeps on AutoResetEvent
    // so idle CPU usage stays near zero.
    internal sealed class WorkPool : IDisposable
    {
        const int WorkerSpinIters = 4500;
        const int MainSpinIters = 8000;

        readonly Thread[] workers;
        readonly AutoResetEvent[] wakeGates;
        readonly int[] workerState; // 0 = spinning/active, 1 = waiting on kernel event
        readonly AutoResetEvent doneGate = new AutoResetEvent(false);
        volatile int mainWaiting;
        volatile bool keepWarm;
        Action<int> currentAction;
        int itemCount;
        int nextIndex;
        int remainingWorkers;
        int activeLimit;
        int generation;
        volatile bool disposed;
        Exception firstError;

        public int ThreadCount { get { return workers.Length + 1; } }

        public WorkPool(int workerCount)
        {
            if (workerCount < 0) workerCount = 0;
            workers = new Thread[workerCount];
            wakeGates = new AutoResetEvent[workerCount];
            workerState = new int[workerCount];
            for (int i = 0; i < workerCount; i++)
            {
                int id = i;
                wakeGates[i] = new AutoResetEvent(false);
                workerState[i] = 1;
                Thread t = new Thread(delegate() { WorkerLoop(id); });
                t.IsBackground = true;
                t.Priority = ThreadPriority.AboveNormal;
                t.Name = "SkirtGuard.Worker." + id;
                t.Start();
                workers[i] = t;
            }
        }

        public void Run(int count, Action<int> action) { Run(count, action, true); }
        public void Run(int count, Action<int> action, bool expectMoreSoon)
        {
            if (count <= 0 || action == null) return;
            if (count == 1 || workers.Length == 0 || disposed)
            {
                for (int i = 0; i < count; i++) action(i);
                return;
            }
            int active = count - 1;
            if (active > workers.Length) active = workers.Length;
            currentAction = action;
            itemCount = count;
            nextIndex = -1;
            firstError = null;
            activeLimit = active;
            keepWarm = expectMoreSoon;
            remainingWorkers = active;
            mainWaiting = 0;
            Interlocked.Increment(ref generation);
            for (int i = 0; i < active; i++)
            {
                // Only signal the OS event if the worker actually went to sleep.
                if (Thread.VolatileRead(ref workerState[i]) == 1) wakeGates[i].Set();
            }

            Drain();

            // Hybrid wait on main thread: spin briefly for microsecond completion before blocking.
            int spins = 0;
            while (Thread.VolatileRead(ref remainingWorkers) > 0)
            {
                if (++spins <= MainSpinIters) { Thread.SpinWait(16); continue; }
                mainWaiting = 1;
                Thread.MemoryBarrier();
                if (Thread.VolatileRead(ref remainingWorkers) <= 0) { mainWaiting = 0; break; }
                doneGate.WaitOne();
                mainWaiting = 0;
            }
            currentAction = null;
            if (firstError != null) throw firstError;
        }

        void Drain()
        {
            Action<int> action = currentAction;
            int total = itemCount;
            while (true)
            {
                int index = Interlocked.Increment(ref nextIndex);
                if (index >= total) break;
                try { action(index); }
                catch (Exception e) { Interlocked.CompareExchange(ref firstError, e, null); }
            }
        }

        void WorkerLoop(int id)
        {
            AutoResetEvent gate = wakeGates[id];
            int seen = 0;
            while (true)
            {
                // Wait for next generation where this worker is included (id < activeLimit).
                int spins = 0;
                while (true)
                {
                    if (disposed) return;
                    int g = Thread.VolatileRead(ref generation);
                    if (g != seen)
                    {
                        if (id < Thread.VolatileRead(ref activeLimit)) { seen = g; break; }
                        seen = g;
                    }
                    if (keepWarm && ++spins <= WorkerSpinIters) { Thread.SpinWait(16); continue; }
                    Interlocked.Exchange(ref workerState[id], 1);
                    if (disposed) return;
                    g = Thread.VolatileRead(ref generation);
                    if (g != seen && id < Thread.VolatileRead(ref activeLimit))
                    {
                        Interlocked.Exchange(ref workerState[id], 0);
                        seen = g;
                        break;
                    }
                    gate.WaitOne();
                    Interlocked.Exchange(ref workerState[id], 0);
                    spins = 0;
                }
                Drain();
                if (Interlocked.Decrement(ref remainingWorkers) == 0)
                {
                    Thread.MemoryBarrier();
                    if (mainWaiting != 0) doneGate.Set();
                }
            }
        }

        public void Dispose()
        {
            if (disposed) return;
            disposed = true;
            Interlocked.Increment(ref generation);
            for (int i = 0; i < wakeGates.Length; i++) wakeGates[i].Set();
            for (int i = 0; i < workers.Length; i++)
            {
                try { workers[i].Join(500); } catch { }
            }
            for (int i = 0; i < wakeGates.Length; i++)
            {
                try { wakeGates[i].Close(); } catch { }
            }
            try { doneGate.Close(); } catch { }
        }
    }
}
