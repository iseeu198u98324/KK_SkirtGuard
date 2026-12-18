using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Security;
using UnityEngine;

namespace SkirtGuard
{
    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgLimbInput
    {
        public int Bone;
        public int Hip;
        public float Pax, Pay, Paz;
        public float Ax, Ay, Az;
        public float InvLenSq;
        public float R0, R1, R2, R3, R4, R5, R6, R7;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgBatchTimings
    {
        public double SkinCarryMs;
        public double PushMs;
        public double MidMs;
        public double MidAppMs;
        public double SmoothMs;
        public double WriteMs;
        public int PushChunks;
        public int MidChunks;
        public int SmoothChunks;
        public int Rounds;
        public int MidHits;
        public int Pad;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgLink
    {
        public int A, B;
        public float Strength, Rest;
        public byte Bending, TensionOnly, P0, P1;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgPanel { public int A, B, C; }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgHem { public int Node, Left, Right; }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgSideStatic
    {
        public int Node, Collider, FrameIdx;
        public float Lx, Ly, Lz;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgChainStatic
    {
        public int Offset, Count;
        public byte RootParentDirect, RootIsTransform0, P0, P1;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgCapsuleIn
    {
        public float Ax, Ay, Az;
        public float Bx, By, Bz;
        public float Radius;
        public byte SurfaceOnly, P0, P1, P2;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgBodyCollider
    {
        public float Ax, Ay, Az;
        public float Bx, By, Bz;
        public float Radius;
        public byte Inside, P0, P1, P2;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgChainFrame
    {
        public Matrix4x4 RootParentMat;
        public float CachedScale, CachedWeight, CachedObjectScale;
        public float RootPx, RootPy, RootPz;
        public float ForceX, ForceY, ForceZ;
        public float MoveX, MoveY, MoveZ;
        public int FreezeAxis;
        public int BcStart, BcCount;
        public int Pad;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgNodeFrame
    {
        public float PosX, PosY, PosZ;
        public float PrevX, PrevY, PrevZ;
        public float ScaleX, ScaleY, ScaleZ;
        public float InitPx, InitPy, InitPz;
        public float InitQx, InitQy, InitQz, InitQw;
        public float EndOx, EndOy, EndOz;
        public float Damp, Elast, Stiff, Inert, Radius;
        public Matrix4x4 FbMat;
        public Vector3 FbPos;
        public byte Mode, P0, P1, P2;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgGarmentParams
    {
        public float Margin, Strength, DeltaTime;
        public float DrapeSlack, StuckDepth, StuckSeconds, RecoveryCooldown;
        public float MaxContactCorrection, MaxSweepCorrection, MaxSurfaceExtra, HemSmoothing, ReferenceJump;
        public int Steps, Iterations, Substeps;
        public int SideFrameCount, TorsoCount, BodyColliderTotal;
        public byte Reset, Drape, Hang, AllowDeficit, OneSide, HeldRelax;
        public byte Settle, NodeCollision, PanelCollision, ParentSide, UseSides, UseBending, UseSeams, UseSurfaceExtra;
        public byte P0, P1;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 8)]
    internal struct SgGarmentOut
    {
        public int Contacts;
        public int SolverRecoveries;
        public int GarmentRecoveries;
        public int Draped;
        public int ForceReset;
        public float StuckTime;
        public float RecoveryCooldown;
        public int Pad;
        public double LayMs;
        public double PortMs;
        public double SolveMs;
    }

    internal static class NativeAccel
    {
        const uint PF_AVX2_INSTRUCTIONS_AVAILABLE = 40;

        [SuppressUnmanagedCodeSecurity]
        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        static extern IntPtr LoadLibraryW(string lpLibFileName);

        [SuppressUnmanagedCodeSecurity]
        [DllImport("kernel32.dll", SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        static extern bool FreeLibrary(IntPtr hModule);

        [SuppressUnmanagedCodeSecurity]
        [DllImport("kernel32.dll", CharSet = CharSet.Ansi, ExactSpelling = true, SetLastError = true)]
        static extern IntPtr GetProcAddress(IntPtr hModule, string procName);

        [SuppressUnmanagedCodeSecurity]
        [DllImport("kernel32.dll")]
        [return: MarshalAs(UnmanagedType.Bool)]
        static extern bool IsProcessorFeaturePresent(uint processorFeature);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate int FnInit(int workers, int spinIters);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnShutdown();

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnSetSmoothMode(int mode);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate IntPtr FnBodyCreate(
            int boneCount, IntPtr bodyBind16, int pelvis,
            int bodyCount, IntPtr bb, IntPtr bw, IntPtr wc,
            IntPtr bx, IntPtr by, IntPtr bz,
            IntPtr bnx, IntPtr bny, IntPtr bnz,
            int limbCount);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnBodyDestroy(IntPtr handle);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnBodyPrepare(
            IntPtr handle,
            int usedCount, IntPtr usedIdx, IntPtr worldMats16,
            int limbCount, IntPtr limbsIn,
            float gapSkin, float frameMargin, float frameKeep, float frameMost, float frameInsideThreshSq,
            int spread, int cover, int fast);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnBodyCompute(IntPtr handle);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnBodyGetStats(IntPtr handle, out int under, out float deepest);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate IntPtr FnClothCreate(
            IntPtr bodyHandle, int boneCount, IntPtr bind16,
            int count, IntPtr bIdx, IntPtr w, IntPtr wc,
            IntPtr rx, IntPtr ry, IntPtr rz,
            IntPtr ox, IntPtr oy, IntPtr oz,
            IntPtr gap, IntPtr start, int nearCount, IntPtr nearIdx, IntPtr invDeg,
            int primCount, IntPtr primA, IntPtr primB, IntPtr primC, IntPtr primType,
            int vertCount, IntPtr pointOf, IntPtr rest3);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnClothDestroy(IntPtr handle);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnClothPrepare(IntPtr handle, int usedCount, IntPtr usedIdx, IntPtr worldMats16, IntPtr output3);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate int FnClothNeedUpload(IntPtr handle);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnClothRunBatch(int clothCount, IntPtr clothHandles, int keepWarmAfter, IntPtr outTimings);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate IntPtr FnGarmentCreate(
            int nodeCount, IntPtr parents, IntPtr localParents, IntPtr rootOf,
            IntPtr surfaceNodes, IntPtr nodeHasTransform,
            int linkCount, IntPtr links,
            int panelCount, IntPtr panels,
            int hemCount, IntPtr hemRing,
            int sideCount, IntPtr sides,
            int colliderCount, IntPtr isNativeCol, IntPtr isLocalPatch,
            int chainCount, IntPtr chains);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnGarmentDestroy(IntPtr handle);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnGarmentSyncIn(
            IntPtr handle, IntPtr held, IntPtr lastCaps, IntPtr hasLast,
            IntPtr lastRef, int hasLastRef, int forceReset, float stuckTime, float recoveryCooldown,
            int solverRec, int garmentRec);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnGarmentPrepare(
            IntPtr handle, IntPtr gParams, IntPtr chainsIn, IntPtr nodesIn,
            IntPtr drapeCaps, IntPtr torsoCaps, IntPtr sideRots4, IntPtr bodyCols);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnGarmentReadOut(
            IntPtr handle, IntPtr gOut, IntPtr outPos, IntPtr outPrev, IntPtr outHeld,
            IntPtr outDeficit, IntPtr outOutward, int wantDrape);

        [SuppressUnmanagedCodeSecurity, UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate void FnRunPhase2(int garmentCount, IntPtr garments, int bodyCount, IntPtr bodies, int keepWarmAfter);

        static IntPtr module;
        static FnInit fnInit;
        static FnShutdown fnShutdown;
        static FnSetSmoothMode fnSetSmoothMode;
        static FnBodyCreate fnBodyCreate;
        static FnBodyDestroy fnBodyDestroy;
        static FnBodyPrepare fnBodyPrepare;
        static FnBodyCompute fnBodyCompute;
        static FnBodyGetStats fnBodyGetStats;
        static FnClothCreate fnClothCreate;
        static FnClothDestroy fnClothDestroy;
        static FnClothPrepare fnClothPrepare;
        static FnClothNeedUpload fnClothNeedUpload;
        static FnClothRunBatch fnClothRunBatch;
        static FnGarmentCreate fnGarmentCreate;
        static FnGarmentDestroy fnGarmentDestroy;
        static FnGarmentSyncIn fnGarmentSyncIn;
        static FnGarmentPrepare fnGarmentPrepare;
        static FnGarmentReadOut fnGarmentReadOut;
        static FnRunPhase2 fnRunPhase2;

        public static bool Available { get; private set; }
        public static int ThreadCount { get; private set; }
        public static string LoadedPath { get; private set; }
        public static string LoadError { get; private set; }

        static T Bind<T>(string name) where T : class
        {
            IntPtr p = GetProcAddress(module, name);
            if (p == IntPtr.Zero) throw new EntryPointNotFoundException(name);
            return (T)(object)Marshal.GetDelegateForFunctionPointer(p, typeof(T));
        }

        public static bool TryInit(int workers, int spinIters)
        {
            if (Available) return true;
            LoadedPath = null;
            LoadError = null;
            if (IntPtr.Size != 8) { LoadError = "not 64-bit"; return false; }
            try
            {
                if (!IsProcessorFeaturePresent(PF_AVX2_INSTRUCTIONS_AVAILABLE))
                {
                    LoadError = "CPU lacks AVX2";
                    return false;
                }
                string candidate = Environment.GetEnvironmentVariable("SKIRTGUARD_NATIVE_DLL");
                if (string.IsNullOrEmpty(candidate) || !File.Exists(candidate))
                {
                    string loc = typeof(Plugin).Assembly.Location;
                    string dir = !string.IsNullOrEmpty(loc) ? Path.GetDirectoryName(loc) : null;
                    if (!string.IsNullOrEmpty(dir))
                        candidate = Path.Combine(dir, "SkirtGuardNative.dll");
                }
#if KKS
                if (string.IsNullOrEmpty(candidate) || !File.Exists(candidate))
                {
                    string gamePlugins = Path.Combine(BepInEx.Paths.PluginPath, "KKS_SkirtGuard");
                    string p2 = Path.Combine(gamePlugins, "SkirtGuardNative.dll");
                    if (File.Exists(p2)) candidate = p2;
                }
#elif !COM3D2
                if (string.IsNullOrEmpty(candidate) || !File.Exists(candidate))
                {
                    string gamePlugins = Path.Combine(BepInEx.Paths.PluginPath, "KK_SkirtGuard");
                    string p2 = Path.Combine(gamePlugins, "SkirtGuardNative.dll");
                    if (File.Exists(p2)) candidate = p2;
                }
#endif
                if (string.IsNullOrEmpty(candidate) || !File.Exists(candidate))
                {
                    LoadError = "SkirtGuardNative.dll not found";
                    return false;
                }
                module = LoadLibraryW(candidate);
                if (module == IntPtr.Zero)
                {
                    LoadError = "LoadLibraryW failed (" + Marshal.GetLastWin32Error() + ")";
                    return false;
                }
                fnInit = Bind<FnInit>("sg_init");
                fnShutdown = Bind<FnShutdown>("sg_shutdown");
                fnSetSmoothMode = Bind<FnSetSmoothMode>("sg_set_smooth_mode");
                fnBodyCreate = Bind<FnBodyCreate>("sg_body_create");
                fnBodyDestroy = Bind<FnBodyDestroy>("sg_body_destroy");
                fnBodyPrepare = Bind<FnBodyPrepare>("sg_body_prepare");
                fnBodyCompute = Bind<FnBodyCompute>("sg_body_compute");
                fnBodyGetStats = Bind<FnBodyGetStats>("sg_body_get_stats");
                fnClothCreate = Bind<FnClothCreate>("sg_cloth_create");
                fnClothDestroy = Bind<FnClothDestroy>("sg_cloth_destroy");
                fnClothPrepare = Bind<FnClothPrepare>("sg_cloth_prepare");
                fnClothNeedUpload = Bind<FnClothNeedUpload>("sg_cloth_need_upload");
                fnClothRunBatch = Bind<FnClothRunBatch>("sg_cloth_run_batch");
                fnGarmentCreate = Bind<FnGarmentCreate>("sg_garment_create");
                fnGarmentDestroy = Bind<FnGarmentDestroy>("sg_garment_destroy");
                fnGarmentSyncIn = Bind<FnGarmentSyncIn>("sg_garment_sync_in");
                fnGarmentPrepare = Bind<FnGarmentPrepare>("sg_garment_prepare");
                fnGarmentReadOut = Bind<FnGarmentReadOut>("sg_garment_read_out");
                fnRunPhase2 = Bind<FnRunPhase2>("sg_run_phase2");
                ThreadCount = fnInit(workers, spinIters);
                LoadedPath = candidate;
                Available = true;
                return true;
            }
            catch (Exception e)
            {
                LoadError = e.Message;
                Shutdown();
                return false;
            }
        }

        public static int Reinit(int workers, int spinIters)
        {
            if (!Available || fnInit == null) return 0;
            ThreadCount = fnInit(workers, spinIters);
            return ThreadCount;
        }

        public static void SetSmoothMode(int mode)
        {
            if (Available && fnSetSmoothMode != null) fnSetSmoothMode(mode);
        }

        public static void Shutdown()
        {
            Available = false;
            ThreadCount = 0;
            if (fnShutdown != null)
            {
                try { fnShutdown(); } catch { }
            }
            fnInit = null; fnShutdown = null; fnSetSmoothMode = null;
            fnBodyCreate = null; fnBodyDestroy = null; fnBodyPrepare = null; fnBodyCompute = null; fnBodyGetStats = null;
            fnClothCreate = null; fnClothDestroy = null; fnClothPrepare = null; fnClothNeedUpload = null; fnClothRunBatch = null;
            fnGarmentCreate = null; fnGarmentDestroy = null; fnGarmentSyncIn = null; fnGarmentPrepare = null; fnGarmentReadOut = null; fnRunPhase2 = null;
            // Keep the native DLL mapped until process exit (all worker threads are already joined by sg_shutdown)
            // to avoid Windows loader-lock edge cases when hot-unloading inside Unity/Mono.
            module = IntPtr.Zero;
        }

        public static unsafe IntPtr BodyCreate(
            Matrix4x4[] bodyBind, int pelvis, int bodyCount,
            int[] bb, float[] bw, byte[] wc,
            float[] bx, float[] by, float[] bz,
            float[] bnx, float[] bny, float[] bnz, int limbCount)
        {
            if (!Available || bodyCount <= 0 || bodyBind.Length == 0) return IntPtr.Zero;
            fixed (Matrix4x4* pBind = bodyBind)
            fixed (int* pBb = bb)
            fixed (float* pBw = bw, pBx = bx, pBy = by, pBz = bz, pBnx = bnx, pBny = bny, pBnz = bnz)
            fixed (byte* pWc = wc)
            {
                return fnBodyCreate(bodyBind.Length, (IntPtr)pBind, pelvis, bodyCount,
                    (IntPtr)pBb, (IntPtr)pBw, (IntPtr)pWc,
                    (IntPtr)pBx, (IntPtr)pBy, (IntPtr)pBz,
                    (IntPtr)pBnx, (IntPtr)pBny, (IntPtr)pBnz, limbCount);
            }
        }

        public static void BodyDestroy(IntPtr handle)
        {
            if (handle != IntPtr.Zero && fnBodyDestroy != null) fnBodyDestroy(handle);
        }

        public static unsafe void BodyPrepare(
            IntPtr handle, int usedCount, int[] usedIdx, Matrix4x4[] worldMats,
            int limbCount, SgLimbInput[] limbs,
            float gapSkin, float frameMargin, float frameKeep, float frameMost, float frameInsideThreshSq,
            int spread, bool cover, bool fast)
        {
            fixed (int* pIdx = usedIdx)
            fixed (Matrix4x4* pWorld = worldMats)
            fixed (SgLimbInput* pLimbs = limbs)
            {
                fnBodyPrepare(handle, usedCount, (IntPtr)pIdx, (IntPtr)pWorld,
                    limbCount, (IntPtr)pLimbs,
                    gapSkin, frameMargin, frameKeep, frameMost, frameInsideThreshSq,
                    spread, cover ? 1 : 0, fast ? 1 : 0);
            }
        }

        public static void BodyCompute(IntPtr handle)
        {
            fnBodyCompute(handle);
        }

        public static void BodyGetStats(IntPtr handle, out int under, out float deepest)
        {
            fnBodyGetStats(handle, out under, out deepest);
        }

        public static unsafe IntPtr ClothCreate(
            IntPtr bodyHandle, Matrix4x4[] bind, int count,
            int[] bIdx, float[] w, byte[] wc,
            float[] rx, float[] ry, float[] rz,
            float[] ox, float[] oy, float[] oz,
            float[] gap, int[] start, int[] nearIdx, float[] invDeg,
            int primCount, int[] primA, int[] primB, int[] primC, byte[] primType,
            int[] pointOf, Vector3[] rest)
        {
            if (!Available || bodyHandle == IntPtr.Zero || count <= 0 || bind.Length == 0 || rest.Length == 0) return IntPtr.Zero;
            fixed (Matrix4x4* pBind = bind)
            fixed (int* pB = bIdx, pStart = start, pNear = nearIdx, pPa = primA, pPb = primB, pPc = primC, pPo = pointOf)
            fixed (float* pW = w, pRx = rx, pRy = ry, pRz = rz, pOx = ox, pOy = oy, pOz = oz, pGap = gap, pInv = invDeg)
            fixed (byte* pWc = wc, pPt = primType)
            fixed (Vector3* pRest = rest)
            {
                return fnClothCreate(bodyHandle, bind.Length, (IntPtr)pBind, count,
                    (IntPtr)pB, (IntPtr)pW, (IntPtr)pWc,
                    (IntPtr)pRx, (IntPtr)pRy, (IntPtr)pRz,
                    (IntPtr)pOx, (IntPtr)pOy, (IntPtr)pOz,
                    (IntPtr)pGap, (IntPtr)pStart, nearIdx.Length, (IntPtr)pNear, (IntPtr)pInv,
                    primCount, (IntPtr)pPa, (IntPtr)pPb, (IntPtr)pPc, (IntPtr)pPt,
                    rest.Length, (IntPtr)pPo, (IntPtr)pRest);
            }
        }

        public static void ClothDestroy(IntPtr handle)
        {
            if (handle != IntPtr.Zero && fnClothDestroy != null) fnClothDestroy(handle);
        }

        public static void ClothPrepare(IntPtr handle, int usedCount, IntPtr usedIdxPtr, IntPtr worldMatsPtr, IntPtr outputPtr)
        {
            fnClothPrepare(handle, usedCount, usedIdxPtr, worldMatsPtr, outputPtr);
        }

        public static bool ClothNeedUpload(IntPtr handle)
        {
            return fnClothNeedUpload(handle) != 0;
        }

        public static unsafe void ClothRunBatch(IntPtr[] handles, int count, bool keepWarmAfter, out SgBatchTimings timings)
        {
            timings = new SgBatchTimings();
            fixed (IntPtr* pHandles = handles)
            fixed (SgBatchTimings* pTimings = &timings)
            {
                fnClothRunBatch(count, (IntPtr)pHandles, keepWarmAfter ? 1 : 0, (IntPtr)pTimings);
            }
        }

        public static unsafe IntPtr GarmentCreate(
            int[] parents, int[] localParents, int[] rootOf, byte[] surfaceNodes, byte[] nodeHasTransform,
            SgLink[] links, SgPanel[] panels, SgHem[] hemRing, SgSideStatic[] sides,
            byte[] isNativeCol, byte[] isLocalPatch, SgChainStatic[] chains)
        {
            if (!Available || parents.Length == 0) return IntPtr.Zero;
            fixed (int* pPar = parents, pLPar = localParents, pRoot = rootOf)
            fixed (byte* pSurf = surfaceNodes, pHasT = nodeHasTransform, pNat = isNativeCol, pLoc = isLocalPatch)
            fixed (SgLink* pLk = links)
            fixed (SgPanel* pPan = panels)
            fixed (SgHem* pHem = hemRing)
            fixed (SgSideStatic* pSide = sides)
            fixed (SgChainStatic* pCh = chains)
            {
                return fnGarmentCreate(parents.Length, (IntPtr)pPar, (IntPtr)pLPar, (IntPtr)pRoot,
                    (IntPtr)pSurf, (IntPtr)pHasT,
                    links.Length, (IntPtr)pLk, panels.Length, (IntPtr)pPan,
                    hemRing.Length, (IntPtr)pHem, sides.Length, (IntPtr)pSide,
                    isNativeCol.Length, (IntPtr)pNat, (IntPtr)pLoc,
                    chains.Length, (IntPtr)pCh);
            }
        }

        public static void GarmentDestroy(IntPtr handle)
        {
            if (handle != IntPtr.Zero && fnGarmentDestroy != null) fnGarmentDestroy(handle);
        }

        public static unsafe void GarmentSyncIn(
            IntPtr handle, byte[] held, SgCapsuleIn[] lastCaps, byte[] hasLast,
            Core.V3[] lastRef, bool hasLastRef, bool forceReset, float stuckTime, float recoveryCooldown,
            int solverRec, int garmentRec)
        {
            fixed (byte* pHeld = held, pHasL = hasLast)
            fixed (SgCapsuleIn* pCaps = lastCaps)
            fixed (Core.V3* pRef = lastRef)
            {
                fnGarmentSyncIn(handle, (IntPtr)pHeld, (IntPtr)pCaps, (IntPtr)pHasL,
                    (IntPtr)pRef, hasLastRef ? 1 : 0, forceReset ? 1 : 0, stuckTime, recoveryCooldown,
                    solverRec, garmentRec);
            }
        }

        public static unsafe void GarmentPrepare(
            IntPtr handle, ref SgGarmentParams gParams, SgChainFrame[] chainsIn, SgNodeFrame[] nodesIn,
            SgCapsuleIn[] drapeCaps, SgCapsuleIn[] torsoCaps, Quaternion[] sideRots, SgBodyCollider[] bodyCols)
        {
            fixed (SgGarmentParams* pP = &gParams)
            fixed (SgChainFrame* pCh = chainsIn)
            fixed (SgNodeFrame* pNd = nodesIn)
            fixed (SgCapsuleIn* pDc = drapeCaps, pTc = torsoCaps)
            fixed (Quaternion* pSr = sideRots)
            fixed (SgBodyCollider* pBc = bodyCols)
            {
                fnGarmentPrepare(handle, (IntPtr)pP, (IntPtr)pCh, (IntPtr)pNd,
                    (IntPtr)pDc, (IntPtr)pTc, (IntPtr)pSr, (IntPtr)pBc);
            }
        }

        public static unsafe void GarmentReadOut(
            IntPtr handle, out SgGarmentOut gOut, float[] outPos, float[] outPrev, byte[] outHeld,
            float[] outDeficit, Core.V3[] outOutward, bool wantDrape)
        {
            gOut = new SgGarmentOut();
            fixed (SgGarmentOut* pOut = &gOut)
            fixed (float* pPos = outPos, pPrev = outPrev, pDef = outDeficit)
            fixed (byte* pHeld = outHeld)
            fixed (Core.V3* pOw = outOutward)
            {
                fnGarmentReadOut(handle, (IntPtr)pOut, (IntPtr)pPos, (IntPtr)pPrev, (IntPtr)pHeld,
                    (IntPtr)pDef, (IntPtr)pOw, wantDrape ? 1 : 0);
            }
        }

        public static unsafe void RunPhase2(IntPtr[] garments, int gCount, IntPtr[] bodies, int bCount, bool keepWarmAfter)
        {
            fixed (IntPtr* pG = garments, pB = bodies)
            {
                fnRunPhase2(gCount, (IntPtr)pG, bCount, (IntPtr)pB, keepWarmAfter ? 1 : 0);
            }
        }
    }
}
