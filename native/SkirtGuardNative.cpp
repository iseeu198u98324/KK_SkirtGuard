#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#undef near
#undef far
#include <immintrin.h>
#include <intrin.h>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#pragma pack(push, 8)
struct SgLimbInput {
    int32_t bone;
    int32_t hip;
    float pax, pay, paz;
    float ax, ay, az;
    float invLenSq;
    float radius[8];
};

struct SgBatchTimings {
    double skinCarryMs;
    double pushMs;
    double midMs;
    double midAppMs;
    double smoothMs;
    double writeMs;
    int32_t pushChunks;
    int32_t midChunks;
    int32_t smoothChunks;
    int32_t rounds;
    int32_t midHits;
    int32_t _pad;
};
#pragma pack(pop)

static constexpr float kCell = 0.025f;
static constexpr float kInvCell = 1.0f / kCell;
static constexpr float kCellSq = kCell * kCell;
static constexpr float kReach = 0.05f;
static constexpr float kMaxSkinBack = 0.03f;
static constexpr float kMaxWorldDisp = 0.20f;
static constexpr float kMaxMidShift = 0.06f;

static constexpr int kSkinChunkSize = 256;
static constexpr int kPushChunkSize = 256;
static constexpr int kMidChunkSize = 512;
static constexpr int kSmoothChunkSize = 256;
static constexpr int kWriteChunkSize = 256;

static double g_qpcToMs = 0.0;
static inline int64_t qpc_now() {
    LARGE_INTEGER li;
    QueryPerformanceCounter(&li);
    return li.QuadPart;
}

#include "sg_garment.inl"

// Column-major 4x4 A * B -> row-major 3x4 out (matches Unity Matrix4x4.op_Multiply + Flat).
static inline void mul4x4_cm_to_3x4_rm(const float* __restrict a, const float* __restrict b, float* __restrict out) {
    // M(r, c) = m[c * 4 + r]
    const float a00 = a[0], a10 = a[1], a20 = a[2];
    const float a01 = a[4], a11 = a[5], a21 = a[6];
    const float a02 = a[8], a12 = a[9], a22 = a[10];
    const float a03 = a[12], a13 = a[13], a23 = a[14];
    for (int c = 0; c < 4; c++) {
        const float b0 = b[c * 4 + 0];
        const float b1 = b[c * 4 + 1];
        const float b2 = b[c * 4 + 2];
        const float b3 = b[c * 4 + 3];
        out[0 * 4 + c] = a00 * b0 + a01 * b1 + a02 * b2 + a03 * b3;
        out[1 * 4 + c] = a10 * b0 + a11 * b1 + a12 * b2 + a13 * b3;
        out[2 * 4 + c] = a20 * b0 + a21 * b1 + a22 * b2 + a23 * b3;
    }
}

struct SgLimb {
    int32_t bone;
    int32_t hip;
    float pax, pay, paz;
    float ax, ay, az;
    float invLenSq;
    float s00, s01, s02, s10, s11, s12, s20, s21, s22;
    float radius[8];
};

struct SgBody {
    int32_t boneCount = 0;
    int32_t bodyCount = 0;
    int32_t pelvis = 0;
    int32_t limbCount = 0;

    std::vector<float> bodyBind; // boneCount * 16 (column-major)
    std::vector<float> bodyFlat; // boneCount * 12 (row-major 3x4)
    std::vector<int32_t> bb;     // bodyCount * 4
    std::vector<float> bw;       // bodyCount * 4
    std::vector<uint8_t> wc;     // bodyCount
    std::vector<float> bx, by, bz, bnx, bny, bnz;

    // Per-frame outputs
    std::vector<float> wx, wy, wz, wnx, wny, wnz;
    std::vector<int32_t> cellOf;
    std::vector<int32_t> cellStart;
    // Grid-sorted SoA body points (exact intra-cell order matching C# reverse copy)
    std::vector<float> gxA, gyA, gzA, gnxA, gnyA, gnzA;
    float minX = 0, minY = 0, minZ = 0, maxX = 0, maxY = 0, maxZ = 0;
    int32_t gx = 0, gy = 0, gz = 0;
    float hip00 = 1, hip01 = 0, hip02 = 0, hip10 = 0, hip11 = 1, hip12 = 0, hip20 = 0, hip21 = 0, hip22 = 1;
    std::vector<SgLimb> limbs;

    // Per-frame tuning
    float gapSkin = 0.004f;
    float frameMargin = 0.004f;
    float frameKeep = 0.9f;
    float frameMost = 0.008f;
    float frameInsideThreshSq = 1.0f;
    int32_t spread = 10;
    int32_t cover = 1;
    int32_t fast = 0;

    // Frame stats
    int32_t under = 0;
    float deepest = 0.0f;
    int32_t prepared = 0;
};

struct SgCloth {
    SgBody* owner = nullptr;
    int32_t boneCount = 0;
    int32_t count = 0;
    int32_t vertCount = 0;
    int32_t primCount = 0;

    std::vector<float> bind;     // boneCount * 16 (column-major)
    std::vector<float> skin;     // boneCount * 12 (row-major 3x4)
    std::vector<int32_t> b;      // count * 4
    std::vector<float> w;        // count * 4
    std::vector<uint8_t> wc;     // count
    std::vector<float> rx, ry, rz, ox, oy, oz, gap, invDeg;
    std::vector<int32_t> start, nearIdx;
    std::vector<int32_t> primA, primB, primC;
    std::vector<uint8_t> primType;
    std::vector<int32_t> pointOf; // vertCount
    std::vector<float> rest;      // vertCount * 3

    // Per-frame mutable scratch (pointer-swapped directly)
    std::vector<float> m; // count * 9
    std::vector<float> px, py, pz, wx, wy, wz;
    std::vector<float> bufDx, bufDy, bufDz, bufTx, bufTy, bufTz, bufHx, bufHy, bufHz;
    // Aligned float4 scratch for SSE L1-resident Smooth (padded +16 bytes for manual 16-byte align).
    std::vector<float> smD4Raw, smT4Raw, smN4Raw;
    float *dx = nullptr, *dy = nullptr, *dz = nullptr;
    float *tx = nullptr, *ty = nullptr, *tz = nullptr;
    float *hx = nullptr, *hy = nullptr, *hz = nullptr;
    std::vector<float> nx, ny, nz, need, sx, sy, sz, high;
    std::vector<float> lastPushX, lastPushY, lastPushZ;
    std::vector<float> lastMidX, lastMidY, lastMidZ;
    std::vector<int32_t> wrap;
    std::vector<uint8_t> held, roundFlag, lastHit, ptChanged, primLastHit;
    std::vector<uint32_t> midTouchStamp;
    uint32_t curTouchStamp = 0;

    // Pinned managed buffers for this frame
    const float* frameWorldMats = nullptr; // usedCount * 16
    const int32_t* frameWorldIdx = nullptr; // usedCount
    int32_t frameWorldCount = 0;
    float* frameOutput = nullptr; // vertCount * 3

    // Frame state
    int32_t moved = 0;
    int32_t anyWrap = 0;
    int32_t anyMoved = 0;
    int32_t roundActive = 0;
    int32_t roundHits = 0;
    int32_t needUpload = 0;
    int32_t active = 0;
    int32_t smoothRounds = 0;
};

struct SgMidHit {
    int32_t a, b, d, hit;
    float u, v, w, invNorm, by;
    uint8_t isTri;
};

// ---------------- Persistent low-latency Win32 worker pool ----------------
namespace {
using TaskFn = void(*)(int32_t idx, void* ctx);

struct alignas(64) WorkerSlot {
    std::atomic<int32_t> sleeping{1};
    HANDLE wakeEvent = nullptr;
    HANDLE thread = nullptr;
    int32_t id = 0;
};

struct NativePool {
    static constexpr int kMaxWorkers = 31;
    WorkerSlot slots[kMaxWorkers];
    int32_t workerCount = 0;
    int32_t spinIters = 10000;
    HANDLE doneEvent = nullptr;

    alignas(64) std::atomic<int32_t> generation{0};
    alignas(64) std::atomic<int32_t> nextIndex{-1};
    alignas(64) std::atomic<int32_t> remaining{0};
    alignas(64) std::atomic<int32_t> mainWaiting{0};
    alignas(64) std::atomic<int32_t> activeLimit{0};
    alignas(64) std::atomic<int32_t> keepWarm{0};
    alignas(64) std::atomic<int32_t> disposed{0};
    TaskFn curFn = nullptr;
    void* curCtx = nullptr;
    int32_t curCount = 0;

    static DWORD WINAPI worker_entry(LPVOID arg) {
        NativePool* pool = reinterpret_cast<NativePool*>(reinterpret_cast<uintptr_t>(arg) & ~uintptr_t(63));
        int32_t id = static_cast<int32_t>(reinterpret_cast<uintptr_t>(arg) & 63);
        pool->worker_loop(id);
        return 0;
    }

    void drain() {
        TaskFn fn = curFn;
        void* ctx = curCtx;
        int32_t total = curCount;
        for (;;) {
            int32_t idx = nextIndex.fetch_add(1, std::memory_order_relaxed) + 1;
            if (idx >= total) break;
            fn(idx, ctx);
        }
    }

    void worker_loop(int32_t id) {
        WorkerSlot& slot = slots[id];
        int32_t seen = 0;
        for (;;) {
            int32_t spins = 0;
            for (;;) {
                if (disposed.load(std::memory_order_acquire)) return;
                int32_t g = generation.load(std::memory_order_acquire);
                if (g != seen) {
                    seen = g;
                    if (id < activeLimit.load(std::memory_order_relaxed)) break;
                }
                if (keepWarm.load(std::memory_order_relaxed) && ++spins <= spinIters) {
                    _mm_pause();
                    continue;
                }
                slot.sleeping.store(1, std::memory_order_seq_cst);
                if (disposed.load(std::memory_order_acquire)) return;
                g = generation.load(std::memory_order_seq_cst);
                if (g != seen && id < activeLimit.load(std::memory_order_relaxed)) {
                    slot.sleeping.store(0, std::memory_order_relaxed);
                    seen = g;
                    break;
                }
                WaitForSingleObject(slot.wakeEvent, INFINITE);
                slot.sleeping.store(0, std::memory_order_relaxed);
                spins = 0;
            }
            drain();
            if (remaining.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                std::atomic_thread_fence(std::memory_order_seq_cst);
                if (mainWaiting.load(std::memory_order_relaxed) != 0) {
                    SetEvent(doneEvent);
                }
            }
        }
    }

    static int32_t detect_p_cores() {
        DWORD len = 0;
        GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &len);
        if (GetLastError() == ERROR_INSUFFICIENT_BUFFER && len > 0) {
            std::vector<uint8_t> buf(len);
            if (GetLogicalProcessorInformationEx(RelationProcessorCore, reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data()), &len)) {
                uint8_t maxEff = 0;
                for (DWORD off = 0; off < len; ) {
                    auto* info = reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data() + off);
                    if (info->Relationship == RelationProcessorCore && info->Processor.EfficiencyClass > maxEff)
                        maxEff = info->Processor.EfficiencyClass;
                    off += info->Size;
                }
                int32_t count = 0;
                for (DWORD off = 0; off < len; ) {
                    auto* info = reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data() + off);
                    if (info->Relationship == RelationProcessorCore && info->Processor.EfficiencyClass == maxEff)
                        count++;
                    off += info->Size;
                }
                if (count > 0) return count;
            }
        }
        SYSTEM_INFO si;
        GetSystemInfo(&si);
        int32_t n = static_cast<int32_t>(si.dwNumberOfProcessors);
        return n > 1 ? (n / 2 > 0 ? n / 2 : 1) : 1;
    }

    static void boost_worker_thread(HANDLE h) {
        if (!h) return;
        SetThreadPriority(h, THREAD_PRIORITY_ABOVE_NORMAL);
        HMODULE k32 = GetModuleHandleW(L"kernel32.dll");
        if (!k32) return;
        using FnSetThreadInfo = BOOL(WINAPI*)(HANDLE, int, LPVOID, DWORD);
        auto fn = reinterpret_cast<FnSetThreadInfo>(GetProcAddress(k32, "SetThreadInformation"));
        if (fn) {
            struct { ULONG Version; ULONG ControlMask; ULONG StateMask; } pt{1, 1, 0};
            fn(h, 3 /* ThreadPowerThrottling */, &pt, sizeof(pt));
        }
    }

    void init(int32_t workers, int32_t spin) {
        shutdown();
        if (workers < 0) {
            int32_t pcores = detect_p_cores();
            if (pcores > 8) pcores = 8;
            workers = pcores > 1 ? pcores - 1 : 0;
        }
        if (workers > kMaxWorkers) workers = kMaxWorkers;
        spinIters = spin > 0 ? spin : 24000;
        disposed.store(0, std::memory_order_relaxed);
        generation.store(0, std::memory_order_relaxed);
        keepWarm.store(0, std::memory_order_relaxed);
        doneEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        workerCount = workers;
        for (int32_t i = 0; i < workers; i++) {
            slots[i].id = i;
            slots[i].sleeping.store(1, std::memory_order_relaxed);
            slots[i].wakeEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
            void* arg = reinterpret_cast<void*>(reinterpret_cast<uintptr_t>(this) | static_cast<uintptr_t>(i));
            slots[i].thread = CreateThread(nullptr, 0, worker_entry, arg, 0, nullptr);
            boost_worker_thread(slots[i].thread);
        }
    }

    void shutdown() {
        if (workerCount > 0) {
            keepWarm.store(0, std::memory_order_seq_cst);
            disposed.store(1, std::memory_order_seq_cst);
            generation.fetch_add(1, std::memory_order_seq_cst);
            for (int32_t i = 0; i < workerCount; i++) {
                if (slots[i].wakeEvent) SetEvent(slots[i].wakeEvent);
            }
            for (int32_t i = 0; i < workerCount; i++) {
                if (slots[i].thread) {
                    WaitForSingleObject(slots[i].thread, 2000);
                    CloseHandle(slots[i].thread);
                    slots[i].thread = nullptr;
                }
                if (slots[i].wakeEvent) {
                    CloseHandle(slots[i].wakeEvent);
                    slots[i].wakeEvent = nullptr;
                }
            }
            workerCount = 0;
        }
        if (doneEvent) {
            CloseHandle(doneEvent);
            doneEvent = nullptr;
        }
    }

    void run(int32_t count, TaskFn fn, void* ctx, bool expectMore) {
        if (count <= 0) return;
        if (count == 1 || workerCount == 0) {
            for (int32_t i = 0; i < count; i++) fn(i, ctx);
            return;
        }
        int32_t active = count - 1;
        if (active > workerCount) active = workerCount;
        curFn = fn;
        curCtx = ctx;
        curCount = count;
        nextIndex.store(-1, std::memory_order_relaxed);
        activeLimit.store(active, std::memory_order_relaxed);
        keepWarm.store(expectMore ? 1 : 0, std::memory_order_relaxed);
        remaining.store(active, std::memory_order_relaxed);
        mainWaiting.store(0, std::memory_order_relaxed);
        generation.fetch_add(1, std::memory_order_seq_cst);
        for (int32_t i = 0; i < active; i++) {
            if (slots[i].sleeping.load(std::memory_order_seq_cst) != 0) {
                SetEvent(slots[i].wakeEvent);
            }
        }
        drain();
        int32_t spins = 0;
        while (remaining.load(std::memory_order_acquire) > 0) {
            if (++spins <= 40000) {
                _mm_pause();
                continue;
            }
            mainWaiting.store(1, std::memory_order_seq_cst);
            if (remaining.load(std::memory_order_seq_cst) <= 0) {
                mainWaiting.store(0, std::memory_order_relaxed);
                break;
            }
            WaitForSingleObject(doneEvent, INFINITE);
            mainWaiting.store(0, std::memory_order_relaxed);
        }
    }
};

alignas(64) NativePool g_pool;

// ---------------- Exact AVX2 spatial grid queries ----------------
static inline void scan_span_avx2(
    int32_t s, int32_t e,
    const float* __restrict gxA, const float* __restrict gyA, const float* __restrict gzA,
    const float* __restrict gnxA, const float* __restrict gnyA, const float* __restrict gnzA,
    float x, float y, float z, float sx, float sy, float sz,
    float& best, int32_t& hit)
{
    if (e - s >= 8) {
        const __m256 vx = _mm256_set1_ps(x);
        const __m256 vy = _mm256_set1_ps(y);
        const __m256 vz = _mm256_set1_ps(z);
        const __m256 vsx = _mm256_set1_ps(sx);
        const __m256 vsy = _mm256_set1_ps(sy);
        const __m256 vsz = _mm256_set1_ps(sz);
        const __m256 vneg = _mm256_set1_ps(-0.15f);
        __m256 vbest = _mm256_set1_ps(best);
        for (; s + 8 <= e; s += 8) {
            __m256 dx = _mm256_sub_ps(vx, _mm256_loadu_ps(gxA + s));
            __m256 dy = _mm256_sub_ps(vy, _mm256_loadu_ps(gyA + s));
            __m256 dz = _mm256_sub_ps(vz, _mm256_loadu_ps(gzA + s));
            __m256 q = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(dx, dx), _mm256_mul_ps(dy, dy)), _mm256_mul_ps(dz, dz));
            __m256 lt = _mm256_cmp_ps(q, vbest, _CMP_LT_OQ);
            if (_mm256_testz_ps(lt, lt)) continue;
            __m256 dot = _mm256_add_ps(
                _mm256_add_ps(_mm256_mul_ps(_mm256_loadu_ps(gnxA + s), vsx), _mm256_mul_ps(_mm256_loadu_ps(gnyA + s), vsy)),
                _mm256_mul_ps(_mm256_loadu_ps(gnzA + s), vsz));
            __m256 ok = _mm256_and_ps(lt, _mm256_cmp_ps(dot, vneg, _CMP_GE_OQ));
            int mask = _mm256_movemask_ps(ok);
            if (mask) {
                alignas(32) float qa[8];
                _mm256_store_ps(qa, q);
                unsigned long bit;
                while (_BitScanForward(&bit, static_cast<unsigned long>(mask))) {
                    mask &= mask - 1;
                    float qi = qa[bit];
                    if (qi < best) {
                        best = qi;
                        hit = s + static_cast<int32_t>(bit);
                    }
                }
                vbest = _mm256_set1_ps(best);
            }
        }
    }
    for (; s < e; s++) {
        float dx = x - gxA[s], dy = y - gyA[s], dz = z - gzA[s];
        float q = dx * dx + dy * dy + dz * dz;
        if (q >= best || gnxA[s] * sx + gnyA[s] * sy + gnzA[s] * sz < -0.15f) continue;
        best = q;
        hit = s;
    }
}

static inline bool skin_query(
    const SgBody& b, float x, float y, float z,
    float sx, float sy, float sz, int32_t rings, float initBest,
    int32_t& outHit, float& outHeight)
{
    outHit = -1;
    outHeight = 0.0f;
    const float fx = (x - b.minX) * kInvCell;
    int32_t ci = static_cast<int32_t>(fx); if (fx < static_cast<float>(ci)) ci--;
    const int32_t lgx = b.gx; if (ci < -rings || ci >= lgx + rings) return false;
    const float fy = (y - b.minY) * kInvCell;
    int32_t cj = static_cast<int32_t>(fy); if (fy < static_cast<float>(cj)) cj--;
    const int32_t lgy = b.gy; if (cj < -rings || cj >= lgy + rings) return false;
    const float fz = (z - b.minZ) * kInvCell;
    int32_t cl = static_cast<int32_t>(fz); if (fz < static_cast<float>(cl)) cl--;
    const int32_t lgz = b.gz; if (cl < -rings || cl >= lgz + rings) return false;

    const int32_t* __restrict cs = b.cellStart.data();
    const float* __restrict gxA = b.gxA.data();
    const float* __restrict gyA = b.gyA.data();
    const float* __restrict gzA = b.gzA.data();
    const float* __restrict gnxA = b.gnxA.data();
    const float* __restrict gnyA = b.gnyA.data();
    const float* __restrict gnzA = b.gnzA.data();

    float best = initBest;
    int32_t hit = -1;

    if (rings == 2) {
        int32_t r1i0 = ci > 0 ? ci - 1 : 0, r1i1 = ci + 1 < lgx ? ci + 1 : lgx - 1;
        int32_t r1j0 = cj > 0 ? cj - 1 : 0, r1j1 = cj + 1 < lgy ? cj + 1 : lgy - 1;
        int32_t r1l0 = cl > 0 ? cl - 1 : 0, r1l1 = cl + 1 < lgz ? cl + 1 : lgz - 1;
        if (r1i0 <= r1i1 && r1j0 <= r1j1 && r1l0 <= r1l1) {
            for (int32_t i = r1i0; i <= r1i1; i++) {
                int32_t iBase = i * lgy;
                for (int32_t j = r1j0; j <= r1j1; j++) {
                    int32_t row = (iBase + j) * lgz;
                    int32_t s = cs[row + r1l0], e = cs[row + r1l1 + 1];
                    if (s < e) scan_span_avx2(s, e, gxA, gyA, gzA, gnxA, gnyA, gnzA, x, y, z, sx, sy, sz, best, hit);
                }
            }
            if (hit >= 0 && best <= kCellSq) {
                outHit = hit;
                outHeight = (x - gxA[hit]) * gnxA[hit] + (y - gyA[hit]) * gnyA[hit] + (z - gzA[hit]) * gnzA[hit];
                return true;
            }
        }
    }

    int32_t i0 = ci - rings; if (i0 < 0) i0 = 0;
    int32_t i1 = ci + rings; if (i1 >= lgx) i1 = lgx - 1;
    int32_t j0 = cj - rings; if (j0 < 0) j0 = 0;
    int32_t j1 = cj + rings; if (j1 >= lgy) j1 = lgy - 1;
    int32_t l0 = cl - rings; if (l0 < 0) l0 = 0;
    int32_t l1 = cl + rings; if (l1 >= lgz) l1 = lgz - 1;
    for (int32_t i = i0; i <= i1; i++) {
        int32_t iBase = i * lgy;
        for (int32_t j = j0; j <= j1; j++) {
            int32_t row = (iBase + j) * lgz;
            int32_t s = cs[row + l0], e = cs[row + l1 + 1];
            if (s < e) scan_span_avx2(s, e, gxA, gyA, gzA, gnxA, gnyA, gnzA, x, y, z, sx, sy, sz, best, hit);
        }
    }
    if (hit < 0) return false;
    outHit = hit;
    outHeight = (x - gxA[hit]) * gnxA[hit] + (y - gyA[hit]) * gnyA[hit] + (z - gzA[hit]) * gnzA[hit];
    return true;
}

static inline bool outward_dir(const SgBody& b, const SgCloth& c, int32_t i, const SgLimb* m, float& sx, float& sy, float& sz) {
    float ox = c.ox[i], oy = c.oy[i], oz = c.oz[i];
    if (m) {
        sx = m->s00 * ox + m->s01 * oy + m->s02 * oz;
        sy = m->s10 * ox + m->s11 * oy + m->s12 * oz;
        sz = m->s20 * ox + m->s21 * oy + m->s22 * oz;
        float along = (sx * m->ax + sy * m->ay + sz * m->az) * m->invLenSq;
        sx -= m->ax * along; sy -= m->ay * along; sz -= m->az * along;
    } else {
        sx = b.hip00 * ox + b.hip01 * oy + b.hip02 * oz;
        sy = b.hip10 * ox + b.hip11 * oy + b.hip12 * oz;
        sz = b.hip20 * ox + b.hip21 * oy + b.hip22 * oz;
    }
    float lSq = sx * sx + sy * sy + sz * sz;
    if (lSq < 1e-10f) return false;
    float invL = 1.0f / std::sqrt(lSq);
    sx *= invL; sy *= invL; sz *= invL;
    return true;
}

static inline bool around_pt(const SgBody& b, SgCloth& c, int32_t i, float& tx, float& ty, float& tz) {
    tx = ty = tz = 0.0f;
    float x = c.px[i], y = c.py[i], z = c.pz[i];
    int32_t held = c.wrap[i];
    c.wrap[i] = 0;
    const int32_t lc = b.limbCount;
    const SgLimb* limbs = b.limbs.data();
    int32_t bestL = -1;
    float bestScore = 1e9f;
    float bestDx = 0.0f, bestDy = 0.0f, bestDz = 0.0f, bestThick = 0.0f, bestDSq = 0.0f;
    float bestSx = 0.0f, bestSy = 0.0f, bestSz = 0.0f, bestDot = 0.0f;
    for (int32_t l = 0; l < lc; l++) {
        bool mine = (held == l + 1);
        const SgLimb& m = limbs[l];
        float dx = x - m.pax, dy = y - m.pay, dz = z - m.paz;
        float t = (dx * m.ax + dy * m.ay + dz * m.az) * m.invLenSq;
        float from = m.hip ? (mine ? 0.12f : 0.2f) : (mine ? -0.2f : -0.14f);
        if (t < from || t > (mine ? 1.2f : 1.14f)) continue;
        dx -= m.ax * t; dy -= m.ay * t; dz -= m.az * t;
        int32_t slice = static_cast<int32_t>(t * 8.0f);
        if (slice < 0) slice = 0; else if (slice > 7) slice = 7;
        float thick = m.radius[slice];
        if (thick <= 1e-5f) continue;
        float dSq = dx * dx + dy * dy + dz * dz;
        float maxR = thick * (mine ? 1.25f : 1.02f);
        if (dSq > maxR * maxR) continue;
        float sx, sy, sz;
        if (!outward_dir(b, c, i, &m, sx, sy, sz)) continue;
        float dot = dx * sx + dy * sy + dz * sz;
        if (dot > thick * (mine ? 0.05f : -0.25f)) continue;
        float ratio = std::sqrt(dSq) / thick;
        float score = mine ? ratio * 0.85f : ratio;
        if (score < bestScore) {
            bestScore = score; bestL = l;
            bestDx = dx; bestDy = dy; bestDz = dz; bestThick = thick; bestDSq = dSq;
            bestSx = sx; bestSy = sy; bestSz = sz; bestDot = dot;
        }
    }
    if (bestL < 0) return false;
    float d = std::sqrt(bestDSq);
    float ux = bestDx - (bestDot < 0 ? 2.0f * bestDot * bestSx : 0.0f);
    float uy = bestDy - (bestDot < 0 ? 2.0f * bestDot * bestSy : 0.0f);
    float uz = bestDz - (bestDot < 0 ? 2.0f * bestDot * bestSz : 0.0f);
    float blend = d < bestThick ? d / bestThick : 1.0f;
    float ulSq = ux * ux + uy * uy + uz * uz;
    if (ulSq > 1e-12f) {
        float invU = blend / std::sqrt(ulSq);
        float ob = 1.0f - blend;
        ux = ux * invU + bestSx * ob; uy = uy * invU + bestSy * ob; uz = uz * invU + bestSz * ob;
    } else {
        ux = bestSx; uy = bestSy; uz = bestSz;
    }
    ulSq = ux * ux + uy * uy + uz * uz;
    if (ulSq < 1e-10f) { ux = bestSx; uy = bestSy; uz = bestSz; }
    else { float invU = 1.0f / std::sqrt(ulSq); ux *= invU; uy *= invU; uz *= invU; }
    float qx = x - bestDx + ux * bestThick, qy = y - bestDy + uy * bestThick, qz = z - bestDz + uz * bestThick;
    int32_t hit; float height;
    if (skin_query(b, qx, qy, qz, ux, uy, uz, 2, 1e9f, hit, height)) {
        float back = c.gap[i] + b.gapSkin - height;
        if (back > kMaxSkinBack) back = kMaxSkinBack; else if (back < -kMaxSkinBack) back = -kMaxSkinBack;
        qx += b.gnxA[hit] * back; qy += b.gnyA[hit] * back; qz += b.gnzA[hit] * back;
    }
    tx = qx - x; ty = qy - y; tz = qz - z;
    float maxD = bestThick * 2.1f + 0.02f;
    if (maxD > kMaxWorldDisp) maxD = kMaxWorldDisp;
    float tSq = tx * tx + ty * ty + tz * tz;
    if (tSq > maxD * maxD) { float sc = maxD / std::sqrt(tSq); tx *= sc; ty *= sc; tz *= sc; }
    c.wrap[i] = bestL + 1;
    return true;
}

static inline void shift_pt(const SgBody& b, SgCloth& c, int32_t i, int32_t hit, float by) {
    if (by > kMaxMidShift) by = kMaxMidShift; else if (by < 0.0f) return;
    float nx = b.gnxA[hit], ny = b.gnyA[hit], nz = b.gnzA[hit];
    float dx = c.dx[i] + nx * by, dy = c.dy[i] + ny * by, dz = c.dz[i] + nz * by;
    float dSq = dx * dx + dy * dy + dz * dz;
    if (dSq > kMaxWorldDisp * kMaxWorldDisp) { float sc = kMaxWorldDisp / std::sqrt(dSq); dx *= sc; dy *= sc; dz *= sc; }
    c.dx[i] = dx; c.dy[i] = dy; c.dz[i] = dz;
    c.wx[i] = c.px[i] + dx; c.wy[i] = c.py[i] + dy; c.wz[i] = c.pz[i] + dz;
    c.nx[i] = nx; c.ny[i] = ny; c.nz[i] = nz;
    c.held[i] = 1;
    c.need[i] = dx * nx + dy * ny + dz * nz;
}

// ---------------- Batch chunk structures ----------------
struct SkinChunk { SgCloth* c; int32_t s, e, anyWrap; };
struct PushChunk { SgCloth* c; int32_t s, e, hits, under; float deepest; };
struct MidChunk { SgCloth* c; int32_t s, e; std::vector<SgMidHit> hits; };
struct SmoothChunk { SgCloth* c; int32_t s, e; };
struct WriteChunk { SgCloth* c; int32_t s, e; };

struct BatchCtx {
    std::vector<SgCloth*> cloths;
    std::vector<SgCloth*> roundCloths;
    std::vector<SgCloth*> smoothCloths;
    std::vector<SkinChunk> skinChunks;
    std::vector<PushChunk> pushChunks;
    std::vector<MidChunk> midChunks;
    std::vector<SmoothChunk> smoothChunks;
    std::vector<WriteChunk> writeChunks;
    bool firstRound = true;
    int32_t smoothIter = 0;
    int32_t smoothMode = 1; // 0 = auto, 1 = per-cloth SSE (default, fastest), 2 = chunked
};
BatchCtx g_batch;

static void task_cloth_bones(int32_t i, void*) {
    SgCloth& c = *g_batch.cloths[i];
    const float* world = c.frameWorldMats;
    const int32_t* idx = c.frameWorldIdx;
    const float* bind = c.bind.data();
    float* skin = c.skin.data();
    int32_t n = c.frameWorldCount;
    for (int32_t u = 0; u < n; u++) {
        int32_t bi = idx[u];
        mul4x4_cm_to_3x4_rm(world + u * 16, bind + bi * 16, skin + bi * 12);
    }
}

static void task_skin_chunk(int32_t i, void*) {
    SkinChunk& ch = g_batch.skinChunks[i];
    SgCloth& c = *ch.c;
    const SgBody& body = *c.owner;
    const float* __restrict skin = c.skin.data();
    const float* __restrict W = c.w.data();
    const int32_t* __restrict B = c.b.data();
    const uint8_t* __restrict WC = c.wc.data();
    const float* __restrict Rx = c.rx.data();
    const float* __restrict Ry = c.ry.data();
    const float* __restrict Rz = c.rz.data();
    float* __restrict M = c.m.data();
    float* __restrict Px = c.px.data();
    float* __restrict Py = c.py.data();
    float* __restrict Pz = c.pz.data();
    for (int32_t k = ch.s; k < ch.e; k++) {
        float a, b, d, e, f, g, h, ii, j, tx, ty, tz;
        int32_t q = k * 4, wc = WC[k];
        if (wc == 1) {
            const float* sm = skin + B[q] * 12;
            a = sm[0]; b = sm[1]; d = sm[2]; tx = sm[3];
            e = sm[4]; f = sm[5]; g = sm[6]; ty = sm[7];
            h = sm[8]; ii = sm[9]; j = sm[10]; tz = sm[11];
        } else {
            a = b = d = e = f = g = h = ii = j = tx = ty = tz = 0.0f;
            for (int32_t end = q + wc; q < end; q++) {
                float w = W[q];
                const float* sm = skin + B[q] * 12;
                a += w * sm[0]; b += w * sm[1]; d += w * sm[2]; tx += w * sm[3];
                e += w * sm[4]; f += w * sm[5]; g += w * sm[6]; ty += w * sm[7];
                h += w * sm[8]; ii += w * sm[9]; j += w * sm[10]; tz += w * sm[11];
            }
        }
        float* mo = M + k * 9;
        mo[0] = a; mo[1] = b; mo[2] = d;
        mo[3] = e; mo[4] = f; mo[5] = g;
        mo[6] = h; mo[7] = ii; mo[8] = j;
        float x = Rx[k], y = Ry[k], z = Rz[k];
        Px[k] = a * x + b * y + d * z + tx;
        Py[k] = e * x + f * y + g * z + ty;
        Pz[k] = h * x + ii * y + j * z + tz;
    }
    int32_t anyW = 0;
    if (body.cover) {
        for (int32_t k = ch.s; k < ch.e; k++) {
            if (around_pt(body, c, k, c.tx[k], c.ty[k], c.tz[k])) anyW = 1;
            else c.wrap[k] = 0;
        }
    } else {
        std::memset(c.wrap.data() + ch.s, 0, static_cast<size_t>(ch.e - ch.s) * sizeof(int32_t));
    }
    ch.anyWrap = anyW;
}

static void task_carry_finish(int32_t ci, void*) {
    SgCloth& c = *g_batch.cloths[ci];
    const SgBody& body = *c.owner;
    const int32_t count = c.count;
    int32_t* __restrict wrap = c.wrap.data();
    const int32_t* __restrict start = c.start.data();
    const int32_t* __restrict nearIdx = c.nearIdx.data();
    uint8_t* __restrict roundFlag = c.roundFlag.data();
    if (c.anyWrap) {
        for (int32_t i = 0; i < count; i++) {
            if (wrap[i] == 0) continue;
            int32_t s = start[i], e = start[i + 1], with = 0, all = e - s;
            for (int32_t k = s; k < e; k++) if (wrap[nearIdx[k]] != 0) with++;
            if (with * 4 < all * (roundFlag[i] ? 1 : 2)) wrap[i] = -wrap[i];
        }
    }
    const bool moved = c.moved != 0;
    const float keep = body.frameKeep, most = body.frameMost, threshSq = body.frameInsideThreshSq, gapSkin = body.gapSkin;
    const float* __restrict hxA = c.hx;
    const float* __restrict hyA = c.hy;
    const float* __restrict hzA = c.hz;
    const float* __restrict tx = c.tx;
    const float* __restrict ty = c.ty;
    const float* __restrict tz = c.tz;
    const float* __restrict M = c.m.data();
    float* __restrict dx = c.dx;
    float* __restrict dy = c.dy;
    float* __restrict dz = c.dz;
    int32_t any = 0;
    for (int32_t i = 0; i < count; i++) {
        int32_t wi = wrap[i];
        if (wi < 0) wrap[i] = wi = 0;
        float x = 0.0f, y = 0.0f, z = 0.0f;
        if (moved) {
            float hx = hxA[i], hy = hyA[i], hz = hzA[i];
            if (hx != 0.0f || hy != 0.0f || hz != 0.0f) {
                int32_t o = i * 9;
                x = M[o] * hx + M[o + 1] * hy + M[o + 2] * hz;
                y = M[o + 3] * hx + M[o + 4] * hy + M[o + 5] * hz;
                z = M[o + 6] * hx + M[o + 7] * hy + M[o + 8] * hz;
                float lSq = x * x + y * y + z * z;
                if (lSq >= 1e-10f) {
                    float k = keep;
                    if (lSq > threshSq) {
                        float alt = 1.0f - most / std::sqrt(lSq);
                        if (alt > keep) {
                            if (wi > 0) k = alt;
                            else {
                                int32_t hit; float height;
                                if (skin_query(body, c.px[i], c.py[i], c.pz[i], 0, 0, 0, 2, 1e9f, hit, height) && height < gapSkin)
                                    k = alt;
                            }
                        }
                    }
                    x *= k; y *= k; z *= k;
                } else {
                    x = y = z = 0.0f;
                }
            }
        }
        if (wi > 0) {
            float f = roundFlag[i] ? 0.35f : 1.0f;
            x += (tx[i] - x) * f; y += (ty[i] - y) * f; z += (tz[i] - z) * f;
        }
        roundFlag[i] = wi > 0 ? 1 : 0;
        dx[i] = x; dy[i] = y; dz[i] = z;
        if (x != 0.0f || y != 0.0f || z != 0.0f) any = 1;
    }
    c.anyMoved = any;
    c.roundActive = 1;
}

static void task_push_chunk(int32_t ci, void*) {
    PushChunk& ch = g_batch.pushChunks[ci];
    SgCloth& c = *ch.c;
    const SgBody& body = *c.owner;
    const bool first = g_batch.firstRound;
    const float margin = body.frameMargin;
    const int32_t limbCount = body.limbCount;
    const SgLimb* limbs = body.limbs.data();
    const float bMinX = body.minX - kCell, bMinY = body.minY - kCell, bMinZ = body.minZ - kCell;
    const float bMaxX = body.maxX + kCell, bMaxY = body.maxY + kCell, bMaxZ = body.maxZ + kCell;
    const float oMinX = bMinX - 0.15f, oMinY = bMinY - 0.15f, oMinZ = bMinZ - 0.15f;
    const float oMaxX = bMaxX + 0.15f, oMaxY = bMaxY + 0.15f, oMaxZ = bMaxZ + 0.15f;

    const float* __restrict Px = c.px.data();
    const float* __restrict Py = c.py.data();
    const float* __restrict Pz = c.pz.data();
    float* __restrict Dx = c.dx;
    float* __restrict Dy = c.dy;
    float* __restrict Dz = c.dz;
    float* __restrict Wx = c.wx.data();
    float* __restrict Wy = c.wy.data();
    float* __restrict Wz = c.wz.data();
    const float* __restrict Gap = c.gap.data();
    float* __restrict Need = c.need.data();
    float* __restrict High = c.high.data();
    float* __restrict Sx = c.sx.data();
    float* __restrict Sy = c.sy.data();
    float* __restrict Sz = c.sz.data();
    float* __restrict Nx = c.nx.data();
    float* __restrict Ny = c.ny.data();
    float* __restrict Nz = c.nz.data();
    float* __restrict lx = c.lastPushX.data();
    float* __restrict ly = c.lastPushY.data();
    float* __restrict lz = c.lastPushZ.data();
    float* __restrict lmx = c.lastMidX.data();
    float* __restrict lmy = c.lastMidY.data();
    float* __restrict lmz = c.lastMidZ.data();
    uint8_t* __restrict Held = c.held.data();
    uint8_t* __restrict lastHit = c.lastHit.data();
    uint8_t* __restrict ptChanged = c.ptChanged.data();

    int32_t hits = 0, underCount = 0;
    float deepest = 0.0f;
    for (int32_t i = ch.s; i < ch.e; i++) {
        float x = Px[i] + Dx[i], y = Py[i] + Dy[i], z = Pz[i] + Dz[i];
        if (!first && !lastHit[i] && x == lx[i] && y == ly[i] && z == lz[i]) {
            Wx[i] = x; Wy[i] = y; Wz[i] = z;
            ptChanged[i] = (x != lmx[i] || y != lmy[i] || z != lmz[i]) ? 1 : 0;
            lmx[i] = x; lmy[i] = y; lmz[i] = z;
            continue;
        }
        lx[i] = x; ly[i] = y; lz[i] = z; lastHit[i] = 0;
        float gap = margin + Gap[i];
        Need[i] = 0.0f; Held[i] = 0; High[i] = 1e9f;
        const SgLimb* at = nullptr;
        float close = 1.5f, axisX = 0, axisY = 0, axisZ = 0, rx = 0, ry = 0, rz = 0, thick = 0;
        for (int32_t l = 0; l < limbCount; l++) {
            const SgLimb& m = limbs[l];
            float dx = x - m.pax, dy = y - m.pay, dz = z - m.paz;
            float t = (dx * m.ax + dy * m.ay + dz * m.az) * m.invLenSq;
            if (t < (m.hip ? 0.0f : -0.14f) || t > 1.14f) continue;
            dx -= m.ax * t; dy -= m.ay * t; dz -= m.az * t;
            int32_t slice = static_cast<int32_t>(t * 8.0f);
            if (slice < 0) slice = 0; else if (slice > 7) slice = 7;
            float radius = m.radius[slice];
            float dSq = dx * dx + dy * dy + dz * dz;
            float limit = close * radius;
            if (dSq >= limit * limit) continue;
            close = std::sqrt(dSq) / radius;
            at = &m; rx = dx; ry = dy; rz = dz; thick = radius;
            axisX = x - dx; axisY = y - dy; axisZ = z - dz;
        }
        if (!at && (x < oMinX || x > oMaxX || y < oMinY || y > oMaxY || z < oMinZ || z > oMaxZ)) {
            Wx[i] = x; Wy[i] = y; Wz[i] = z;
            ptChanged[i] = (first || x != lmx[i] || y != lmy[i] || z != lmz[i]) ? 1 : 0;
            lmx[i] = x; lmy[i] = y; lmz[i] = z;
            continue;
        }
        float sx, sy, sz;
        if (!outward_dir(body, c, i, at, sx, sy, sz)) {
            Wx[i] = x; Wy[i] = y; Wz[i] = z;
            ptChanged[i] = (first || x != lmx[i] || y != lmy[i] || z != lmz[i]) ? 1 : 0;
            lmx[i] = x; lmy[i] = y; lmz[i] = z;
            continue;
        }
        Sx[i] = sx; Sy[i] = sy; Sz[i] = sz;
        if (!at && (x < bMinX || x > bMaxX || y < bMinY || y > bMaxY || z < bMinZ || z > bMaxZ)) {
            Wx[i] = x; Wy[i] = y; Wz[i] = z;
            ptChanged[i] = (first || x != lmx[i] || y != lmy[i] || z != lmz[i]) ? 1 : 0;
            lmx[i] = x; lmy[i] = y; lmz[i] = z;
            continue;
        }
        int32_t hit = -1; float height = 0.0f;
        bool found = skin_query(body, x, y, z, sx, sy, sz, 1, 1e9f, hit, height);
        if (!found && at && close < 1.0f) found = skin_query(body, x, y, z, sx, sy, sz, 3, 1e9f, hit, height);
        if (found) High[i] = height;
        float gone = 0.0f, nx = 0.0f, ny = 0.0f, nz = 0.0f;
        bool skipHeld = false;
        if (at && close < 1.0f && (!found || height < -kCell)) {
            float d = close * thick;
            float ux = d > 1e-6f ? rx / d : sx, uy = d > 1e-6f ? ry / d : sy, uz = d > 1e-6f ? rz / d : sz;
            float dot = ux * sx + uy * sy + uz * sz;
            if (dot < 0.0f) { ux -= 2.0f * dot * sx; uy -= 2.0f * dot * sy; uz -= 2.0f * dot * sz; }
            float blend = close < 1.0f ? close : 1.0f; float ob = 1.0f - blend;
            ux = ux * blend + sx * ob; uy = uy * blend + sy * ob; uz = uz * blend + sz * ob;
            float ulSq = ux * ux + uy * uy + uz * uz;
            if (ulSq < 1e-10f) { ux = sx; uy = sy; uz = sz; }
            else { float invU = 1.0f / std::sqrt(ulSq); ux *= invU; uy *= invU; uz *= invU; }
            float qx = axisX + ux * thick, qy = axisY + uy * thick, qz = axisZ + uz * thick;
            if (skin_query(body, qx, qy, qz, ux, uy, uz, 2, 1e9f, hit, height)) {
                float back = gap - height;
                if (back > kMaxSkinBack) back = kMaxSkinBack; else if (back < -kMaxSkinBack) back = -kMaxSkinBack;
                qx += body.gnxA[hit] * back; qy += body.gnyA[hit] * back; qz += body.gnzA[hit] * back;
            }
            nx = qx - x; ny = qy - y; nz = qz - z;
            float gSq = nx * nx + ny * ny + nz * nz;
            if (gSq < 1e-12f) { skipHeld = true; }
            else { gone = std::sqrt(gSq); float invG = 1.0f / gone; nx *= invG; ny *= invG; nz *= invG; if (gone > kMaxWorldDisp) gone = kMaxWorldDisp; }
        } else if (found && height < gap && height > -kReach) {
            float ex = x - body.gxA[hit], ey = y - body.gyA[hit], ez = z - body.gzA[hit];
            if (ex * ex + ey * ey + ez * ez - height * height > kCellSq) { skipHeld = true; }
            else { gone = gap - height; nx = body.gnxA[hit]; ny = body.gnyA[hit]; nz = body.gnzA[hit]; }
        }
        if (gone <= 1e-5f) {
            if (!skipHeld && found && height < kReach) {
                Held[i] = 1;
                float hnx = body.gnxA[hit], hny = body.gnyA[hit], hnz = body.gnzA[hit];
                Nx[i] = hnx; Ny[i] = hny; Nz[i] = hnz;
                Need[i] = Dx[i] * hnx + Dy[i] * hny + Dz[i] * hnz - (height - gap);
            }
            Wx[i] = x; Wy[i] = y; Wz[i] = z;
            ptChanged[i] = (first || x != lmx[i] || y != lmy[i] || z != lmz[i]) ? 1 : 0;
            lmx[i] = x; lmy[i] = y; lmz[i] = z;
            continue;
        }
        if (first && gone > gap + 0.001f) {
            underCount++;
            float dep = gone - gap;
            if (dep > deepest) deepest = dep;
        }
        float ndx = Dx[i] + nx * gone, ndy = Dy[i] + ny * gone, ndz = Dz[i] + nz * gone;
        float ndSq = ndx * ndx + ndy * ndy + ndz * ndz;
        if (ndSq > kMaxWorldDisp * kMaxWorldDisp) { float sc = kMaxWorldDisp / std::sqrt(ndSq); ndx *= sc; ndy *= sc; ndz *= sc; }
        Nx[i] = nx; Ny[i] = ny; Nz[i] = nz;
        Dx[i] = ndx; Dy[i] = ndy; Dz[i] = ndz;
        Need[i] = ndx * nx + ndy * ny + ndz * nz;
        Held[i] = 1; lastHit[i] = 1; hits++;
        float wxn = Px[i] + ndx, wyn = Py[i] + ndy, wzn = Pz[i] + ndz;
        Wx[i] = wxn; Wy[i] = wyn; Wz[i] = wzn;
        ptChanged[i] = 1;
        lmx[i] = wxn; lmy[i] = wyn; lmz[i] = wzn;
    }
    ch.hits = hits;
    ch.under = underCount;
    ch.deepest = deepest;
}

static void task_mid_chunk(int32_t ci, void*) {
    MidChunk& ch = g_batch.midChunks[ci];
    ch.hits.clear();
    SgCloth& c = *ch.c;
    const SgBody& body = *c.owner;
    const bool first = g_batch.firstRound;
    const float gap = body.frameMargin * 0.5f;
    const float gapPlus = gap + 0.005f;
    const float maxH = gap > kReach ? gap : kReach;
    const float maxQ = maxH * maxH + kCellSq + 1e-6f;

    const int32_t* __restrict primA = c.primA.data();
    const int32_t* __restrict primB = c.primB.data();
    const int32_t* __restrict primC = c.primC.data();
    const uint8_t* __restrict primType = c.primType.data();
    uint8_t* __restrict primLastHit = c.primLastHit.data();
    const uint8_t* __restrict ptChanged = c.ptChanged.data();
    const float* __restrict Wx = c.wx.data();
    const float* __restrict Wy = c.wy.data();
    const float* __restrict Wz = c.wz.data();
    const float* __restrict High = c.high.data();
    const float* __restrict Sx = c.sx.data();
    const float* __restrict Sy = c.sy.data();
    const float* __restrict Sz = c.sz.data();
    const float* __restrict gxA = body.gxA.data();
    const float* __restrict gyA = body.gyA.data();
    const float* __restrict gzA = body.gzA.data();
    const float* __restrict gnxA = body.gnxA.data();
    const float* __restrict gnyA = body.gnyA.data();
    const float* __restrict gnzA = body.gnzA.data();

    for (int32_t p = ch.s; p < ch.e; p++) {
        uint8_t type = primType[p];
        int32_t a = primA[p], b = primB[p];
        if (type <= 2) {
            if (!first && !primLastHit[p] && !ptChanged[a] && !ptChanged[b]) continue;
            primLastHit[p] = 0;
            float ha = High[a], hb = High[b];
            float low = ha < hb ? ha : hb;
            if (low > 0.035f) continue;
            float pax = Wx[a], pay = Wy[a], paz = Wz[a];
            float pbx = Wx[b], pby = Wy[b], pbz = Wz[b];
            float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
            float far = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
            if (low > gapPlus + far * 3.5f) continue;
            float sax = Sx[a], say = Sy[a], saz = Sz[a], sbx = Sx[b], sby = Sy[b], sbz = Sz[b];
            uint8_t hitAny = 0;
            int32_t samples = type == 2 ? 3 : 1;
            for (int32_t si = 0; si < samples; si++) {
                float u, v, invNorm;
                if (si == 0) { u = 0.5f; v = 0.5f; invNorm = 2.0f; }
                else if (si == 1) { u = 0.75f; v = 0.25f; invNorm = 1.6f; }
                else { u = 0.25f; v = 0.75f; invNorm = 1.6f; }
                float sx = sax * u + sbx * v, sy = say * u + sby * v, sz = saz * u + sbz * v;
                float lSq = sx * sx + sy * sy + sz * sz;
                if (lSq < 1e-10f) continue;
                float invL = 1.0f / std::sqrt(lSq);
                sx *= invL; sy *= invL; sz *= invL;
                float x = pax * u + pbx * v, y = pay * u + pby * v, z = paz * u + pbz * v;
                int32_t hit; float height;
                if (!skin_query(body, x, y, z, sx, sy, sz, 1, maxQ, hit, height)) continue;
                if (height >= gap || height < -kReach) continue;
                float ex = x - gxA[hit], ey = y - gyA[hit], ez = z - gzA[hit];
                if (ex * ex + ey * ey + ez * ez - height * height > kCellSq) continue;
                ch.hits.push_back(SgMidHit{a, b, a, hit, u, v, 0.0f, invNorm, (gap - height) * invNorm, 0});
                hitAny = 1;
            }
            primLastHit[p] = hitAny;
        } else {
            int32_t d = primC[p];
            if (!first && !primLastHit[p] && !ptChanged[a] && !ptChanged[b] && !ptChanged[d]) continue;
            primLastHit[p] = 0;
            float ha = High[a], hb = High[b], hd = High[d];
            float low = ha < hb ? ha : hb; if (hd < low) low = hd;
            if (low > 0.035f) continue;
            float pax = Wx[a], pay = Wy[a], paz = Wz[a];
            float pbx = Wx[b], pby = Wy[b], pbz = Wz[b];
            float pdx = Wx[d], pdy = Wy[d], pdz = Wz[d];
            float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
            float far = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
            float ex1 = pax - pdx, ey1 = pay - pdy, ez1 = paz - pdz;
            float f1 = ex1 * ex1 + ey1 * ey1 + ez1 * ez1;
            if (f1 > far) far = f1;
            if (low > gapPlus + far * 3.5f) continue;
            float sax = Sx[a], say = Sy[a], saz = Sz[a], sbx = Sx[b], sby = Sy[b], sbz = Sz[b], sdx = Sx[d], sdy = Sy[d], sdz = Sz[d];
            uint8_t hitAny = 0;
            int32_t samples = type == 4 ? 4 : 1;
            for (int32_t si = 0; si < samples; si++) {
                float u, v, w, invNorm;
                if (si == 0) { u = v = w = 1.0f / 3.0f; invNorm = 3.0f; }
                else if (si == 1) { u = 0.6f; v = 0.2f; w = 0.2f; invNorm = 1.0f / 0.44f; }
                else if (si == 2) { u = 0.2f; v = 0.6f; w = 0.2f; invNorm = 1.0f / 0.44f; }
                else { u = 0.2f; v = 0.2f; w = 0.6f; invNorm = 1.0f / 0.44f; }
                float sx = sax * u + sbx * v + sdx * w, sy = say * u + sby * v + sdy * w, sz = saz * u + sbz * v + sdz * w;
                float lSq = sx * sx + sy * sy + sz * sz;
                if (lSq < 1e-10f) continue;
                float invL = 1.0f / std::sqrt(lSq);
                sx *= invL; sy *= invL; sz *= invL;
                float x = pax * u + pbx * v + pdx * w, y = pay * u + pby * v + pdy * w, z = paz * u + pbz * v + pdz * w;
                int32_t hit; float height;
                if (!skin_query(body, x, y, z, sx, sy, sz, 1, maxQ, hit, height)) continue;
                if (height >= gap || height < -kReach) continue;
                float ex = x - gxA[hit], ey = y - gyA[hit], ez = z - gzA[hit];
                if (ex * ex + ey * ey + ez * ez - height * height > kCellSq) continue;
                ch.hits.push_back(SgMidHit{a, b, d, hit, u, v, w, invNorm, (gap - height) * invNorm, 1});
                hitAny = 1;
            }
            primLastHit[p] = hitAny;
        }
    }
    (void)gnxA; (void)gnyA; (void)gnzA;
}

static inline void smooth_range(SgCloth& c, int32_t sIdx, int32_t eIdx) {
    const int32_t* __restrict start = c.start.data();
    const int32_t* __restrict nearIdx = c.nearIdx.data();
    const float* __restrict invDeg = c.invDeg.data();
    const float* __restrict Need = c.need.data();
    const float* __restrict Nx = c.nx.data();
    const float* __restrict Ny = c.ny.data();
    const float* __restrict Nz = c.nz.data();
    const uint8_t* __restrict Held = c.held.data();
    const float* __restrict dx = c.dx;
    const float* __restrict dy = c.dy;
    const float* __restrict dz = c.dz;
    float* __restrict tx = c.tx;
    float* __restrict ty = c.ty;
    float* __restrict tz = c.tz;
    for (int32_t i = sIdx; i < eIdx; i++) {
        int32_t s = start[i], e = start[i + 1];
        if (s == e) { tx[i] = dx[i]; ty[i] = dy[i]; tz[i] = dz[i]; continue; }
        float x = 0.0f, y = 0.0f, z = 0.0f;
        for (int32_t k = s; k < e; k++) { int32_t j = nearIdx[k]; x += dx[j]; y += dy[j]; z += dz[j]; }
        float f = invDeg[i];
        x = dx[i] * 0.4f + x * f;
        y = dy[i] * 0.4f + y * f;
        z = dz[i] * 0.4f + z * f;
        if (Held[i]) {
            float nx = Nx[i], ny = Ny[i], nz = Nz[i];
            float lack = Need[i] - (x * nx + y * ny + z * nz);
            if (lack > 0.0f) { x += nx * lack; y += ny * lack; z += nz * lack; }
        }
        tx[i] = x; ty[i] = y; tz[i] = z;
    }
}

static inline void swap_disp(SgCloth& c) {
    float* q = c.dx; c.dx = c.tx; c.tx = q;
    q = c.dy; c.dy = c.ty; c.ty = q;
    q = c.dz; c.dz = c.tz; c.tz = q;
}

static inline float* align16(float* p) {
    uintptr_t a = (reinterpret_cast<uintptr_t>(p) + 15u) & ~uintptr_t(15u);
    return reinterpret_cast<float*>(a);
}

static void task_smooth_cloth(int32_t ci, void*) {
    SgCloth& c = *g_batch.smoothCloths[ci];
    const int32_t sr = c.smoothRounds;
    const int32_t count = c.count;
    if (sr <= 0 || count <= 0) return;
    if (sr == 1) { smooth_range(c, 0, count); swap_disp(c); return; }
    // Pack dx/dy/dz into 16-byte-aligned float4 for 1-load SSE gather across all sr iterations.
    const size_t need = static_cast<size_t>(count) * 4 + 4;
    if (c.smD4Raw.size() < need) {
        c.smD4Raw.resize(need);
        c.smT4Raw.resize(need);
        c.smN4Raw.resize(need);
    }
    float* __restrict d4 = align16(c.smD4Raw.data());
    float* __restrict t4 = align16(c.smT4Raw.data());
    float* __restrict n4 = align16(c.smN4Raw.data());
    const float* __restrict dx = c.dx;
    const float* __restrict dy = c.dy;
    const float* __restrict dz = c.dz;
    const float* __restrict Nx = c.nx.data();
    const float* __restrict Ny = c.ny.data();
    const float* __restrict Nz = c.nz.data();
    const float* __restrict Need = c.need.data();
    const uint8_t* __restrict Held = c.held.data();
    const int32_t* __restrict start = c.start.data();
    const int32_t* __restrict nearIdx = c.nearIdx.data();
    const float* __restrict invDeg = c.invDeg.data();
    for (int32_t i = 0; i < count; i++) {
        d4[i * 4 + 0] = dx[i]; d4[i * 4 + 1] = dy[i]; d4[i * 4 + 2] = dz[i]; d4[i * 4 + 3] = 0.0f;
        if (Held[i]) {
            n4[i * 4 + 0] = Nx[i]; n4[i * 4 + 1] = Ny[i]; n4[i * 4 + 2] = Nz[i]; n4[i * 4 + 3] = Need[i];
        }
    }
    const __m128 v04 = _mm_set1_ps(0.4f);
    for (int32_t r = 0; r < sr; r++) {
        for (int32_t i = 0; i < count; i++) {
            int32_t s = start[i], e = start[i + 1];
            __m128 cur = _mm_load_ps(d4 + i * 4);
            if (s == e) { _mm_store_ps(t4 + i * 4, cur); continue; }
            __m128 sum = _mm_setzero_ps();
            for (int32_t k = s; k < e; k++) {
                sum = _mm_add_ps(sum, _mm_load_ps(d4 + nearIdx[k] * 4));
            }
            __m128 vf = _mm_set1_ps(invDeg[i]);
            __m128 res = _mm_add_ps(_mm_mul_ps(cur, v04), _mm_mul_ps(sum, vf));
            if (Held[i]) {
                alignas(16) float rv[4];
                _mm_store_ps(rv, res);
                const float* nv = n4 + i * 4;
                float lack = nv[3] - (rv[0] * nv[0] + rv[1] * nv[1] + rv[2] * nv[2]);
                if (lack > 0.0f) {
                    res = _mm_add_ps(res, _mm_mul_ps(_mm_load_ps(nv), _mm_set1_ps(lack)));
                }
            }
            _mm_store_ps(t4 + i * 4, res);
        }
        float* tmp = d4; d4 = t4; t4 = tmp;
    }
    float* __restrict odx = c.dx;
    float* __restrict ody = c.dy;
    float* __restrict odz = c.dz;
    for (int32_t i = 0; i < count; i++) {
        odx[i] = d4[i * 4 + 0]; ody[i] = d4[i * 4 + 1]; odz[i] = d4[i * 4 + 2];
    }
}

static void task_smooth_chunk(int32_t ci, void*) {
    SmoothChunk& ch = g_batch.smoothChunks[ci];
    if (g_batch.smoothIter < ch.c->smoothRounds) {
        smooth_range(*ch.c, ch.s, ch.e);
    }
}

static void task_write_cloth(int32_t ci, void*) {
    SgCloth& c = *g_batch.cloths[ci];
    if (!c.anyMoved && !c.moved) { c.needUpload = 0; return; }
    const float* __restrict Dx = c.dx;
    const float* __restrict Dy = c.dy;
    const float* __restrict Dz = c.dz;
    const float* __restrict M = c.m.data();
    float* __restrict Tx = c.tx;
    float* __restrict Ty = c.ty;
    float* __restrict Tz = c.tz;
    const int32_t count = c.count;
    for (int32_t k = 0; k < count; k++) {
        float x = Dx[k], y = Dy[k], z = Dz[k];
        float dSq = x * x + y * y + z * z;
        if (!(dSq >= 1e-12f) || !std::isfinite(dSq)) { Tx[k] = Ty[k] = Tz[k] = 0.0f; continue; }
        int32_t o = k * 9;
        float a = M[o], b = M[o + 1], d = M[o + 2], e = M[o + 3], f = M[o + 4], g = M[o + 5], h = M[o + 6], ii = M[o + 7], j = M[o + 8];
        float sSq = (a * a + b * b + d * d + e * e + f * f + g * g + h * h + ii * ii + j * j) * (1.0f / 3.0f);
        if (!(sSq >= 1e-8f) || !std::isfinite(sSq)) { Tx[k] = Ty[k] = Tz[k] = 0.0f; continue; }
        float s = std::sqrt(sSq);
        float A = f * j - g * ii, B = g * h - e * j, C = e * ii - f * h, det = a * A + b * B + d * C;
        float minDet = 0.15f * sSq * s;
        float hx, hy, hz;
        if (det >= minDet || det <= -minDet) {
            float invDet = 1.0f / det;
            hx = (A * x + (d * ii - b * j) * y + (b * g - d * f) * z) * invDet;
            hy = (B * x + (a * j - d * h) * y + (d * e - a * g) * z) * invDet;
            hz = (C * x + (b * h - a * ii) * y + (a * f - b * e) * z) * invDet;
        } else {
            float lam = 0.05f * sSq;
            float n00 = a * a + e * e + h * h + lam;
            float n01 = a * b + e * f + h * ii;
            float n02 = a * d + e * g + h * j;
            float n11 = b * b + f * f + ii * ii + lam;
            float n12 = b * d + f * g + ii * j;
            float n22 = d * d + g * g + j * j + lam;
            float rx = a * x + e * y + h * z;
            float ry = b * x + f * y + ii * z;
            float rz = d * x + g * y + j * z;
            float c00 = n11 * n22 - n12 * n12;
            float c01 = n02 * n12 - n01 * n22;
            float c02 = n01 * n12 - n02 * n11;
            float c11 = n00 * n22 - n02 * n02;
            float c12 = n01 * n02 - n00 * n12;
            float c22 = n00 * n11 - n01 * n01;
            float ndet = n00 * c00 + n01 * c01 + n02 * c02;
            if (ndet > 1e-18f) {
                float invN = 1.0f / ndet;
                hx = (c00 * rx + c01 * ry + c02 * rz) * invN;
                hy = (c01 * rx + c11 * ry + c12 * rz) * invN;
                hz = (c02 * rx + c12 * ry + c22 * rz) * invN;
            } else {
                hx = hy = hz = 0.0f;
            }
        }
        float hSq = hx * hx + hy * hy + hz * hz;
        float maxH = 2.5f * std::sqrt(dSq) / s;
        float hardH = 0.25f / s;
        if (maxH > hardH) maxH = hardH;
        if (!(hSq >= 0.0f) || !std::isfinite(hSq)) { hx = hy = hz = 0.0f; }
        else if (hSq > maxH * maxH) { float sc = maxH / std::sqrt(hSq); hx *= sc; hy *= sc; hz *= sc; }
        Tx[k] = hx; Ty[k] = hy; Tz[k] = hz;
    }
    const float* __restrict rest = c.rest.data();
    const int32_t* __restrict pointOf = c.pointOf.data();
    float* __restrict out = c.frameOutput;
    const int32_t vc = c.vertCount;
    for (int32_t v = 0; v < vc; v++) {
        int32_t p = pointOf[v];
        if (p < 0) continue;
        int32_t vo = v * 3;
        out[vo] = rest[vo] + Tx[p];
        out[vo + 1] = rest[vo + 1] + Ty[p];
        out[vo + 2] = rest[vo + 2] + Tz[p];
    }
    c.needUpload = 1;
    c.moved = c.anyMoved;
    float* q = c.hx; c.hx = Tx; c.tx = q;
    q = c.hy; c.hy = Ty; c.ty = q;
    q = c.hz; c.hz = Tz; c.tz = q;
}
} // namespace

extern "C" {

__declspec(dllexport) int32_t sg_init(int32_t workers, int32_t spinIters) {
    LARGE_INTEGER freq;
    QueryPerformanceFrequency(&freq);
    g_qpcToMs = 1000.0 / static_cast<double>(freq.QuadPart);
    g_pool.init(workers, spinIters);
    return g_pool.workerCount + 1;
}

__declspec(dllexport) void sg_shutdown() {
    g_pool.shutdown();
}

__declspec(dllexport) void sg_set_smooth_mode(int32_t mode) {
    g_batch.smoothMode = mode;
}

__declspec(dllexport) void* sg_body_create(
    int32_t boneCount, const float* bodyBind16, int32_t pelvis,
    int32_t bodyCount, const int32_t* bb, const float* bw, const uint8_t* wc,
    const float* bx, const float* by, const float* bz,
    const float* bnx, const float* bny, const float* bnz,
    int32_t limbCount)
{
    auto* b = new SgBody();
    b->boneCount = boneCount;
    b->bodyCount = bodyCount;
    b->pelvis = pelvis;
    b->limbCount = limbCount;
    b->bodyBind.assign(bodyBind16, bodyBind16 + static_cast<size_t>(boneCount) * 16);
    b->bodyFlat.assign(static_cast<size_t>(boneCount) * 12, 0.0f);
    b->bb.assign(bb, bb + static_cast<size_t>(bodyCount) * 4);
    b->bw.assign(bw, bw + static_cast<size_t>(bodyCount) * 4);
    b->wc.assign(wc, wc + bodyCount);
    b->bx.assign(bx, bx + bodyCount);
    b->by.assign(by, by + bodyCount);
    b->bz.assign(bz, bz + bodyCount);
    b->bnx.assign(bnx, bnx + bodyCount);
    b->bny.assign(bny, bny + bodyCount);
    b->bnz.assign(bnz, bnz + bodyCount);
    b->wx.resize(bodyCount); b->wy.resize(bodyCount); b->wz.resize(bodyCount);
    b->wnx.resize(bodyCount); b->wny.resize(bodyCount); b->wnz.resize(bodyCount);
    b->cellOf.resize(bodyCount);
    b->gxA.resize(bodyCount); b->gyA.resize(bodyCount); b->gzA.resize(bodyCount);
    b->gnxA.resize(bodyCount); b->gnyA.resize(bodyCount); b->gnzA.resize(bodyCount);
    b->limbs.resize(limbCount);
    return b;
}

__declspec(dllexport) void sg_body_destroy(void* handle) {
    delete static_cast<SgBody*>(handle);
}

__declspec(dllexport) void sg_body_prepare(
    void* handle,
    int32_t usedCount, const int32_t* usedIdx, const float* worldMats16,
    int32_t limbCount, const SgLimbInput* limbsIn,
    float gapSkin, float frameMargin, float frameKeep, float frameMost, float frameInsideThreshSq,
    int32_t spread, int32_t cover, int32_t fast)
{
    auto* b = static_cast<SgBody*>(handle);
    b->gapSkin = gapSkin; b->frameMargin = frameMargin; b->frameKeep = frameKeep;
    b->frameMost = frameMost; b->frameInsideThreshSq = frameInsideThreshSq;
    b->spread = spread; b->cover = cover; b->fast = fast;
    b->under = 0; b->deepest = 0.0f; b->prepared = 1;
    // Multiply body world * bind -> bodyFlat (or we store in bodyFlat right inside compute_body; here is tiny ~25 mats).
    float* flat = b->bodyFlat.data();
    const float* bind = b->bodyBind.data();
    for (int32_t u = 0; u < usedCount; u++) {
        int32_t bi = usedIdx[u];
        mul4x4_cm_to_3x4_rm(worldMats16 + u * 16, bind + bi * 16, flat + bi * 12);
    }
    const float* hm = flat + b->pelvis * 12;
    b->hip00 = hm[0]; b->hip01 = hm[1]; b->hip02 = hm[2];
    b->hip10 = hm[4]; b->hip11 = hm[5]; b->hip12 = hm[6];
    b->hip20 = hm[8]; b->hip21 = hm[9]; b->hip22 = hm[10];
    if (limbCount != b->limbCount) { b->limbCount = limbCount; b->limbs.resize(limbCount); }
    for (int32_t l = 0; l < limbCount; l++) {
        SgLimb& d = b->limbs[l];
        const SgLimbInput& s = limbsIn[l];
        d.bone = s.bone; d.hip = s.hip;
        d.pax = s.pax; d.pay = s.pay; d.paz = s.paz;
        d.ax = s.ax; d.ay = s.ay; d.az = s.az;
        d.invLenSq = s.invLenSq;
        const float* lm = flat + s.bone * 12;
        d.s00 = lm[0]; d.s01 = lm[1]; d.s02 = lm[2];
        d.s10 = lm[4]; d.s11 = lm[5]; d.s12 = lm[6];
        d.s20 = lm[8]; d.s21 = lm[9]; d.s22 = lm[10];
        std::memcpy(d.radius, s.radius, sizeof(d.radius));
    }
}

__declspec(dllexport) void sg_body_compute(void* handle) {
    auto* b = static_cast<SgBody*>(handle);
    if (!b || !b->prepared) return;
    const float* __restrict f = b->bodyFlat.data();
    const int32_t* __restrict bbA = b->bb.data();
    const float* __restrict bwA = b->bw.data();
    const uint8_t* __restrict wcA = b->wc.data();
    const float* __restrict bxA = b->bx.data();
    const float* __restrict byA = b->by.data();
    const float* __restrict bzA = b->bz.data();
    const float* __restrict bnxA = b->bnx.data();
    const float* __restrict bnyA = b->bny.data();
    const float* __restrict bnzA = b->bnz.data();
    float* __restrict wxA = b->wx.data();
    float* __restrict wyA = b->wy.data();
    float* __restrict wzA = b->wz.data();
    float* __restrict wnxA = b->wnx.data();
    float* __restrict wnyA = b->wny.data();
    float* __restrict wnzA = b->wnz.data();
    const int32_t count = b->bodyCount;
    float ax = 1e9f, ay = 1e9f, az = 1e9f, cx = -1e9f, cy = -1e9f, cz = -1e9f;
    for (int32_t k = 0; k < count; k++) {
        float x = bxA[k], y = byA[k], z = bzA[k], nx = bnxA[k], ny = bnyA[k], nz = bnzA[k];
        float px, py, pz, qx, qy, qz;
        int32_t j = k * 4, wc = wcA[k];
        if (wc == 1) {
            const float* m = f + bbA[j] * 12;
            px = m[0] * x + m[1] * y + m[2] * z + m[3];
            py = m[4] * x + m[5] * y + m[6] * z + m[7];
            pz = m[8] * x + m[9] * y + m[10] * z + m[11];
            qx = m[0] * nx + m[1] * ny + m[2] * nz;
            qy = m[4] * nx + m[5] * ny + m[6] * nz;
            qz = m[8] * nx + m[9] * ny + m[10] * nz;
        } else {
            px = py = pz = qx = qy = qz = 0.0f;
            for (int32_t e = j + wc; j < e; j++) {
                float w = bwA[j];
                const float* m = f + bbA[j] * 12;
                px += w * (m[0] * x + m[1] * y + m[2] * z + m[3]);
                py += w * (m[4] * x + m[5] * y + m[6] * z + m[7]);
                pz += w * (m[8] * x + m[9] * y + m[10] * z + m[11]);
                qx += w * (m[0] * nx + m[1] * ny + m[2] * nz);
                qy += w * (m[4] * nx + m[5] * ny + m[6] * nz);
                qz += w * (m[8] * nx + m[9] * ny + m[10] * nz);
            }
        }
        float lSq = qx * qx + qy * qy + qz * qz;
        float invL = lSq > 1e-18f ? 1.0f / std::sqrt(lSq) : 1.0f;
        wxA[k] = px; wyA[k] = py; wzA[k] = pz;
        wnxA[k] = qx * invL; wnyA[k] = qy * invL; wnzA[k] = qz * invL;
        if (px < ax) ax = px; if (py < ay) ay = py; if (pz < az) az = pz;
        if (px > cx) cx = px; if (py > cy) cy = py; if (pz > cz) cz = pz;
    }
    b->minX = ax; b->minY = ay; b->minZ = az;
    int32_t lgx = static_cast<int32_t>((cx - ax) * kInvCell) + 1; if (lgx > 96) lgx = 96;
    int32_t lgy = static_cast<int32_t>((cy - ay) * kInvCell) + 1; if (lgy > 96) lgy = 96;
    int32_t lgz = static_cast<int32_t>((cz - az) * kInvCell) + 1; if (lgz > 96) lgz = 96;
    b->gx = lgx; b->gy = lgy; b->gz = lgz;
    b->maxX = ax + lgx * kCell; b->maxY = ay + lgy * kCell; b->maxZ = az + lgz * kCell;
    int32_t cells = lgx * lgy * lgz;
    if (static_cast<int32_t>(b->cellStart.size()) < cells + 1) b->cellStart.resize(cells + 1);
    int32_t* __restrict cs = b->cellStart.data();
    std::memset(cs, 0, static_cast<size_t>(cells + 1) * sizeof(int32_t));
    int32_t* __restrict co = b->cellOf.data();
    int32_t gx1 = lgx - 1, gy1 = lgy - 1, gz1 = lgz - 1;
    for (int32_t k = 0; k < count; k++) {
        int32_t i = static_cast<int32_t>((wxA[k] - ax) * kInvCell); if (i > gx1) i = gx1;
        int32_t j = static_cast<int32_t>((wyA[k] - ay) * kInvCell); if (j > gy1) j = gy1;
        int32_t l = static_cast<int32_t>((wzA[k] - az) * kInvCell); if (l > gz1) l = gz1;
        int32_t cell = (i * lgy + j) * lgz + l;
        co[k] = cell; cs[cell]++;
    }
    int32_t sum = 0;
    for (int32_t i = 0; i < cells; i++) { sum += cs[i]; cs[i] = sum; }
    cs[cells] = sum;
    float* __restrict gxA = b->gxA.data();
    float* __restrict gyA = b->gyA.data();
    float* __restrict gzA = b->gzA.data();
    float* __restrict gnxA = b->gnxA.data();
    float* __restrict gnyA = b->gnyA.data();
    float* __restrict gnzA = b->gnzA.data();
    for (int32_t k = count - 1; k >= 0; k--) {
        int32_t dst = --cs[co[k]];
        gxA[dst] = wxA[k]; gyA[dst] = wyA[k]; gzA[dst] = wzA[k];
        gnxA[dst] = wnxA[k]; gnyA[dst] = wnyA[k]; gnzA[dst] = wnzA[k];
    }
}

__declspec(dllexport) void sg_body_get_stats(void* handle, int32_t* outUnder, float* outDeepest) {
    auto* b = static_cast<SgBody*>(handle);
    *outUnder = b->under;
    *outDeepest = b->deepest;
}

__declspec(dllexport) void* sg_cloth_create(
    void* bodyHandle, int32_t boneCount, const float* bind16,
    int32_t count, const int32_t* bIdx, const float* w, const uint8_t* wc,
    const float* rx, const float* ry, const float* rz,
    const float* ox, const float* oy, const float* oz,
    const float* gap, const int32_t* start, int32_t nearCount, const int32_t* nearIdx, const float* invDeg,
    int32_t primCount, const int32_t* primA, const int32_t* primB, const int32_t* primC, const uint8_t* primType,
    int32_t vertCount, const int32_t* pointOf, const float* rest3)
{
    auto* c = new SgCloth();
    c->owner = static_cast<SgBody*>(bodyHandle);
    c->boneCount = boneCount;
    c->count = count;
    c->vertCount = vertCount;
    c->primCount = primCount;
    c->bind.assign(bind16, bind16 + static_cast<size_t>(boneCount) * 16);
    c->skin.assign(static_cast<size_t>(boneCount) * 12, 0.0f);
    c->b.assign(bIdx, bIdx + static_cast<size_t>(count) * 4);
    c->w.assign(w, w + static_cast<size_t>(count) * 4);
    c->wc.assign(wc, wc + count);
    c->rx.assign(rx, rx + count); c->ry.assign(ry, ry + count); c->rz.assign(rz, rz + count);
    c->ox.assign(ox, ox + count); c->oy.assign(oy, oy + count); c->oz.assign(oz, oz + count);
    c->gap.assign(gap, gap + count);
    c->invDeg.assign(invDeg, invDeg + count);
    c->start.assign(start, start + count + 1);
    if (nearCount > 0) c->nearIdx.assign(nearIdx, nearIdx + nearCount);
    if (primCount > 0) {
        c->primA.assign(primA, primA + primCount);
        c->primB.assign(primB, primB + primCount);
        c->primC.assign(primC, primC + primCount);
        c->primType.assign(primType, primType + primCount);
        c->primLastHit.assign(primCount, 0);
    }
    c->pointOf.assign(pointOf, pointOf + vertCount);
    c->rest.assign(rest3, rest3 + static_cast<size_t>(vertCount) * 3);
    c->m.resize(static_cast<size_t>(count) * 9);
    c->px.resize(count); c->py.resize(count); c->pz.resize(count);
    c->wx.resize(count); c->wy.resize(count); c->wz.resize(count);
    c->bufDx.assign(count, 0.0f); c->bufDy.assign(count, 0.0f); c->bufDz.assign(count, 0.0f);
    c->bufTx.assign(count, 0.0f); c->bufTy.assign(count, 0.0f); c->bufTz.assign(count, 0.0f);
    c->bufHx.assign(count, 0.0f); c->bufHy.assign(count, 0.0f); c->bufHz.assign(count, 0.0f);
    c->dx = c->bufDx.data(); c->dy = c->bufDy.data(); c->dz = c->bufDz.data();
    c->tx = c->bufTx.data(); c->ty = c->bufTy.data(); c->tz = c->bufTz.data();
    c->hx = c->bufHx.data(); c->hy = c->bufHy.data(); c->hz = c->bufHz.data();
    c->nx.assign(count, 0.0f); c->ny.assign(count, 0.0f); c->nz.assign(count, 0.0f);
    c->need.assign(count, 0.0f);
    c->sx.assign(count, 0.0f); c->sy.assign(count, 0.0f); c->sz.assign(count, 0.0f);
    c->high.assign(count, 0.0f);
    c->lastPushX.assign(count, 0.0f); c->lastPushY.assign(count, 0.0f); c->lastPushZ.assign(count, 0.0f);
    c->lastMidX.assign(count, 0.0f); c->lastMidY.assign(count, 0.0f); c->lastMidZ.assign(count, 0.0f);
    c->wrap.assign(count, 0);
    c->held.assign(count, 0); c->roundFlag.assign(count, 0);
    c->lastHit.assign(count, 0); c->ptChanged.assign(count, 0);
    c->midTouchStamp.assign(count, 0);
    return c;
}

__declspec(dllexport) void sg_cloth_destroy(void* handle) {
    delete static_cast<SgCloth*>(handle);
}

__declspec(dllexport) void sg_cloth_prepare(
    void* handle, int32_t usedCount, const int32_t* usedIdx, const float* worldMats16, float* output3)
{
    auto* c = static_cast<SgCloth*>(handle);
    c->frameWorldCount = usedCount;
    c->frameWorldIdx = usedIdx;
    c->frameWorldMats = worldMats16;
    c->frameOutput = output3;
    c->needUpload = 0;
    c->active = 1;
}

__declspec(dllexport) int32_t sg_cloth_need_upload(void* handle) {
    return static_cast<SgCloth*>(handle)->needUpload;
}

__declspec(dllexport) void sg_cloth_run_batch(
    int32_t clothCount, void* const* clothHandles, int32_t keepWarmAfter, SgBatchTimings* outTimings)
{
    g_batch.cloths.clear();
    for (int32_t i = 0; i < clothCount; i++) {
        auto* c = static_cast<SgCloth*>(clothHandles[i]);
        if (c && c->active && c->owner && c->owner->prepared) {
            c->owner->under = 0;
            c->owner->deepest = 0.0f;
            c->anyWrap = 0;
            c->needUpload = 0;
            g_batch.cloths.push_back(c);
        }
    }
    const int32_t totalCloths = static_cast<int32_t>(g_batch.cloths.size());
    if (totalCloths == 0) return;

    const int64_t bt0 = qpc_now();
    // 0. Multiply cloth world * bind matrices for used bones in parallel.
    g_pool.run(totalCloths, task_cloth_bones, nullptr, true);

    // 1. Chunked SkinCloth + Around, then CarryFinish per cloth.
    g_batch.skinChunks.clear();
    for (int32_t i = 0; i < totalCloths; i++) {
        SgCloth* c = g_batch.cloths[i];
        for (int32_t s = 0; s < c->count; s += kSkinChunkSize) {
            int32_t e = s + kSkinChunkSize; if (e > c->count) e = c->count;
            g_batch.skinChunks.push_back(SkinChunk{c, s, e, 0});
        }
    }
    g_pool.run(static_cast<int32_t>(g_batch.skinChunks.size()), task_skin_chunk, nullptr, true);
    for (const auto& ch : g_batch.skinChunks) if (ch.anyWrap) ch.c->anyWrap = 1;
    g_pool.run(totalCloths, task_carry_finish, nullptr, true);
    const int64_t bt1 = qpc_now();

    int64_t aPush = 0, aMid = 0, aMidApp = 0, aSmooth = 0;
    int32_t lastPc = 0, lastMc = 0, lastSc = 0, roundsRun = 0, totalMidHits = 0;

    for (int32_t round = 0; round < 3; round++) {
        g_batch.firstRound = (round == 0);
        g_batch.roundCloths.clear();
        g_batch.pushChunks.clear();
        int32_t mc = 0;
        for (int32_t i = 0; i < totalCloths; i++) {
            SgCloth* c = g_batch.cloths[i];
            if (!c->roundActive) continue;
            c->roundHits = 0;
            g_batch.roundCloths.push_back(c);
            for (int32_t s = 0; s < c->count; s += kPushChunkSize) {
                int32_t e = s + kPushChunkSize; if (e > c->count) e = c->count;
                g_batch.pushChunks.push_back(PushChunk{c, s, e, 0, 0, 0.0f});
            }
            if (!c->owner->fast && c->primCount > 0) {
                for (int32_t s = 0; s < c->primCount; s += kMidChunkSize) {
                    if (mc >= static_cast<int32_t>(g_batch.midChunks.size())) {
                        g_batch.midChunks.emplace_back();
                        g_batch.midChunks.back().hits.reserve(16);
                    }
                    int32_t e = s + kMidChunkSize; if (e > c->primCount) e = c->primCount;
                    g_batch.midChunks[mc].c = c;
                    g_batch.midChunks[mc].s = s;
                    g_batch.midChunks[mc].e = e;
                    mc++;
                }
            }
        }
        if (g_batch.roundCloths.empty()) break;
        roundsRun++;
        int32_t pc = static_cast<int32_t>(g_batch.pushChunks.size());
        if (round == 0) { lastPc = pc; lastMc = mc; }

        int64_t p0 = qpc_now();
        g_pool.run(pc, task_push_chunk, nullptr, true);
        for (int32_t i = 0; i < pc; i++) {
            const PushChunk& ch = g_batch.pushChunks[i];
            ch.c->roundHits += ch.hits;
            if (ch.under > 0) {
                SgBody* o = ch.c->owner;
                o->under += ch.under;
                if (ch.deepest > o->deepest) o->deepest = ch.deepest;
            }
        }
        int64_t p1 = qpc_now();
        aPush += p1 - p0;

        if (mc > 0) {
            g_pool.run(mc, task_mid_chunk, nullptr, true);
            int64_t p2 = qpc_now();
            aMid += p2 - p1;
            for (SgCloth* rc : g_batch.roundCloths) {
                if (++rc->curTouchStamp == 0) {
                    std::memset(rc->midTouchStamp.data(), 0, rc->midTouchStamp.size() * sizeof(uint32_t));
                    rc->curTouchStamp = 1;
                }
            }
            for (int32_t i = 0; i < mc; i++) {
                const auto& list = g_batch.midChunks[i].hits;
                int32_t hc = static_cast<int32_t>(list.size());
                if (hc == 0) continue;
                SgCloth& c = *g_batch.midChunks[i].c;
                const SgBody& o = *c.owner;
                const uint32_t stamp = c.curTouchStamp;
                uint32_t* stamps = c.midTouchStamp.data();
                const float gap = o.frameMargin * 0.5f;
                const float gapPlus = gap + 0.005f;
                const float maxH = gap > kReach ? gap : kReach;
                const float maxQ = maxH * maxH + kCellSq + 1e-6f;
                for (int32_t h = 0; h < hc; h++) {
                    const SgMidHit& mh = list[h];
                    int32_t hit = mh.hit;
                    float by = mh.by;
                    if (stamps[mh.a] == stamp || stamps[mh.b] == stamp || (mh.isTri && stamps[mh.d] == stamp)) {
                        float ha = c.high[mh.a], hb = c.high[mh.b], low = ha < hb ? ha : hb;
                        if (mh.isTri && c.high[mh.d] < low) low = c.high[mh.d];
                        if (low > 0.035f) continue;
                        float pax = c.wx[mh.a], pay = c.wy[mh.a], paz = c.wz[mh.a];
                        float pbx = c.wx[mh.b], pby = c.wy[mh.b], pbz = c.wz[mh.b];
                        float ex0 = pax - pbx, ey0 = pay - pby, ez0 = paz - pbz;
                        float farSq = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
                        float x, y, z, sx, sy, sz;
                        if (mh.isTri) {
                            float pdx = c.wx[mh.d], pdy = c.wy[mh.d], pdz = c.wz[mh.d];
                            float ex1 = pax - pdx, ey1 = pay - pdy, ez1 = paz - pdz;
                            float f1 = ex1 * ex1 + ey1 * ey1 + ez1 * ez1;
                            if (f1 > farSq) farSq = f1;
                            if (low > gapPlus + farSq * 3.5f) continue;
                            sx = c.sx[mh.a] * mh.u + c.sx[mh.b] * mh.v + c.sx[mh.d] * mh.w;
                            sy = c.sy[mh.a] * mh.u + c.sy[mh.b] * mh.v + c.sy[mh.d] * mh.w;
                            sz = c.sz[mh.a] * mh.u + c.sz[mh.b] * mh.v + c.sz[mh.d] * mh.w;
                            x = pax * mh.u + pbx * mh.v + pdx * mh.w;
                            y = pay * mh.u + pby * mh.v + pdy * mh.w;
                            z = paz * mh.u + pbz * mh.v + pdz * mh.w;
                        } else {
                            if (low > gapPlus + farSq * 3.5f) continue;
                            sx = c.sx[mh.a] * mh.u + c.sx[mh.b] * mh.v;
                            sy = c.sy[mh.a] * mh.u + c.sy[mh.b] * mh.v;
                            sz = c.sz[mh.a] * mh.u + c.sz[mh.b] * mh.v;
                            x = pax * mh.u + pbx * mh.v;
                            y = pay * mh.u + pby * mh.v;
                            z = paz * mh.u + pbz * mh.v;
                        }
                        float lSq = sx * sx + sy * sy + sz * sz;
                        if (lSq < 1e-10f) continue;
                        float invL = 1.0f / std::sqrt(lSq);
                        sx *= invL; sy *= invL; sz *= invL;
                        float height;
                        if (!skin_query(o, x, y, z, sx, sy, sz, 1, maxQ, hit, height)) continue;
                        if (height >= gap || height < -kReach) continue;
                        float ex = x - o.gxA[hit], ey = y - o.gyA[hit], ez = z - o.gzA[hit];
                        if (ex * ex + ey * ey + ez * ez - height * height > kCellSq) continue;
                        by = (gap - height) * mh.invNorm;
                    }
                    shift_pt(o, c, mh.a, hit, by * mh.u);
                    shift_pt(o, c, mh.b, hit, by * mh.v);
                    stamps[mh.a] = stamp;
                    stamps[mh.b] = stamp;
                    if (mh.w > 0.0f) { shift_pt(o, c, mh.d, hit, by * mh.w); stamps[mh.d] = stamp; }
                    c.roundHits++;
                    totalMidHits++;
                }
            }
            aMidApp += qpc_now() - p2;
        }

        int64_t sm0 = qpc_now();
        g_batch.smoothCloths.clear();
        int32_t maxSmooth = 0;
        for (SgCloth* c : g_batch.roundCloths) {
            if (c->roundHits == 0) { c->roundActive = 0; continue; }
            c->anyMoved = 1;
            if (round < 2) {
                int32_t sr = round == 0 ? c->owner->spread : (c->owner->spread < 3 ? c->owner->spread : 3);
                if (sr > 0) {
                    c->smoothRounds = sr;
                    if (sr > maxSmooth) maxSmooth = sr;
                    g_batch.smoothCloths.push_back(c);
                }
            }
        }
        int32_t sCloths = static_cast<int32_t>(g_batch.smoothCloths.size());
        if (round < 2 && sCloths > 0 && maxSmooth > 0) {
            bool perCloth = (g_batch.smoothMode == 1) || (g_batch.smoothMode == 0 && sCloths >= 4);
            if (perCloth) {
                if (round == 0) lastSc = sCloths;
                g_pool.run(sCloths, task_smooth_cloth, nullptr, true);
            } else {
                g_batch.smoothChunks.clear();
                for (SgCloth* c : g_batch.smoothCloths) {
                    for (int32_t s = 0; s < c->count; s += kSmoothChunkSize) {
                        int32_t e = s + kSmoothChunkSize; if (e > c->count) e = c->count;
                        g_batch.smoothChunks.push_back(SmoothChunk{c, s, e});
                    }
                }
                int32_t sc = static_cast<int32_t>(g_batch.smoothChunks.size());
                if (round == 0) lastSc = sc;
                for (int32_t sr = 0; sr < maxSmooth; sr++) {
                    g_batch.smoothIter = sr;
                    g_pool.run(sc, task_smooth_chunk, nullptr, true);
                    for (SgCloth* c : g_batch.smoothCloths) if (sr < c->smoothRounds) swap_disp(*c);
                }
            }
        }
        aSmooth += qpc_now() - sm0;
    }

    int64_t bw0 = qpc_now();
    g_pool.run(totalCloths, task_write_cloth, nullptr, keepWarmAfter != 0);
    int64_t bw1 = qpc_now();

    for (SgCloth* c : g_batch.cloths) c->active = 0;

    if (outTimings) {
        outTimings->skinCarryMs = (bt1 - bt0) * g_qpcToMs;
        outTimings->pushMs = aPush * g_qpcToMs;
        outTimings->midMs = aMid * g_qpcToMs;
        outTimings->midAppMs = aMidApp * g_qpcToMs;
        outTimings->smoothMs = aSmooth * g_qpcToMs;
        outTimings->writeMs = (bw1 - bw0) * g_qpcToMs;
        outTimings->pushChunks = lastPc;
        outTimings->midChunks = lastMc;
        outTimings->smoothChunks = lastSc;
        outTimings->rounds = roundsRun;
        outTimings->midHits = totalMidHits;
    }
}

__declspec(dllexport) void* sg_garment_create(
    int32_t nodeCount, const int32_t* parents, const int32_t* localParents, const int32_t* rootOf,
    const uint8_t* surfaceNodes, const uint8_t* nodeHasTransform,
    int32_t linkCount, const SgLink* links,
    int32_t panelCount, const SgPanel* panels,
    int32_t hemCount, const SgHem* hemRing,
    int32_t sideCount, const SgSideStatic* sides,
    int32_t colliderCount, const uint8_t* isNativeCol, const uint8_t* isLocalPatch,
    int32_t chainCount, const SgChainStatic* chains)
{
    auto* g = new sg_garment::Garment();
    g->nodeCount = nodeCount;
    g->colliderCount = colliderCount;
    g->chainCount = chainCount;
    if (nodeCount > 0) {
        g->parents.assign(parents, parents + nodeCount);
        g->localParents.assign(localParents, localParents + nodeCount);
        g->rootOf.assign(rootOf, rootOf + nodeCount);
        g->surfaceNodes.assign(surfaceNodes, surfaceNodes + nodeCount);
        g->nodeHasTransform.assign(nodeHasTransform, nodeHasTransform + nodeCount);
    }
    if (linkCount > 0) g->links.assign(links, links + linkCount);
    if (panelCount > 0) g->panels.assign(panels, panels + panelCount);
    if (hemCount > 0) g->hemRing.assign(hemRing, hemRing + hemCount);
    if (sideCount > 0) {
        g->sidesStatic.assign(sides, sides + sideCount);
        g->sideNormals.resize(sideCount);
    }
    if (colliderCount > 0) {
        g->isNativeCol.assign(isNativeCol, isNativeCol + colliderCount);
        g->isLocalPatch.assign(isLocalPatch, isLocalPatch + colliderCount);
        g->lastCaps.resize(colliderCount);
        g->hasLastCap.assign(colliderCount, 0);
        g->drapeCaps.resize(colliderCount);
        g->solverCaps.resize(colliderCount);
        g->drapeCapIn.resize(colliderCount);
    }
    if (chainCount > 0) {
        g->chains.assign(chains, chains + chainCount);
        g->chainIn.resize(chainCount);
    }
    g->heldNodes.assign(nodeCount, 0);
    g->lastRef.resize(nodeCount);
    g->refMats.assign(static_cast<size_t>(nodeCount) * 16, 0.0f);
    g->refPos.resize(nodeCount);
    g->restPose.resize(nodeCount);
    g->drapedPose.resize(nodeCount);
    g->hungPose.resize(nodeCount);
    g->nodeRadius.resize(nodeCount);
    g->linkLen.resize(linkCount);
    g->nodes.resize(nodeCount);
    g->sweepStarts.resize(nodeCount);
    g->contactCorr.resize(nodeCount);
    g->nodeIn.resize(nodeCount);
    g->outPos.assign(static_cast<size_t>(nodeCount) * 3, 0.0f);
    g->outPrev.assign(static_cast<size_t>(nodeCount) * 3, 0.0f);
    size_t slots = static_cast<size_t>(colliderCount) * static_cast<size_t>(nodeCount);
    g->outDeficit.assign(slots, 0.0f);
    g->outOutward.assign(slots * 3, 0.0f);
    g->activeCaps.reserve(colliderCount);
    g->activeCapIdx.reserve(colliderCount);
    return g;
}

__declspec(dllexport) void sg_garment_destroy(void* handle) {
    delete static_cast<sg_garment::Garment*>(handle);
}

__declspec(dllexport) void sg_garment_sync_in(
    void* handle, const uint8_t* held, const SgCapsuleIn* lastCaps, const uint8_t* hasLast,
    const float* lastRef, int32_t hasLastRef, int32_t forceReset, float stuckTime, float recoveryCooldown,
    int32_t solverRec, int32_t garmentRec)
{
    auto* g = static_cast<sg_garment::Garment*>(handle);
    if (!g) return;
    if (held && g->nodeCount > 0) std::memcpy(g->heldNodes.data(), held, g->nodeCount);
    if (lastCaps && hasLast && g->colliderCount > 0) {
        for (int32_t c = 0; c < g->colliderCount; c++) {
            g->hasLastCap[c] = hasLast[c];
            g->lastCaps[c] = sg_garment::Capsule{
                sg_garment::Vec3(lastCaps[c].ax, lastCaps[c].ay, lastCaps[c].az),
                sg_garment::Vec3(lastCaps[c].bx, lastCaps[c].by, lastCaps[c].bz),
                sg_garment::Vec3(lastCaps[c].ax, lastCaps[c].ay, lastCaps[c].az),
                sg_garment::Vec3(lastCaps[c].bx, lastCaps[c].by, lastCaps[c].bz),
                lastCaps[c].radius, lastCaps[c].surfaceOnly};
        }
    }
    if (lastRef && g->nodeCount > 0) {
        for (int32_t i = 0; i < g->nodeCount; i++)
            g->lastRef[i] = sg_garment::Vec3(lastRef[i * 3], lastRef[i * 3 + 1], lastRef[i * 3 + 2]);
    }
    g->hasLastRef = hasLastRef != 0;
    g->forceReset = forceReset != 0;
    g->stuckTime = stuckTime;
    g->recoveryCooldown = recoveryCooldown;
    g->solverRecoveries = solverRec;
    g->garmentRecoveries = garmentRec;
}

__declspec(dllexport) void sg_garment_prepare(
    void* handle, const SgGarmentParams* params,
    const SgChainFrame* chainsIn, const SgNodeFrame* nodesIn,
    const SgCapsuleIn* drapeCaps, const SgCapsuleIn* torsoCaps,
    const float* sideRots4, const SgBodyCollider* bodyCols)
{
    auto* g = static_cast<sg_garment::Garment*>(handle);
    g->p = *params;
    if (g->chainCount > 0) std::memcpy(g->chainIn.data(), chainsIn, static_cast<size_t>(g->chainCount) * sizeof(SgChainFrame));
    if (g->nodeCount > 0) std::memcpy(g->nodeIn.data(), nodesIn, static_cast<size_t>(g->nodeCount) * sizeof(SgNodeFrame));
    if (g->colliderCount > 0) std::memcpy(g->drapeCapIn.data(), drapeCaps, static_cast<size_t>(g->colliderCount) * sizeof(SgCapsuleIn));
    if (params->torsoCount > 0 && torsoCaps) {
        if (static_cast<int32_t>(g->torsoCapIn.size()) < params->torsoCount) g->torsoCapIn.resize(params->torsoCount);
        std::memcpy(g->torsoCapIn.data(), torsoCaps, static_cast<size_t>(params->torsoCount) * sizeof(SgCapsuleIn));
    }
    if (params->sideFrameCount > 0 && sideRots4) {
        size_t need = static_cast<size_t>(params->sideFrameCount) * 4;
        if (g->sideRotIn.size() < need) g->sideRotIn.resize(need);
        std::memcpy(g->sideRotIn.data(), sideRots4, need * sizeof(float));
    }
    if (params->bodyColliderTotal > 0 && bodyCols) {
        if (static_cast<int32_t>(g->bodyColsIn.size()) < params->bodyColliderTotal) g->bodyColsIn.resize(params->bodyColliderTotal);
        std::memcpy(g->bodyColsIn.data(), bodyCols, static_cast<size_t>(params->bodyColliderTotal) * sizeof(SgBodyCollider));
    }
}

__declspec(dllexport) void sg_garment_read_out(
    void* handle, SgGarmentOut* out, float* outPos, float* outPrev, uint8_t* outHeld,
    float* outDeficit, float* outOutward, int32_t wantDrape)
{
    auto* g = static_cast<sg_garment::Garment*>(handle);
    if (out) *out = g->out;
    if (outPos && g->nodeCount > 0) std::memcpy(outPos, g->outPos.data(), static_cast<size_t>(g->nodeCount) * 3 * sizeof(float));
    if (outPrev && g->nodeCount > 0) std::memcpy(outPrev, g->outPrev.data(), static_cast<size_t>(g->nodeCount) * 3 * sizeof(float));
    if (outHeld && g->nodeCount > 0) std::memcpy(outHeld, g->heldNodes.data(), g->nodeCount);
    if (wantDrape) {
        if (outDeficit && !g->outDeficit.empty()) std::memcpy(outDeficit, g->outDeficit.data(), g->outDeficit.size() * sizeof(float));
        if (outOutward && g->out.draped && !g->outOutward.empty()) std::memcpy(outOutward, g->outOutward.data(), g->outOutward.size() * sizeof(float));
    }
}

__declspec(dllexport) void sg_run_phase2(
    int32_t garmentCount, void* const* garments,
    int32_t bodyCount, void* const* bodies,
    int32_t keepWarmAfter)
{
    struct Phase2Ctx {
        int32_t gc;
        void* const* g;
        void* const* b;
    } ctx{garmentCount, garments, bodies};
    auto fn = [](int32_t idx, void* c) {
        auto* p = static_cast<Phase2Ctx*>(c);
        if (idx < p->gc) {
            auto* g = static_cast<sg_garment::Garment*>(p->g[idx]);
            if (g) g->compute();
        } else {
            sg_body_compute(p->b[idx - p->gc]);
        }
    };
    g_pool.run(garmentCount + bodyCount, fn, &ctx, keepWarmAfter != 0);
}

} // extern "C"
