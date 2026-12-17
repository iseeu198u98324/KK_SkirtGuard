#pragma once
// Line-for-line native C++ port of SkirtGuard.Core (Vector, Geometry, Drape, NativeStep, Solver)
// plus Garment.ComputeStep and BoneAdapter.FinishCacheMath for /O2 /arch:AVX2 /fp:precise.

#pragma pack(push, 8)
struct SgLink {
    int32_t a, b;
    float strength, rest;
    uint8_t bending, tensionOnly, _p0, _p1;
};

struct SgPanel { int32_t a, b, c; };
struct SgHem { int32_t node, left, right; };

struct SgSideStatic {
    int32_t node, collider, frameIdx;
    float lx, ly, lz;
};

struct SgChainStatic {
    int32_t offset, count;
    uint8_t rootParentDirect, rootIsTransform0, _p0, _p1;
};

struct SgCapsuleIn {
    float ax, ay, az;
    float bx, by, bz;
    float radius;
    uint8_t surfaceOnly, _p0, _p1, _p2;
};

struct SgBodyCollider {
    float ax, ay, az;
    float bx, by, bz;
    float radius;
    uint8_t inside, _p0, _p1, _p2;
};

struct SgChainFrame {
    float rootParentMat[16]; // column-major
    float cachedScale, cachedWeight, cachedObjectScale;
    float rootPx, rootPy, rootPz;
    float forceX, forceY, forceZ;
    float moveX, moveY, moveZ;
    int32_t freezeAxis; // 0=None, 1=X, 2=Y, 3=Z
    int32_t bcStart, bcCount;
    int32_t _pad;
};

struct SgNodeFrame {
    float posX, posY, posZ;
    float prevX, prevY, prevZ;
    float scaleX, scaleY, scaleZ;
    float initPx, initPy, initPz;
    float initQx, initQy, initQz, initQw;
    float endOx, endOy, endOz;
    float damp, elast, stiff, inert, radius;
    float fbMat[16]; // only used if mode == 3
    float fbPos[3];  // only used if mode == 3 or 4
    uint8_t mode;    // 0=rootParentDirect, 1=directParent, 2=endOffset, 3=fallbackMat, 4=fallbackPosOnly
    uint8_t _p0, _p1, _p2;
};

struct SgGarmentParams {
    float margin, strength, deltaTime;
    float drapeSlack, stuckDepth, stuckSeconds, recoveryCooldown;
    float maxContactCorrection, maxSweepCorrection, maxSurfaceExtra, hemSmoothing, referenceJump;
    int32_t steps, iterations, substeps;
    int32_t sideFrameCount, torsoCount, bodyColliderTotal;
    uint8_t reset, drape, hang, allowDeficit, oneSide, heldRelax;
    uint8_t settle, nodeCollision, panelCollision, parentSide, useSides, useBending, useSeams, useSurfaceExtra;
    uint8_t _p0, _p1;
};

struct SgGarmentOut {
    int32_t contacts;
    int32_t solverRecoveries;
    int32_t garmentRecoveries;
    int32_t draped;
    int32_t forceReset;
    float stuckTime;
    float recoveryCooldown;
    int32_t _pad;
    double layMs;
    double portMs;
    double solveMs;
};
#pragma pack(pop)

namespace sg_garment {

struct Vec3 {
    float x, y, z;
    __forceinline Vec3() : x(0), y(0), z(0) {}
    __forceinline Vec3(float a, float b, float c) : x(a), y(b), z(c) {}
};

__forceinline Vec3 operator+(Vec3 a, Vec3 b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
__forceinline Vec3 operator-(Vec3 a, Vec3 b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
__forceinline Vec3 operator-(Vec3 a) { return Vec3(-a.x, -a.y, -a.z); }
__forceinline Vec3 operator*(Vec3 a, float s) { return Vec3(a.x * s, a.y * s, a.z * s); }
__forceinline float vdot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
__forceinline Vec3 vcross(Vec3 a, Vec3 b) { return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
__forceinline float vlenSq(Vec3 a) { return a.x * a.x + a.y * a.y + a.z * a.z; }
__forceinline float vlen(Vec3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
__forceinline bool vfinite(Vec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
__forceinline Vec3 vunit(Vec3 a, Vec3 fb) { float n = vlen(a); return n > 0.000001f ? a * (1.0f / n) : fb; }
__forceinline Vec3 vlerp(Vec3 a, Vec3 b, float t) { return Vec3(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t); }
__forceinline float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }
__forceinline float min4(float a, float b, float c, float d) { float m = a < b ? a : b; float n = c < d ? c : d; return m < n ? m : n; }
__forceinline float max4(float a, float b, float c, float d) { float m = a > b ? a : b; float n = c > d ? c : d; return m > n ? m : n; }

__forceinline void make_trs_cm(float px, float py, float pz, float qx, float qy, float qz, float qw, float sx, float sy, float sz, float* out) {
    float x = qx * 2.0f, y = qy * 2.0f, z = qz * 2.0f;
    float xx = qx * x, yy = qy * y, zz = qz * z;
    float xy = qx * y, xz = qx * z, yz = qy * z;
    float wx = qw * x, wy = qw * y, wz = qw * z;
    // Column-major: out[col * 4 + row]
    out[0] = (1.0f - (yy + zz)) * sx; out[1] = (xy + wz) * sx; out[2] = (xz - wy) * sx; out[3] = 0.0f;
    out[4] = (xy - wz) * sy; out[5] = (1.0f - (xx + zz)) * sy; out[6] = (yz + wx) * sy; out[7] = 0.0f;
    out[8] = (xz + wy) * sz; out[9] = (yz - wx) * sz; out[10] = (1.0f - (xx + yy)) * sz; out[11] = 0.0f;
    out[12] = px; out[13] = py; out[14] = pz; out[15] = 1.0f;
}

__forceinline void mul4x4_cm(const float* __restrict a, const float* __restrict b, float* __restrict out) {
    for (int c = 0; c < 4; c++) {
        float b0 = b[c * 4 + 0], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
        out[c * 4 + 0] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
        out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
        out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
        out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
}

__forceinline Vec3 on_segment(Vec3 p, Vec3 a, Vec3 b, float& t) {
    Vec3 d = b - a;
    float dSq = vlenSq(d);
    if (dSq > 1e-12f) {
        t = clamp01(((p.x - a.x) * d.x + (p.y - a.y) * d.y + (p.z - a.z) * d.z) / dSq);
    } else t = 0.0f;
    return Vec3(a.x + d.x * t, a.y + d.y * t, a.z + d.z * t);
}

__forceinline Vec3 on_segment(Vec3 p, Vec3 a, Vec3 b) { float t; return on_segment(p, a, b, t); }

__forceinline Vec3 on_segment_fast(Vec3 p, Vec3 a, Vec3 d, float invDSq) {
    if (invDSq <= 0.0f) return a;
    float u = ((p.x - a.x) * d.x + (p.y - a.y) * d.y + (p.z - a.z) * d.z) * invDSq;
    if (u <= 0.0f) return a;
    if (u >= 1.0f) return Vec3(a.x + d.x, a.y + d.y, a.z + d.z);
    return Vec3(a.x + d.x * u, a.y + d.y * u, a.z + d.z * u);
}

__forceinline bool bounds_overlap2(float minX, float maxX, float minY, float maxY, float minZ, float maxZ, Vec3 x, Vec3 y) {
    if ((x.x > y.x ? x.x : y.x) < minX || (x.x < y.x ? x.x : y.x) > maxX) return false;
    if ((x.y > y.y ? x.y : y.y) < minY || (x.y < y.y ? x.y : y.y) > maxY) return false;
    return (x.z > y.z ? x.z : y.z) >= minZ && (x.z < y.z ? x.z : y.z) <= maxZ;
}

__forceinline bool bounds_overlap3(float minX, float maxX, float minY, float maxY, float minZ, float maxZ, Vec3 x, Vec3 y, Vec3 z) {
    float hiX = x.x > y.x ? x.x : y.x; if (z.x > hiX) hiX = z.x; if (hiX < minX) return false;
    float loX = x.x < y.x ? x.x : y.x; if (z.x < loX) loX = z.x; if (loX > maxX) return false;
    float hiY = x.y > y.y ? x.y : y.y; if (z.y > hiY) hiY = z.y; if (hiY < minY) return false;
    float loY = x.y < y.y ? x.y : y.y; if (z.y < loY) loY = z.y; if (loY > maxY) return false;
    float hiZ = x.z > y.z ? x.z : y.z; if (z.z > hiZ) hiZ = z.z; if (hiZ < minZ) return false;
    float loZ = x.z < y.z ? x.z : y.z; if (z.z < loZ) loZ = z.z; return loZ <= maxZ;
}

__forceinline void closest_segments(Vec3 a, Vec3 b, Vec3 c, Vec3 d, float& s, float& t, Vec3& p, Vec3& q) {
    Vec3 u = b - a, v = d - c, r = a - c;
    float aa = vlenSq(u), ee = vlenSq(v), f = vdot(v, r);
    if (aa <= 1e-12f && ee <= 1e-12f) { s = t = 0.0f; }
    else if (aa <= 1e-12f) { s = 0.0f; t = clamp01(f / ee); }
    else {
        float cc = vdot(u, r);
        if (ee <= 1e-12f) { t = 0.0f; s = clamp01(-cc / aa); }
        else {
            float bb = vdot(u, v), den = aa * ee - bb * bb;
            s = den > 1e-12f ? clamp01((bb * f - cc * ee) / den) : 0.0f;
            t = (bb * s + f) / ee;
            if (t < 0.0f) { t = 0.0f; s = clamp01(-cc / aa); }
            else if (t > 1.0f) { t = 1.0f; s = clamp01((bb - cc) / aa); }
        }
    }
    p = a + u * s;
    q = c + v * t;
}

__forceinline Vec3 closest_triangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c, Vec3& bary) {
    Vec3 ab = b - a, ac = c - a, ap = p - a;
    if (vlenSq(vcross(ab, ac)) < 1e-12f) {
        float t; Vec3 q = on_segment(p, a, b, t); bary = Vec3(1.0f - t, t, 0.0f);
        Vec3 r = on_segment(p, b, c, t);
        if (vlenSq(r - p) < vlenSq(q - p)) { q = r; bary = Vec3(0.0f, 1.0f - t, t); }
        r = on_segment(p, c, a, t);
        if (vlenSq(r - p) < vlenSq(q - p)) { q = r; bary = Vec3(t, 0.0f, 1.0f - t); }
        return q;
    }
    float d1 = vdot(ab, ap), d2 = vdot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) { bary = Vec3(1, 0, 0); return a; }
    Vec3 bp = p - b; float d3 = vdot(ab, bp), d4 = vdot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) { bary = Vec3(0, 1, 0); return b; }
    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) { float v = d1 / (d1 - d3); bary = Vec3(1.0f - v, v, 0.0f); return a + ab * v; }
    Vec3 cp = p - c; float d5 = vdot(ab, cp), d6 = vdot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) { bary = Vec3(0, 0, 1); return c; }
    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) { float w = d2 / (d2 - d6); bary = Vec3(1.0f - w, 0.0f, w); return a + ac * w; }
    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && d4 - d3 >= 0.0f && d5 - d6 >= 0.0f) { float w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); bary = Vec3(0.0f, 1.0f - w, w); return b + (c - b) * w; }
    float inv = 1.0f / (va + vb + vc), v2 = vb * inv, w2 = vc * inv;
    bary = Vec3(1.0f - v2 - w2, v2, w2);
    return a + ab * v2 + ac * w2;
}

__forceinline void segment_triangle(Vec3 start, Vec3 end, Vec3 a, Vec3 b, Vec3 c, Vec3& surface, Vec3& axis, Vec3& bary) {
    Vec3 normal = vcross(b - a, c - a), travel = end - start;
    float den = vdot(normal, travel);
    if (std::fabs(den) > 1e-9f) {
        float t = vdot(normal, a - start) / den;
        if (t >= 0.0f && t <= 1.0f) {
            Vec3 inter = start + travel * t;
            Vec3 hit = closest_triangle(inter, a, b, c, bary);
            if (vlenSq(hit - inter) < 1e-10f) { surface = hit; axis = inter; return; }
        }
    }
    surface = closest_triangle(start, a, b, c, bary); axis = start;
    float best = vlenSq(surface - axis);
    Vec3 weights; Vec3 next = closest_triangle(end, a, b, c, weights);
    float dist = vlenSq(next - end);
    if (dist < best) { best = dist; surface = next; axis = end; bary = weights; }
    float s, u; Vec3 p, q;
    closest_segments(a, b, start, end, s, u, p, q);
    dist = vlenSq(p - q);
    if (dist < best) { best = dist; surface = p; axis = q; bary = Vec3(1.0f - s, s, 0.0f); }
    closest_segments(b, c, start, end, s, u, p, q);
    dist = vlenSq(p - q);
    if (dist < best) { best = dist; surface = p; axis = q; bary = Vec3(0.0f, 1.0f - s, s); }
    closest_segments(c, a, start, end, s, u, p, q);
    if (vlenSq(p - q) < best) { surface = p; axis = q; bary = Vec3(s, 0.0f, 1.0f - s); }
}

__forceinline Vec3 mirror_dir(Vec3 radial, Vec3 side) {
    if (vlenSq(radial) < 1e-12f) return side;
    Vec3 r = vunit(radial, side);
    float along = vdot(r, side);
    if (along >= 0.0f) return r;
    return vunit(r - side * (2.0f * along), side);
}

__forceinline Vec3 outside_normal(Vec3 parent, Vec3 a, Vec3 b, Vec3 radial) {
    Vec3 side = parent - on_segment(parent, a, b);
    Vec3 axis = b - a;
    if (vlenSq(axis) > 1e-12f) { axis = vunit(axis, Vec3()); side = side - axis * vdot(side, axis); }
    bool hasSide = vlenSq(side) > 1e-10f;
    if (vlenSq(radial) < 1e-12f) return hasSide ? vunit(side, Vec3(0, 0, 1)) : Vec3(0, 0, 1);
    Vec3 r = vunit(radial, Vec3(0, 0, 1));
    if (!hasSide) return r;
    Vec3 s = vunit(side, Vec3(0, 0, 1));
    float along = vdot(r, s);
    if (along >= 0.0f) return r;
    return vunit(r - s * (2.0f * along), s);
}

struct Capsule {
    Vec3 a, b, oldA, oldB;
    float radius;
    uint8_t surfaceOnly;
};

struct Node {
    Vec3 pos, prev, ref;
    float invMass, radius;
};

struct ActiveCap {
    int32_t idx;
    Vec3 a, b, segD;
    float invSegDSq, radius;
    float minX, maxX, minY, maxY, minZ, maxZ;
};

struct ChainParticle {
    Vec3 pos, prev, rest, freezeNormal;
    float damp, elast, stiff, inert, radius, restLen;
    int32_t parent;
};

struct Garment {
    // Static
    int32_t nodeCount = 0, colliderCount = 0, chainCount = 0;
    std::vector<int32_t> parents, localParents, rootOf;
    std::vector<uint8_t> surfaceNodes, isNativeCol, isLocalPatch;
    std::vector<SgLink> links;
    std::vector<SgPanel> panels;
    std::vector<SgHem> hemRing;
    std::vector<SgSideStatic> sidesStatic;
    std::vector<SgChainStatic> chains;
    std::vector<uint8_t> nodeHasTransform;

    // Persistent across frames
    std::vector<uint8_t> heldNodes;
    std::vector<Vec3> lastRef;
    std::vector<Capsule> lastCaps;
    std::vector<uint8_t> hasLastCap;
    bool hasLastRef = false;
    bool forceReset = false;
    float stuckTime = 0.0f;
    float recoveryCooldown = 0.0f;
    int32_t garmentRecoveries = 0;
    int32_t solverRecoveries = 0;

    // Scratch per frame
    std::vector<float> refMats; // nodeCount * 16
    std::vector<Vec3> refPos, restPose, drapedPose, hungPose, sideNormals;
    std::vector<float> nodeRadius, linkLen;
    std::vector<Capsule> drapeCaps, solverCaps, torsoCaps;
    std::vector<ActiveCap> activeCaps;
    std::vector<int32_t> activeCapIdx;
    std::vector<Node> nodes;
    std::vector<Vec3> sweepStarts, contactCorr, chainRigRest;
    std::vector<ChainParticle> chainP;

    // Pinned / copied inputs for current frame
    SgGarmentParams p{};
    std::vector<SgChainFrame> chainIn;
    std::vector<SgNodeFrame> nodeIn;
    std::vector<SgCapsuleIn> drapeCapIn;
    std::vector<SgCapsuleIn> torsoCapIn;
    std::vector<float> sideRotIn; // sideFrameCount * 4
    std::vector<SgBodyCollider> bodyColsIn;

    // Output buffers owned by managed caller (or copied back after phase2)
    std::vector<float> outPos;     // nodeCount * 3
    std::vector<float> outPrev;    // nodeCount * 3
    std::vector<float> outDeficit; // colliderCount * nodeCount
    std::vector<float> outOutward; // colliderCount * nodeCount * 3
    SgGarmentOut out{};

    int32_t contacts = 0;

    __forceinline float extra(int32_t c, int32_t n) const {
        return -outDeficit[c * nodeCount + n]; // UseSurfaceExtra is always false on native path
    }

    __forceinline Vec3 fallback(Vec3 ref, Vec3 a, Vec3 b) const {
        return vunit(ref - on_segment(ref, a, b), Vec3(0, 0, 1));
    }

    __forceinline Vec3 contact_normal(int32_t c, int32_t a, int32_t b, int32_t k, Vec3 w, int32_t lead, Vec3 p0, Vec3 p1, Vec3 radial) const {
        if (p.oneSide && out.draped) {
            int32_t n = nodeCount;
            const float* ow = outOutward.data();
            int32_t i0 = (c * n + a) * 3;
            Vec3 s(ow[i0] * w.x, ow[i0 + 1] * w.x, ow[i0 + 2] * w.x);
            if (b >= 0) {
                int32_t i1 = (c * n + b) * 3;
                s.x += ow[i1] * w.y; s.y += ow[i1 + 1] * w.y; s.z += ow[i1 + 2] * w.y;
            }
            if (k >= 0) {
                int32_t i2 = (c * n + k) * 3;
                s.x += ow[i2] * w.z; s.y += ow[i2 + 1] * w.z; s.z += ow[i2 + 2] * w.z;
            }
            if (vlenSq(s) > 1e-6f) return mirror_dir(radial, vunit(s, Vec3()));
        }
        int32_t parent = p.parentSide ? parents[lead] : -1;
        if (parent >= 0) {
            Vec3 pp = nodes[parent].pos;
            Vec3 side = pp - on_segment(pp, p0, p1);
            Vec3 axis = p1 - p0;
            if (vlenSq(axis) > 1e-12f) { axis = vunit(axis, Vec3()); side = side - axis * vdot(side, axis); }
            if (vlenSq(side) > 1e-10f && (vlenSq(radial) < 1e-10f || vdot(radial, side) < 0.0f))
                return vunit(side, Vec3(0, 0, 1));
        }
        return vunit(radial, fallback(nodes[lead].ref, p0, p1));
    }

    __forceinline void move_node(int32_t i, Vec3 delta) {
        if (nodes[i].invMass <= 0.0f || !vfinite(delta)) return;
        nodes[i].pos = nodes[i].pos + delta;
        nodes[i].prev = nodes[i].prev + delta;
    }

    __forceinline void contact_move(int32_t i, Vec3 delta) {
        if (nodes[i].invMass <= 0.0f || !vfinite(delta)) return;
        Vec3 total = contactCorr[i] + delta;
        if (p.maxContactCorrection > 0.0f) {
            float tSq = vlenSq(total);
            if (tSq > p.maxContactCorrection * p.maxContactCorrection)
                total = total * (p.maxContactCorrection / std::sqrt(tSq));
        }
        delta = total - contactCorr[i];
        contactCorr[i] = total;
        if (vlenSq(delta) <= 0.0f) return;
        move_node(i, delta);
        Vec3 normal = vunit(delta, Vec3());
        Vec3 vel = nodes[i].pos - nodes[i].prev;
        float inward = vdot(vel, normal);
        if (inward < 0.0f) nodes[i].prev = nodes[i].prev + normal * inward;
    }

    __forceinline void sweep_move(int32_t i, Vec3 delta) {
        if (nodes[i].invMass <= 0.0f || !vfinite(delta)) return;
        Vec3 target = nodes[i].pos + delta;
        Vec3 corr = target - sweepStarts[i];
        if (p.maxSweepCorrection > 0.0f) {
            float cSq = vlenSq(corr);
            if (cSq > p.maxSweepCorrection * p.maxSweepCorrection)
                target = sweepStarts[i] + corr * (p.maxSweepCorrection / std::sqrt(cSq));
        }
        contact_move(i, target - nodes[i].pos);
    }

    __forceinline void distribute(int32_t a, int32_t b, int32_t c, Vec3 w, Vec3 delta) {
        float wa = nodes[a].invMass, wb = nodes[b].invMass, wc = c >= 0 ? nodes[c].invMass : 0.0f;
        float den = wa * w.x * w.x + wb * w.y * w.y + wc * w.z * w.z;
        if (den < 1e-9f) return;
        if (den < 0.1f) den = 0.1f;
        float invDen = 1.0f / den;
        contact_move(a, delta * (wa * w.x * invDen));
        contact_move(b, delta * (wb * w.y * invDen));
        if (c >= 0) contact_move(c, delta * (wc * w.z * invDen));
        contacts++;
    }

    __forceinline void distribute_sweep(int32_t a, int32_t b, int32_t c, Vec3 w, Vec3 delta) {
        float wa = nodes[a].invMass, wb = nodes[b].invMass, wc = c >= 0 ? nodes[c].invMass : 0.0f;
        float den = wa * w.x * w.x + wb * w.y * w.y + wc * w.z * w.z;
        if (den < 1e-9f) return;
        if (den < 0.1f) den = 0.1f;
        float invDen = 1.0f / den;
        sweep_move(a, delta * (wa * w.x * invDen));
        sweep_move(b, delta * (wb * w.y * invDen));
        if (c >= 0) sweep_move(c, delta * (wc * w.z * invDen));
        contacts++;
    }

    void sweep_surface(Vec3 a0, Vec3 b0, Vec3 a1, Vec3 b1, float speed,
                       float sMinX, float sMaxX, float sMinY, float sMaxY, float sMinZ, float sMaxZ,
                       float radius, int32_t i, int32_t j, int32_t k)
    {
        if (speed < 1e-7f) return;
        float ri = nodes[i].radius, rj = nodes[j].radius, rk = k >= 0 ? nodes[k].radius : 0.0f;
        float maxR = ri > rj ? ri : rj; if (rk > maxR) maxR = rk;
        radius += p.margin + maxR;
        Vec3 pi = nodes[i].pos, pj = nodes[j].pos, pk = k >= 0 ? nodes[k].pos : pj;
        if (!bounds_overlap3(sMinX - radius, sMaxX + radius, sMinY - radius, sMaxY + radius, sMinZ - radius, sMaxZ + radius, pi, pj, pk)) return;
        float t = 0.0f;
        for (int attempt = 0; attempt < 24; attempt++) {
            Vec3 a = vlerp(a0, a1, t), b = vlerp(b0, b1, t), point, axis, weights;
            if (k >= 0) segment_triangle(a, b, nodes[i].pos, nodes[j].pos, nodes[k].pos, point, axis, weights);
            else {
                float u, v; closest_segments(nodes[i].pos, nodes[j].pos, a, b, u, v, point, axis);
                weights = Vec3(1.0f - u, u, 0.0f);
            }
            float dist = vlen(point - axis);
            if (t == 0.0f && dist < radius) return;
            if (dist <= radius + 0.00001f) {
                float axisT; on_segment(axis, a, b, axisT);
                Vec3 end = vlerp(a1, b1, axisT);
                Vec3 motion = end - axis;
                Vec3 normal = vunit(point - axis, vunit(motion, Vec3(0, 0, 1)));
                if (vdot(motion, normal) > 0.0f) {
                    float push = vdot(end - point, normal) + radius;
                    if (push < 0.0f) push = 0.0f;
                    distribute_sweep(i, j, k, weights, normal * push);
                }
                return;
            }
            if (attempt == 23) {
                Vec3 normal = vunit(point - axis, Vec3(0, 0, 1));
                float d0 = vdot(a1 - point, normal), d1 = vdot(b1 - point, normal);
                float push = (d0 > d1 ? d0 : d1) + radius;
                if (push > 0.0f) distribute_sweep(i, j, k, weights, normal * push);
                return;
            }
            float step = (dist - radius) * 0.9f / speed;
            if (step < 0.000001f) step = 0.000001f;
            t += step;
            if (t > 1.0f) return;
        }
    }

    void sweep_cap(int32_t cIdx, float oldT, float t) {
        const Capsule& c = solverCaps[cIdx];
        if (c.radius <= 0.0f || c.surfaceOnly) return;
        Vec3 a0 = vlerp(c.oldA, c.a, oldT), b0 = vlerp(c.oldB, c.b, oldT);
        Vec3 a1 = vlerp(c.oldA, c.a, t), b1 = vlerp(c.oldB, c.b, t);
        float dASq = vlenSq(a1 - a0), dBSq = vlenSq(b1 - b0);
        float maxDSq = dASq > dBSq ? dASq : dBSq;
        float minTravel = c.radius * 0.2f;
        if (minTravel > 0.01f) minTravel = 0.01f;
        if (maxDSq < minTravel * minTravel) return;
        float speed = std::sqrt(maxDSq);
        float sMinX = min4(a0.x, b0.x, a1.x, b1.x), sMaxX = max4(a0.x, b0.x, a1.x, b1.x);
        float sMinY = min4(a0.y, b0.y, a1.y, b1.y), sMaxY = max4(a0.y, b0.y, a1.y, b1.y);
        float sMinZ = min4(a0.z, b0.z, a1.z, b1.z), sMaxZ = max4(a0.z, b0.z, a1.z, b1.z);
        for (const SgLink& lk : links) {
            if (!lk.bending) sweep_surface(a0, b0, a1, b1, speed, sMinX, sMaxX, sMinY, sMaxY, sMinZ, sMaxZ, c.radius, lk.a, lk.b, -1);
        }
        for (const SgPanel& pan : panels) {
            sweep_surface(a0, b0, a1, b1, speed, sMinX, sMaxX, sMinY, sMaxY, sMinZ, sMaxZ, c.radius, pan.a, pan.b, pan.c);
        }
        for (int32_t i = 0; i < nodeCount; i++) {
            if (nodes[i].invMass <= 0.0f) continue;
            Vec3 pt = nodes[i].pos;
            float radius = c.radius + nodes[i].radius + p.margin + extra(cIdx, i);
            if (pt.x < sMinX - radius || pt.x > sMaxX + radius
                || pt.y < sMinY - radius || pt.y > sMaxY + radius
                || pt.z < sMinZ - radius || pt.z > sMaxZ + radius) continue;
            Vec3 q0 = on_segment(pt, a0, b0), q1 = on_segment(pt, a1, b1);
            Vec3 normal = vunit(pt - q0, vunit(q1 - q0, Vec3(0, 0, 1)));
            Vec3 closest = on_segment(pt, q0, q1);
            if (vlenSq(pt - closest) > radius * radius || vdot(q1 - q0, normal) <= 0.0f) continue;
            float rm = radius - 0.001f;
            if (rm > 0.0f && vlenSq(pt - q0) < rm * rm) continue;
            sweep_move(i, q1 + normal * radius - pt);
            contacts++;
        }
    }

    void collide(float t, bool includeSurfaces) {
        float gMinX = 1e9f, gMinY = 1e9f, gMinZ = 1e9f, gMaxX = -1e9f, gMaxY = -1e9f, gMaxZ = -1e9f, maxNodeR = 0.0f;
        for (int32_t n = 0; n < nodeCount; n++) {
            Vec3 pt = nodes[n].pos;
            if (pt.x < gMinX) gMinX = pt.x; if (pt.x > gMaxX) gMaxX = pt.x;
            if (pt.y < gMinY) gMinY = pt.y; if (pt.y > gMaxY) gMaxY = pt.y;
            if (pt.z < gMinZ) gMinZ = pt.z; if (pt.z > gMaxZ) gMaxZ = pt.z;
            if (nodes[n].radius > maxNodeR) maxNodeR = nodes[n].radius;
        }
        float padBase = p.margin + maxNodeR + p.maxContactCorrection;
        const bool fullT = (t >= 1.0f);
        const float* deficit = outDeficit.data();

        for (int32_t c : activeCapIdx) {
            const Capsule& cap = solverCaps[c];
            Vec3 a = fullT ? cap.a : vlerp(cap.oldA, cap.a, t);
            Vec3 b = fullT ? cap.b : vlerp(cap.oldB, cap.b, t);
            float cMinX = a.x < b.x ? a.x : b.x, cMaxX = a.x > b.x ? a.x : b.x;
            float cMinY = a.y < b.y ? a.y : b.y, cMaxY = a.y > b.y ? a.y : b.y;
            float cMinZ = a.z < b.z ? a.z : b.z, cMaxZ = a.z > b.z ? a.z : b.z;
            float coarse = cap.radius + padBase;
            if (cMaxX + coarse < gMinX || cMinX - coarse > gMaxX
                || cMaxY + coarse < gMinY || cMinY - coarse > gMaxY
                || cMaxZ + coarse < gMinZ || cMinZ - coarse > gMaxZ) continue;
            const int32_t baseSlot = c * nodeCount;
            const float capRPlusM = cap.radius + p.margin;
            if (includeSurfaces) {
                for (const SgLink& lk : links) {
                    if (lk.bending) continue;
                    float ea = nodes[lk.a].radius - deficit[baseSlot + lk.a];
                    float eb = nodes[lk.b].radius - deficit[baseSlot + lk.b];
                    float bound = capRPlusM + (ea > eb ? ea : eb);
                    Vec3 pa = nodes[lk.a].pos, pb = nodes[lk.b].pos;
                    if (!bounds_overlap2(cMinX - bound, cMaxX + bound, cMinY - bound, cMaxY + bound, cMinZ - bound, cMaxZ + bound, pa, pb)) continue;
                    float u, v; Vec3 point, axis;
                    closest_segments(pa, pb, a, b, u, v, point, axis);
                    float r = capRPlusM + ea * (1.0f - u) + eb * u;
                    Vec3 d = point - axis;
                    if (r <= 0.0f || vlenSq(d) >= r * r) continue;
                    Vec3 w(1.0f - u, u, 0.0f);
                    Vec3 normal = contact_normal(c, lk.a, lk.b, -1, w, lk.b, a, b, d);
                    distribute(lk.a, lk.b, -1, w, axis + normal * r - point);
                }
                for (const SgPanel& pan : panels) {
                    float ea = nodes[pan.a].radius - deficit[baseSlot + pan.a];
                    float eb = nodes[pan.b].radius - deficit[baseSlot + pan.b];
                    float ec = nodes[pan.c].radius - deficit[baseSlot + pan.c];
                    float maxE = ea > eb ? ea : eb; if (ec > maxE) maxE = ec;
                    float bound = capRPlusM + maxE;
                    Vec3 pa = nodes[pan.a].pos, pb = nodes[pan.b].pos, pc = nodes[pan.c].pos;
                    if (!bounds_overlap3(cMinX - bound, cMaxX + bound, cMinY - bound, cMaxY + bound, cMinZ - bound, cMaxZ + bound, pa, pb, pc)) continue;
                    Vec3 point, axis, bary;
                    segment_triangle(a, b, pa, pb, pc, point, axis, bary);
                    float radius = capRPlusM + ea * bary.x + eb * bary.y + ec * bary.z;
                    Vec3 d = point - axis;
                    if (radius <= 0.0f || vlenSq(d) >= radius * radius) continue;
                    Vec3 normal = contact_normal(c, pan.a, pan.b, pan.c, bary, pan.b, a, b, d);
                    distribute(pan.a, pan.b, pan.c, bary, axis + normal * radius - point);
                }
            }
            if (p.nodeCollision) {
                Vec3 segD = b - a;
                float segDSq = vlenSq(segD);
                float invSegDSq = segDSq > 1e-12f ? 1.0f / segDSq : 0.0f;
                for (int32_t n = 0; n < nodeCount; n++) {
                    if (nodes[n].invMass <= 0.0f) continue;
                    float radius = capRPlusM + nodes[n].radius - deficit[baseSlot + n];
                    if (radius <= 0.0f) continue;
                    Vec3 pt = nodes[n].pos;
                    if (pt.x < cMinX - radius || pt.x > cMaxX + radius
                        || pt.y < cMinY - radius || pt.y > cMaxY + radius
                        || pt.z < cMinZ - radius || pt.z > cMaxZ + radius) continue;
                    Vec3 q = on_segment_fast(pt, a, segD, invSegDSq);
                    Vec3 d = pt - q;
                    if (vlenSq(d) < radius * radius) {
                        Vec3 normal = contact_normal(c, n, -1, -1, Vec3(1, 0, 0), n, a, b, d);
                        contact_move(n, q + normal * radius - pt);
                        contacts++;
                    }
                }
            }
        }
        if (p.useSides && !sidesStatic.empty()) {
            const int32_t sc = static_cast<int32_t>(sidesStatic.size());
            for (int32_t i = 0; i < sc; i++) {
                const SgSideStatic& ss = sidesStatic[i];
                if (ss.collider < 0 || ss.collider >= colliderCount || nodes[ss.node].invMass <= 0.0f) continue;
                const Capsule& cap = solverCaps[ss.collider];
                if (cap.radius <= 0.0f || cap.surfaceOnly) continue;
                float radius = cap.radius + nodes[ss.node].radius + p.margin - deficit[ss.collider * nodeCount + ss.node];
                float lim = radius + 0.0001f;
                if (lim <= 0.0f) continue;
                Vec3 ca = fullT ? cap.a : vlerp(cap.oldA, cap.a, t);
                Vec3 cb = fullT ? cap.b : vlerp(cap.oldB, cap.b, t);
                Vec3 pt = nodes[ss.node].pos;
                if (pt.x < (ca.x < cb.x ? ca.x : cb.x) - lim || pt.x > (ca.x > cb.x ? ca.x : cb.x) + lim
                    || pt.y < (ca.y < cb.y ? ca.y : cb.y) - lim || pt.y > (ca.y > cb.y ? ca.y : cb.y) + lim
                    || pt.z < (ca.z < cb.z ? ca.z : cb.z) - lim || pt.z > (ca.z > cb.z ? ca.z : cb.z) + lim) continue;
                Vec3 radial = pt - on_segment(pt, ca, cb);
                Vec3 sn = sideNormals[i];
                float along = vdot(radial, sn);
                if (along < 0.0f && vlenSq(radial) <= lim * lim) {
                    Vec3 tangent = radial - sn * along;
                    float hSq = radius * radius - vlenSq(tangent);
                    float height = hSq > 0.0f ? std::sqrt(hSq) : 0.0f;
                    contact_move(ss.node, sn * (height - along));
                    contacts++;
                }
            }
        }
    }

    void recover() {
        solverRecoveries++;
        for (int32_t i = 0; i < nodeCount; i++) {
            Vec3 rest = nodes[i].ref;
            if (!vfinite(rest)) rest = Vec3();
            nodes[i].pos = nodes[i].prev = rest;
        }
    }

    void solve() {
        contacts = 0;
        std::memset(contactCorr.data(), 0, static_cast<size_t>(nodeCount) * sizeof(Vec3));
        for (int32_t n = 0; n < nodeCount; n++) {
            if (!vfinite(nodes[n].pos) || !vfinite(nodes[n].prev)) { recover(); break; }
        }
        for (int32_t i = 0; i < nodeCount; i++) sweepStarts[i] = nodes[i].pos;
        activeCapIdx.clear();
        int32_t steps = 1;
        for (int32_t c = 0; c < colliderCount; c++) {
            const Capsule& cap = solverCaps[c];
            if (cap.radius > 0.0f && !cap.surfaceOnly) {
                activeCapIdx.push_back(c);
                float t0 = vlen(cap.a - cap.oldA), t1 = vlen(cap.b - cap.oldB);
                float travel = t0 > t1 ? t0 : t1;
                float denom = cap.radius * 0.5f; if (denom < 0.001f) denom = 0.001f;
                int32_t need = static_cast<int32_t>(std::ceil(travel / denom));
                if (need > steps) steps = need;
            }
        }
        int32_t maxSub = p.substeps < 4 ? p.substeps : 4;
        if (steps > maxSub) steps = maxSub;
        if (steps < 1) steps = 1;
        int32_t iters = p.iterations < 1 ? 1 : (p.iterations > 16 ? 16 : p.iterations);
        int32_t totalPasses = iters > steps ? iters : steps;
        int32_t passesPerStep = totalPasses / steps;
        int32_t extraPasses = totalPasses % steps;
        const int32_t lc = static_cast<int32_t>(links.size());

        for (int32_t step = 1; step <= steps; step++) {
            float prevT = static_cast<float>(step - 1) / static_cast<float>(steps);
            float t = static_cast<float>(step) / static_cast<float>(steps);
            for (int32_t c : activeCapIdx) sweep_cap(c, prevT, t);
            int32_t sp = passesPerStep + (step <= extraPasses ? 1 : 0);
            for (int32_t it = 0; it < sp; it++) {
                bool forward = ((it & 1) == 0);
                for (int32_t li = 0; li < lc; li++) {
                    int32_t l = forward ? li : (lc - 1 - li);
                    const SgLink& lk = links[l];
                    if ((lk.bending && !p.useBending) || (lk.tensionOnly && !p.useSeams)) continue;
                    float wa = nodes[lk.a].invMass, wb = nodes[lk.b].invMass;
                    float mass = wa + wb;
                    if (mass <= 0.0f) continue;
                    Vec3 d = nodes[lk.b].pos - nodes[lk.a].pos;
                    float dSq = vlenSq(d);
                    if (dSq < 1e-14f) continue;
                    float target = linkLen[l], targetSq = target * target;
                    if (lk.bending && dSq >= targetSq) continue;
                    if (lk.tensionOnly && dSq <= targetSq) continue;
                    float length = std::sqrt(dSq);
                    Vec3 change = d * ((length - target) / length * lk.strength * p.strength / mass);
                    if (wa > 0.0f) move_node(lk.a, change * wa);
                    if (wb > 0.0f) move_node(lk.b, -change * wb);
                }
                collide(t, false);
            }
        }
        collide(1.0f, p.panelCollision != 0);
        if (p.hemSmoothing > 0.0f && !hemRing.empty()) {
            bool moved = false;
            for (const SgHem& h : hemRing) {
                if (nodes[h.node].invMass <= 0.0f || heldNodes[h.node]) continue;
                if (vlenSq(contactCorr[h.node]) > 1e-10f) continue;
                Vec3 target = (nodes[h.left].pos + nodes[h.right].pos) * 0.5f;
                Vec3 delta = (target - nodes[h.node].pos) * p.hemSmoothing;
                if (!vfinite(delta)) continue;
                move_node(h.node, delta); moved = true;
            }
            if (moved) collide(1.0f, false);
        }
        if (p.settle) {
            for (int32_t i = 0; i < nodeCount; i++) {
                if (nodes[i].invMass <= 0.0f) continue;
                Vec3 corr = nodes[i].pos - sweepStarts[i];
                if (vlenSq(corr) < 1e-14f) continue;
                Vec3 normal = vunit(corr, Vec3());
                Vec3 vel = nodes[i].pos - nodes[i].prev;
                float against = vdot(vel, normal);
                if (against < 0.0f) nodes[i].prev = nodes[i].prev + normal * against;
            }
        }
    }

    static __forceinline void native_collide_body(Vec3& pos, float pr, const SgBodyCollider& c) {
        Vec3 a(c.ax, c.ay, c.az), b(c.bx, c.by, c.bz);
        Vec3 axis = b - a;
        float axisSq = vlenSq(axis);
        float r = c.radius + pr, r2 = r * r;
        if (axisSq <= 0.0f) {
            Vec3 v = pos - a; float sq = vlenSq(v);
            if (c.inside ? (sq > r2) : (sq > 0.0f && sq < r2)) pos = a + v * (r / std::sqrt(sq));
            return;
        }
        Vec3 v = pos - a;
        float t = vdot(v, axis);
        if (t <= 0.0f) {
            float sq = vlenSq(v);
            if (c.inside ? (sq > r2) : (sq > 0.0f && sq < r2)) pos = a + v * (r / std::sqrt(sq));
            return;
        }
        if (t >= axisSq) {
            v = pos - b; float sq = vlenSq(v);
            if (c.inside ? (sq > r2) : (sq > 0.0f && sq < r2)) pos = b + v * (r / std::sqrt(sq));
            return;
        }
        v = v - axis * (t / axisSq);
        float sq = vlenSq(v);
        if (c.inside ? (sq > r2) : (sq > 0.0f && sq < r2)) {
            float len = std::sqrt(sq);
            pos = pos + v * ((r - len) / len);
        }
    }

    void lay_rest() {
        int32_t n = nodeCount;
        for (int32_t i = 0; i < n; i++) restPose[i] = refPos[i];
        if (p.hang) {
            Vec3 centre; int32_t roots = 0;
            for (int32_t i = 0; i < n; i++) if (parents[i] < 0) { centre = centre + restPose[i]; roots++; }
            if (roots > 0) centre = centre * (1.0f / static_cast<float>(roots));
            const Vec3 down(0, -1, 0);
            for (int32_t i = 0; i < n; i++) {
                int32_t pr = parents[i];
                if (pr < 0 || pr >= i || !vfinite(restPose[i]) || !vfinite(restPose[pr])) { hungPose[i] = restPose[i]; continue; }
                Vec3 offset = restPose[i] - restPose[pr]; float length = vlen(offset);
                if (length < 1e-7f) { hungPose[i] = hungPose[pr]; continue; }
                Vec3 dir = offset * (1.0f / length);
                float up = -vdot(dir, down);
                float t = up <= 0.1f ? 0.0f : (up >= 0.7f ? 1.0f : (up - 0.1f) / 0.6f);
                float w = t * t * (3.0f - 2.0f * t);
                if (w > 0.0f) {
                    Vec3 axis = vcross(dir, down);
                    if (vlenSq(axis) < 1e-8f) {
                        Vec3 outward = restPose[i] - centre; outward = outward - down * vdot(outward, down);
                        if (vlenSq(outward) < 1e-10f) outward = Vec3(1, 0, 0);
                        axis = vcross(vunit(outward, Vec3(1, 0, 0)), down);
                        if (vlenSq(axis) < 1e-8f) axis = vcross(Vec3(0, 0, 1), down);
                    }
                    axis = vunit(axis, Vec3(1, 0, 0));
                    float dd = vdot(dir, down); if (dd < -1.0f) dd = -1.0f; else if (dd > 1.0f) dd = 1.0f;
                    float angle = static_cast<float>(std::acos(dd)) * w;
                    float cs = std::cos(angle), sn = std::sin(angle);
                    dir = dir * cs + vcross(axis, dir) * sn + axis * (vdot(axis, dir) * (1.0f - cs));
                }
                hungPose[i] = hungPose[pr] + dir * length;
            }
            for (int32_t i = 0; i < n; i++) restPose[i] = hungPose[i];
        }
        // Drape.Resolve
        float drapeMargin = p.margin + p.drapeSlack * 0.001f;
        activeCaps.clear();
        for (int32_t c = 0; c < colliderCount; c++) {
            const Capsule& cap = drapeCaps[c];
            if (cap.radius <= 0.0f || cap.surfaceOnly) continue;
            ActiveCap ac; ac.idx = c; ac.a = cap.a; ac.b = cap.b; ac.segD = cap.b - cap.a;
            float dSq = vlenSq(ac.segD); ac.invSegDSq = dSq > 1e-12f ? 1.0f / dSq : 0.0f;
            ac.radius = cap.radius;
            ac.minX = cap.a.x < cap.b.x ? cap.a.x : cap.b.x; ac.maxX = cap.a.x > cap.b.x ? cap.a.x : cap.b.x;
            ac.minY = cap.a.y < cap.b.y ? cap.a.y : cap.b.y; ac.maxY = cap.a.y > cap.b.y ? cap.a.y : cap.b.y;
            ac.minZ = cap.a.z < cap.b.z ? cap.a.z : cap.b.z; ac.maxZ = cap.a.z > cap.b.z ? cap.a.z : cap.b.z;
            activeCaps.push_back(ac);
        }
        for (int32_t i = 0; i < n; i++) {
            int32_t pr = parents[i];
            if (pr < 0 || pr >= i || !vfinite(restPose[i]) || !vfinite(restPose[pr])) { drapedPose[i] = restPose[i]; continue; }
            Vec3 parent = drapedPose[pr];
            Vec3 offset = restPose[i] - restPose[pr];
            float length = vlen(offset);
            Vec3 x = parent + offset;
            float nr = nodeRadius[i];
            for (int pass = 0; pass < 3; pass++) {
                bool moved = false;
                for (const ActiveCap& ac : activeCaps) {
                    float r = ac.radius + drapeMargin + nr;
                    if (x.x < ac.minX - r || x.x > ac.maxX + r || x.y < ac.minY - r || x.y > ac.maxY + r || x.z < ac.minZ - r || x.z > ac.maxZ + r) continue;
                    Vec3 axis = on_segment_fast(x, ac.a, ac.segD, ac.invSegDSq);
                    Vec3 radial = x - axis;
                    if (vlenSq(radial) >= r * r) continue;
                    x = axis + outside_normal(parent, ac.a, ac.b, radial) * r;
                    moved = true;
                }
                if (p.hang) {
                    for (int32_t c = 0; c < p.torsoCount; c++) {
                        const Capsule& cap = torsoCaps[c];
                        if (cap.radius <= 0.0f) continue;
                        float r = cap.radius + drapeMargin + nr;
                        if (x.x < (cap.a.x < cap.b.x ? cap.a.x : cap.b.x) - r || x.x > (cap.a.x > cap.b.x ? cap.a.x : cap.b.x) + r
                            || x.y < (cap.a.y < cap.b.y ? cap.a.y : cap.b.y) - r || x.y > (cap.a.y > cap.b.y ? cap.a.y : cap.b.y) + r
                            || x.z < (cap.a.z < cap.b.z ? cap.a.z : cap.b.z) - r || x.z > (cap.a.z > cap.b.z ? cap.a.z : cap.b.z) + r) continue;
                        Vec3 axis = on_segment(x, cap.a, cap.b), radial = x - axis;
                        if (vlenSq(radial) >= r * r) continue;
                        x = axis + outside_normal(parent, cap.a, cap.b, radial) * r;
                        moved = true;
                    }
                }
                Vec3 hangV = x - parent; float l = vlen(hangV);
                if (length > 1e-6f && l > 1e-7f) x = parent + hangV * (length / l);
                if (!moved) break;
            }
            drapedPose[i] = vfinite(x) ? x : restPose[i];
        }
        // Deficit & Sides
        std::memset(outDeficit.data(), 0, outDeficit.size() * sizeof(float));
        std::memset(outOutward.data(), 0, outOutward.size() * sizeof(float));
        for (const ActiveCap& ac : activeCaps) {
            int32_t baseSlot = ac.idx * n;
            bool line = ac.invSegDSq > 0.0f;
            Vec3 axis = line ? ac.segD * std::sqrt(ac.invSegDSq) : Vec3();
            for (int32_t i = 0; i < n; i++) {
                Vec3 oi = drapedPose[i];
                if (p.allowDeficit) {
                    float r = ac.radius + p.margin + nodeRadius[i];
                    if (!(oi.x < ac.minX - r || oi.x > ac.maxX + r || oi.y < ac.minY - r || oi.y > ac.maxY + r || oi.z < ac.minZ - r || oi.z > ac.maxZ + r)) {
                        float dSq = vlenSq(oi - on_segment_fast(oi, ac.a, ac.segD, ac.invSegDSq));
                        if (dSq < r * r) outDeficit[baseSlot + i] = r - std::sqrt(dSq);
                    }
                }
                Vec3 radial = oi - on_segment_fast(oi, ac.a, ac.segD, ac.invSegDSq);
                if (line) radial = radial - axis * vdot(radial, axis);
                float rSq = vlenSq(radial);
                if (rSq > 1e-10f) {
                    float inv = 1.0f / std::sqrt(rSq);
                    int32_t oo = (baseSlot + i) * 3;
                    outOutward[oo] = radial.x * inv; outOutward[oo + 1] = radial.y * inv; outOutward[oo + 2] = radial.z * inv;
                }
            }
        }
    }

    void compute() {
        const int64_t t0 = qpc_now();
        // 1. FinishCacheMath per chain
        for (int32_t ci = 0; ci < chainCount; ci++) {
            const SgChainStatic& cs = chains[ci];
            const SgChainFrame& cf = chainIn[ci];
            for (int32_t i = 0; i < cs.count; i++) {
                int32_t gi = cs.offset + i;
                const SgNodeFrame& nf = nodeIn[gi];
                float* rm = refMats.data() + gi * 16;
                if (nf.mode == 0) {
                    float trs[16]; make_trs_cm(nf.initPx, nf.initPy, nf.initPz, nf.initQx, nf.initQy, nf.initQz, nf.initQw, nf.scaleX, nf.scaleY, nf.scaleZ, trs);
                    mul4x4_cm(cf.rootParentMat, trs, rm);
                    refPos[gi] = Vec3(rm[12], rm[13], rm[14]);
                } else if (nf.mode == 1) {
                    int32_t gp = cs.offset + localParents[gi];
                    float trs[16]; make_trs_cm(nf.initPx, nf.initPy, nf.initPz, nf.initQx, nf.initQy, nf.initQz, nf.initQw, nf.scaleX, nf.scaleY, nf.scaleZ, trs);
                    mul4x4_cm(refMats.data() + gp * 16, trs, rm);
                    refPos[gi] = Vec3(rm[12], rm[13], rm[14]);
                } else if (nf.mode == 2) {
                    int32_t gp = cs.offset + localParents[gi];
                    const float* pm = refMats.data() + gp * 16;
                    refPos[gi] = Vec3(pm[0] * nf.endOx + pm[4] * nf.endOy + pm[8] * nf.endOz + pm[12],
                                      pm[1] * nf.endOx + pm[5] * nf.endOy + pm[9] * nf.endOz + pm[13],
                                      pm[2] * nf.endOx + pm[6] * nf.endOy + pm[10] * nf.endOz + pm[14]);
                } else if (nf.mode == 3) {
                    std::memcpy(rm, nf.fbMat, 16 * sizeof(float));
                    refPos[gi] = Vec3(rm[12], rm[13], rm[14]);
                } else {
                    refPos[gi] = Vec3(nf.fbPos[0], nf.fbPos[1], nf.fbPos[2]);
                }
            }
            if (cs.count > 0 && cs.rootIsTransform0) {
                chainIn[ci].rootPx = refPos[cs.offset].x;
                chainIn[ci].rootPy = refPos[cs.offset].y;
                chainIn[ci].rootPz = refPos[cs.offset].z;
            }
        }
        // 2. UpdateSideNormals
        const int32_t sc = static_cast<int32_t>(sidesStatic.size());
        for (int32_t i = 0; i < sc; i++) {
            const SgSideStatic& ss = sidesStatic[i];
            if (ss.frameIdx < 0) continue;
            const float* q = sideRotIn.data() + ss.frameIdx * 4;
            float n1 = q[0] * 2.0f, n2 = q[1] * 2.0f, n3 = q[2] * 2.0f;
            float n4 = q[0] * n1, n5 = q[1] * n2, n6 = q[2] * n3;
            float n7 = q[0] * n2, n8 = q[0] * n3, n9 = q[1] * n3;
            float n10 = q[3] * n1, n11 = q[3] * n2, n12 = q[3] * n3;
            float nx = (1.0f - (n5 + n6)) * ss.lx + (n7 - n12) * ss.ly + (n8 + n11) * ss.lz;
            float ny = (n7 + n12) * ss.lx + (1.0f - (n4 + n6)) * ss.ly + (n9 - n10) * ss.lz;
            float nz = (n8 - n11) * ss.lx + (n9 + n10) * ss.ly + (1.0f - (n4 + n5)) * ss.lz;
            float lSq = nx * nx + ny * ny + nz * nz;
            if (lSq > 1e-10f) { float inv = 1.0f / std::sqrt(lSq); sideNormals[i] = Vec3(nx * inv, ny * inv, nz * inv); }
            else sideNormals[i] = Vec3();
        }
        // 3. Copy drapeCaps & torsoCaps, compute LayRest
        for (int32_t c = 0; c < colliderCount; c++) {
            const SgCapsuleIn& ci = drapeCapIn[c];
            drapeCaps[c] = Capsule{Vec3(ci.ax, ci.ay, ci.az), Vec3(ci.bx, ci.by, ci.bz), Vec3(ci.ax, ci.ay, ci.az), Vec3(ci.bx, ci.by, ci.bz), ci.radius, ci.surfaceOnly};
        }
        if (p.hang) {
            if (static_cast<int32_t>(torsoCaps.size()) < p.torsoCount) torsoCaps.resize(p.torsoCount);
            for (int32_t c = 0; c < p.torsoCount; c++) {
                const SgCapsuleIn& ci = torsoCapIn[c];
                torsoCaps[c] = Capsule{Vec3(ci.ax, ci.ay, ci.az), Vec3(ci.bx, ci.by, ci.bz), Vec3(ci.ax, ci.ay, ci.az), Vec3(ci.bx, ci.by, ci.bz), ci.radius, ci.surfaceOnly};
            }
        }
        // Initialize node positions/prev/ref/radius
        for (int32_t ci = 0; ci < chainCount; ci++) {
            const SgChainStatic& cs = chains[ci];
            float cScale = chainIn[ci].cachedScale;
            for (int32_t i = 0; i < cs.count; i++) {
                int32_t gi = cs.offset + i;
                const SgNodeFrame& nf = nodeIn[gi];
                float r = nf.radius * cScale; if (r < 0.0f) r = 0.0f;
                nodes[gi] = Node{Vec3(nf.posX, nf.posY, nf.posZ), Vec3(nf.prevX, nf.prevY, nf.prevZ), refPos[gi], localParents[gi] >= 0 ? 1.0f : 0.0f, r};
                nodeRadius[gi] = surfaceNodes[gi] ? 0.0f : r;
            }
        }
        out.draped = 0;
        if (p.drape && nodeCount > 0 && colliderCount > 0) {
            lay_rest();
            out.draped = 1;
        } else {
            std::memset(outDeficit.data(), 0, outDeficit.size() * sizeof(float));
        }
        // Link rest lengths
        const int32_t lc = static_cast<int32_t>(links.size());
        for (int32_t i = 0; i < lc; i++) {
            const SgLink& lk = links[i];
            float refLen = vlen(refPos[lk.a] - refPos[lk.b]);
            if (lk.bending) linkLen[i] = refLen * lk.rest;
            else if (lk.tensionOnly && out.draped) {
                float drapeLen = vlen(drapedPose[lk.a] - drapedPose[lk.b]);
                linkLen[i] = drapeLen > refLen ? drapeLen : refLen;
            }
            else linkLen[i] = refLen;
        }
        const int64_t t1 = qpc_now();
        int64_t portTicks = 0, solveTicks = 0;

        // 4. Substeps
        for (int32_t step = 0; step < p.steps; step++) {
            int64_t tp0 = qpc_now();
            for (int32_t ci = 0; ci < chainCount; ci++) {
                const SgChainStatic& cs = chains[ci];
                SgChainFrame& cf = chainIn[ci];
                int32_t cnt = cs.count;
                if (static_cast<int32_t>(chainP.size()) < cnt) { chainP.resize(cnt); chainRigRest.resize(cnt); }
                for (int32_t i = 0; i < cnt; i++) {
                    int32_t gi = cs.offset + i;
                    chainRigRest[i] = out.draped ? restPose[gi] : refPos[gi];
                }
                for (int32_t i = 0; i < cnt; i++) {
                    int32_t gi = cs.offset + i;
                    const SgNodeFrame& nf = nodeIn[gi];
                    ChainParticle cp;
                    cp.pos = nodes[gi].pos; cp.prev = nodes[gi].prev;
                    cp.rest = out.draped ? drapedPose[gi] : chainRigRest[i];
                    cp.damp = nf.damp; cp.elast = nf.elast; cp.stiff = nf.stiff; cp.inert = nf.inert; cp.radius = nf.radius;
                    int32_t lp = localParents[gi];
                    cp.parent = lp;
                    cp.restLen = lp >= 0 ? vlen(chainRigRest[i] - chainRigRest[lp]) : 0.0f;
                    cp.freezeNormal = Vec3();
                    if (cf.freezeAxis != 0 && lp >= 0 && nodeHasTransform[cs.offset + lp]) {
                        const float* fm = refMats.data() + (cs.offset + lp) * 16;
                        int32_t col = (cf.freezeAxis - 1) * 4;
                        Vec3 ax(fm[col], fm[col + 1], fm[col + 2]);
                        float al = vlen(ax);
                        if (al > 1e-5f) cp.freezeNormal = ax * (1.0f / al);
                    }
                    chainP[i] = cp;
                }
                Vec3 rootP(cf.rootPx, cf.rootPy, cf.rootPz);
                Vec3 force(cf.forceX, cf.forceY, cf.forceZ);
                Vec3 move = (step == 0) ? Vec3(cf.moveX, cf.moveY, cf.moveZ) : Vec3();
                for (int32_t i = 0; i < cnt; i++) {
                    if (chainP[i].parent >= 0) {
                        Vec3 vel = chainP[i].pos - chainP[i].prev;
                        Vec3 carried = move * chainP[i].inert;
                        chainP[i].prev = chainP[i].pos + carried;
                        chainP[i].pos = chainP[i].pos + vel * (1.0f - chainP[i].damp) + force + carried;
                    } else {
                        chainP[i].prev = chainP[i].pos;
                        chainP[i].pos = rootP;
                    }
                }
                const SgBodyCollider* bcs = cf.bcCount > 0 ? (bodyColsIn.data() + cf.bcStart) : nullptr;
                for (int32_t i = 1; i < cnt; i++) {
                    int32_t lp = chainP[i].parent;
                    if (lp < 0) continue;
                    float restLen = chainP[i].restLen;
                    float stiff = 1.0f + (chainP[i].stiff - 1.0f) * cf.cachedWeight;
                    if (stiff > 0.0f || chainP[i].elast > 0.0f) {
                        Vec3 rest = chainP[lp].pos + (chainP[i].rest - chainP[lp].rest);
                        Vec3 d = rest - chainP[i].pos;
                        chainP[i].pos = chainP[i].pos + d * chainP[i].elast;
                        if (stiff > 0.0f && (!p.heldRelax || !heldNodes[cs.offset + i])) {
                            d = rest - chainP[i].pos;
                            float mag = vlen(d);
                            float limit = restLen * (1.0f - stiff) * 2.0f;
                            if (mag > limit) chainP[i].pos = chainP[i].pos + d * ((mag - limit) / mag);
                        }
                    }
                    if (bcs) {
                        float pr = chainP[i].radius * cf.cachedObjectScale;
                        for (int32_t bc = 0; bc < cf.bcCount; bc++) native_collide_body(chainP[i].pos, pr, bcs[bc]);
                    }
                    if (vlenSq(chainP[i].freezeNormal) > 0.0f) {
                        Vec3 fn = chainP[i].freezeNormal;
                        chainP[i].pos = chainP[i].pos - fn * vdot(fn, chainP[i].pos - chainP[lp].pos);
                    }
                    Vec3 toP = chainP[lp].pos - chainP[i].pos;
                    float len = vlen(toP);
                    if (len > 0.0f) chainP[i].pos = chainP[i].pos + toP * ((len - restLen) / len);
                }
                for (int32_t i = 0; i < cnt; i++) {
                    int32_t gi = cs.offset + i;
                    nodes[gi].pos = chainP[i].pos;
                    nodes[gi].prev = chainP[i].prev;
                    if (surfaceNodes[gi]) nodes[gi].radius = 0.0f;
                }
            }
            int64_t ts0 = qpc_now();
            portTicks += ts0 - tp0;

            bool reset = (p.reset != 0 && step == 0);
            // ReferenceJumped
            bool jumped = false; float rLimSq = p.referenceJump * p.referenceJump;
            for (int32_t i = 0; i < nodeCount; i++) {
                Vec3 r = refPos[i];
                if (hasLastRef && vfinite(r) && vfinite(lastRef[i]) && vlenSq(r - lastRef[i]) > rLimSq) jumped = true;
                lastRef[i] = r;
            }
            bool firstRef = !hasLastRef; hasLastRef = true;
            if (jumped && !firstRef) reset = true;
            // SampleFrom
            for (int32_t c = 0; c < colliderCount; c++) {
                if (isLocalPatch[c]) { solverCaps[c] = Capsule{}; continue; }
                Capsule cur = drapeCaps[c];
                if (isNativeCol[c] && cur.radius <= 0.0f) { solverCaps[c] = cur; continue; }
                cur.oldA = (hasLastCap[c] && !reset) ? lastCaps[c].a : cur.a;
                cur.oldB = (hasLastCap[c] && !reset) ? lastCaps[c].b : cur.b;
                lastCaps[c] = cur; hasLastCap[c] = 1;
                solverCaps[c] = cur;
            }
            if (reset) {
                recover(); forceReset = false;
                if (out.draped) {
                    for (int32_t i = 0; i < nodeCount; i++)
                        if (nodes[i].invMass > 0.0f && vfinite(drapedPose[i])) nodes[i].pos = nodes[i].prev = drapedPose[i];
                }
            }
            solve();
            for (int32_t i = 0; i < nodeCount; i++)
                heldNodes[i] = vlenSq(contactCorr[i]) > (0.0005f * 0.0005f) ? 1 : 0;
            int32_t penetrating = 0, freeNodes = 0;
            float stuckDepth = p.stuckDepth * 0.001f;
            for (int32_t i = 0; i < nodeCount; i++) {
                if (nodes[i].invMass <= 0.0f) continue;
                freeNodes++;
                Vec3 np = nodes[i].pos;
                for (int32_t c : activeCapIdx) {
                    const Capsule& cap = solverCaps[c];
                    float lim = cap.radius + nodes[i].radius - stuckDepth;
                    if (lim <= 0.0f) continue;
                    if (np.x < (cap.a.x < cap.b.x ? cap.a.x : cap.b.x) - lim || np.x > (cap.a.x > cap.b.x ? cap.a.x : cap.b.x) + lim
                        || np.y < (cap.a.y < cap.b.y ? cap.a.y : cap.b.y) - lim || np.y > (cap.a.y > cap.b.y ? cap.a.y : cap.b.y) + lim
                        || np.z < (cap.a.z < cap.b.z ? cap.a.z : cap.b.z) - lim || np.z > (cap.a.z > cap.b.z ? cap.a.z : cap.b.z) + lim) continue;
                    if (vlenSq(np - on_segment(np, cap.a, cap.b)) < lim * lim) { penetrating++; break; }
                }
            }
            recoveryCooldown = recoveryCooldown > p.deltaTime ? recoveryCooldown - p.deltaTime : 0.0f;
            bool stuck = freeNodes > 0 && penetrating * 4 >= freeNodes;
            stuckTime = stuck ? stuckTime + p.deltaTime : 0.0f;
            if (stuckTime > p.stuckSeconds && recoveryCooldown <= 0.0f) {
                forceReset = true; stuckTime = 0.0f; recoveryCooldown = p.recoveryCooldown; garmentRecoveries++;
            }
            solveTicks += qpc_now() - ts0;
        }
        // Write final positions & prev back
        for (int32_t i = 0; i < nodeCount; i++) {
            outPos[i * 3 + 0] = nodes[i].pos.x; outPos[i * 3 + 1] = nodes[i].pos.y; outPos[i * 3 + 2] = nodes[i].pos.z;
            outPrev[i * 3 + 0] = nodes[i].prev.x; outPrev[i * 3 + 1] = nodes[i].prev.y; outPrev[i * 3 + 2] = nodes[i].prev.z;
        }
        out.contacts = contacts;
        out.solverRecoveries = solverRecoveries;
        out.garmentRecoveries = garmentRecoveries;
        out.forceReset = forceReset ? 1 : 0;
        out.stuckTime = stuckTime;
        out.recoveryCooldown = recoveryCooldown;
        out.layMs = (t1 - t0) * g_qpcToMs;
        out.portMs = portTicks * g_qpcToMs;
        out.solveMs = solveTicks * g_qpcToMs;
    }
};

} // namespace sg_garment
