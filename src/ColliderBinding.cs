using System;
using System.Collections.Generic;
using UnityEngine;
using SkirtGuard.Core;
#if COM3D2
using ChaControl = TBody;
#endif

namespace SkirtGuard
{
    internal sealed class ColliderBinding
    {
        public DynamicBoneCollider Native;
        public Transform Start, End;
        public float ProxyRadius;
        public bool LocalPatch;
        public Vector3 LocalCenter;
        public Capsule Last;
        public bool HasLast;
        public string Name { get { return Native != null ? Native.name : "Generated " + (Start != null ? Start.name : "leg"); } }
        public Transform Frame { get { return Native != null ? Native.transform : Start; } }
        public Capsule Sample(bool reset)
        {
            return SampleFrom(Current(), reset);
        }
        public Capsule SampleFrom(Capsule current, bool reset)
        {
            if (Native != null && current.Radius <= 0f) return current;
            current.OldA = HasLast && !reset ? Last.A : current.A;
            current.OldB = HasLast && !reset ? Last.B : current.B;
            Last = current; HasLast = true; return current;
        }
        // Where the capsule is now, without advancing the sweep history.
        public Capsule Current()
        {
            Capsule result = new Capsule();
            if (Native != null)
            {
                if (!Native.isActiveAndEnabled) return result;
#if COM3D2
                float half = Mathf.Max(0, Native.m_Height * 0.5f - Native.m_Radius);
#else
                float half = Mathf.Max(0, (Native.m_Height - Native.m_Radius) * 0.5f);
#endif
                Vector3 axis = Native.m_Direction == DynamicBoneCollider.Direction.X ? Vector3.right : Native.m_Direction == DynamicBoneCollider.Direction.Y ? Vector3.up : Vector3.forward;
                result.A = Convert.ToV(Native.transform.TransformPoint(Native.m_Center - axis * half));
                result.B = Convert.ToV(Native.transform.TransformPoint(Native.m_Center + axis * half));
#if COM3D2
                result.Radius = Native.m_Radius * Mathf.Abs(Native.transform.lossyScale.x);
#else
                result.Radius = Native.m_Radius * Mathf.Abs(Native.transform.lossyScale.z);
#endif
            }
            else if (Start != null && End != null && Tuning.Active.LegProxies)
            {
                result.A = Convert.ToV(LocalPatch?Start.TransformPoint(LocalCenter):Start.position);
                result.B = LocalPatch?result.A:Convert.ToV(End.position);
                result.Radius = ProxyRadius * Mathf.Max(Mathf.Abs(Start.lossyScale.x), Mathf.Abs(Start.lossyScale.z));
                result.SurfaceOnly=LocalPatch;
            }
            result.OldA = result.A; result.OldB = result.B;
            return result;
        }
        public static List<ColliderBinding> Collect(ChaControl character, List<BoneAdapter> bones)
        {
            List<ColliderBinding> result = new List<ColliderBinding>(); HashSet<int> seen = new HashSet<int>();
            foreach (BoneAdapter bone in bones)
            {
                DynamicBone original = bone.Component as DynamicBone;
#if COM3D2
                List<DynamicBoneColliderBase> colliders = original != null ? original.m_Colliders : null;
#else
                DynamicBone_Ver01 alternative = bone.Component as DynamicBone_Ver01;
                List<DynamicBoneCollider> colliders = original != null ? original.m_Colliders : alternative.m_Colliders;
#endif
                if (colliders == null) continue;
                foreach (DynamicBoneCollider c in colliders)
                {
                    if (c == null || c.m_Bound != DynamicBoneCollider.Bound.Outside || BoneAdapter.IsPluginLegCollider(c) || !seen.Add(c.GetInstanceID())) continue;
                    string name = c.name.ToLowerInvariant();
                    if (name.Contains("thigh") || name.Contains("leg") || name.Contains("siri") || name.Contains("waist") || name.Contains("berry"))
                        result.Add(new ColliderBinding { Native = c });
                }
            }
#if COM3D2
            // Already fitted to the drawn legs. As in Koikatsu, Dynamic Bone itself does not know the calves, only the solver does.
            foreach (DynamicBoneCollider calf in BodyColliders.Calves(character)) result.Add(new ColliderBinding { Native = calf });
#else
            Dictionary<string, Transform> rig = new Dictionary<string, Transform>();
            foreach (Transform t in character.GetComponentsInChildren<Transform>(true))
                if (!rig.ContainsKey(t.name)) rig.Add(t.name, t);
            foreach (string side in new[] { "L", "R" })
            {
                Transform thigh, knee, ankle;
                if (!rig.TryGetValue("cf_j_thigh00_" + side, out thigh) || !rig.TryGetValue("cf_j_leg01_" + side, out knee)) continue;
                bool hasThigh = false;
                foreach (ColliderBinding c in result)
                    if (c.Native != null && c.Native.isActiveAndEnabled && c.Name.Contains("thigh") && c.Name.Contains("_" + side)) hasThigh = true;
                AddProxyIfNeeded(result,character,thigh,knee,"thigh",side,hasThigh);
                if (rig.TryGetValue("cf_j_leg03_" + side, out ankle))
                {
                    bool hasLower = false;
                    foreach (ColliderBinding c in result)
                        if (c.Native != null && c.Native.isActiveAndEnabled && c.Name.Contains("leg") && c.Name.Contains("_" + side)) hasLower = true;
                    AddProxyIfNeeded(result,character,knee,ankle,"leg",side,hasLower);
                }
            }
#endif
            return result;
        }
        static void AddProxyIfNeeded(List<ColliderBinding> result,ChaControl cc,Transform start,Transform end,string part,string side,bool hasNative)
        {
            List<V3> surface=new List<V3>();
            foreach (SkinnedMeshRenderer renderer in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true))
            {
                if (!renderer.name.ToLowerInvariant().Contains("body") || renderer.sharedMesh == null) continue;
                Mesh baked = null;
                try
                {
                    BoneWeight[] weights = renderer.sharedMesh.boneWeights; Transform[] skinBones = renderer.bones;
                    if (weights.Length == 0) continue;
                    baked = new Mesh(); renderer.BakeMesh(baked); Vector3[] vertices = baked.vertices;
                    Vector3 rPos = renderer.transform.position; Quaternion rRot = renderer.transform.rotation;
                    for (int i = 0; i < vertices.Length && i < weights.Length; i++)
                    {
                        BoneWeight w = weights[i]; int index = w.boneIndex0; float largest = w.weight0;
                        if (w.weight1 > largest) { largest = w.weight1; index = w.boneIndex1; }
                        if (w.weight2 > largest) { largest = w.weight2; index = w.boneIndex2; }
                        if (w.weight3 > largest) { largest = w.weight3; index = w.boneIndex3; }
                        if (largest < 0.3f || index < 0 || index >= skinBones.Length || skinBones[index] == null) continue;
                        string name = skinBones[index].name;
                        if (!name.Contains(part) || !name.EndsWith("_" + side, StringComparison.Ordinal)) continue;
                        V3 p = Convert.ToV(rPos + rRot * vertices[i]);
                        if(p.Finite)surface.Add(p);
                    }
                    if (surface.Count > 12) break;
                }
                catch (Exception e) { Plugin.Log.LogDebug("Body mesh radius is unavailable: " + e.Message); }
                finally { if (baked != null) UnityEngine.Object.Destroy(baked); }
            }
            V3[] points=surface.ToArray();List<Capsule> existing=new List<Capsule>();
            // The opposite leg can overlap now and move away on the next frame.
            foreach(ColliderBinding c in result)
                if(c.Name.Contains(part) && c.Name.Contains("_"+side))existing.Add(c.Sample(true));
            if(hasNative && !Coverage.NeedsProxy(points,existing.ToArray(),.004f))return;
            float scale = Mathf.Max(0.0001f, Mathf.Max(Mathf.Abs(start.lossyScale.x), Mathf.Abs(start.lossyScale.z)));
            if(hasNative)
            {
                // Fill each uncovered patch without expanding the whole leg.
                foreach(Capsule patch in Coverage.Patches(points,existing.ToArray(),.002f))
                    result.Add(new ColliderBinding{Start=start,End=start,LocalPatch=true,LocalCenter=start.InverseTransformPoint(Convert.ToUnity(patch.A)),ProxyRadius=patch.Radius/scale});
                return;
            }
            float fallback=Vector3.Distance(start.position,end.position)*(part=="thigh"?.23f:.17f);
            float radius=Coverage.Radius(points,Convert.ToV(start.position),Convert.ToV(end.position),fallback);
            result.Add(new ColliderBinding { Start = start, End = end, ProxyRadius = Mathf.Max(0.01f, radius) / scale });
        }
    }
}
