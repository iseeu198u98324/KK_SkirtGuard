using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using System.Reflection.Emit;
using UnityEngine;
using SkirtGuard.Core;

namespace SkirtGuard
{
    // These delegates avoid FieldInfo boxing on every simulated particle.
    internal static class Access
    {
        public static Func<object, T> Get<T>(Type type, string name)
        {
            FieldInfo field = type.GetField(name, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
            if (field == null) throw new MissingFieldException(type.FullName, name);
            DynamicMethod method = new DynamicMethod("get_" + name, typeof(T), new[] { typeof(object) }, type, true);
            ILGenerator il = method.GetILGenerator(); il.Emit(OpCodes.Ldarg_0); il.Emit(OpCodes.Castclass, type); il.Emit(OpCodes.Ldfld, field);
            if (typeof(T) != field.FieldType) il.Emit(OpCodes.Castclass, typeof(T));
            il.Emit(OpCodes.Ret); return (Func<object, T>)method.CreateDelegate(typeof(Func<object, T>));
        }
        public static Action<object, T> Set<T>(Type type, string name)
        {
            FieldInfo field = type.GetField(name, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
            if (field == null) throw new MissingFieldException(type.FullName, name);
            DynamicMethod method = new DynamicMethod("set_" + name, null, new[] { typeof(object), typeof(T) }, type, true);
            ILGenerator il = method.GetILGenerator(); il.Emit(OpCodes.Ldarg_0); il.Emit(OpCodes.Castclass, type); il.Emit(OpCodes.Ldarg_1); il.Emit(OpCodes.Stfld, field); il.Emit(OpCodes.Ret);
            return (Action<object, T>)method.CreateDelegate(typeof(Action<object, T>));
        }
        public static Action<object> Call(Type type, string name)
        {
            MethodInfo target = type.GetMethod(name, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
            if (target == null) throw new MissingMethodException(type.FullName, name);
            DynamicMethod method = new DynamicMethod("call_" + name, null, new[] { typeof(object) }, type, true);
            ILGenerator il = method.GetILGenerator(); il.Emit(OpCodes.Ldarg_0); il.Emit(OpCodes.Castclass, type); il.Emit(OpCodes.Call, target); il.Emit(OpCodes.Ret);
            return (Action<object>)method.CreateDelegate(typeof(Action<object>));
        }
    }

    internal sealed class BoneAccess
    {
        static readonly Dictionary<Type, BoneAccess> Cache = new Dictionary<Type, BoneAccess>();
        public Func<object, IList> Particles;
        public Func<object, Vector3> Position, Previous, InitialPosition, EndOffset;
        public Func<object, Quaternion> InitialRotation;
        public Func<object, Transform> Transform, Root;
        public Func<object, int> Parent;
        public Func<object, float> Radius, Weight;
        public Func<object, float> Damping, Elasticity, Stiffness, Inert;
        public Func<object, Vector3> Gravity, Force, LocalGravity;
        public Func<object, bool> DistantDisabled;
        public Func<object, float> UpdateRate, ObjectScale;
        public Func<object, Vector3> ObjectMove, ObjectPrevPosition;
        public Action<object, float> SetObjectScale;
        public Action<object, Vector3> SetObjectMove, SetObjectPrevPosition;
        public Action<object, Vector3> SetPosition, SetPrevious;
        public Action<object, Quaternion> SetInitialRotation;
        public Action<object> Late, Apply, Reset, Integrate, Constrain, CheckDistance;
        public static BoneAccess For(Type type)
        {
            BoneAccess a;
            if (Cache.TryGetValue(type, out a)) return a;
            Type p = type.GetNestedType("Particle", BindingFlags.Public | BindingFlags.NonPublic);
            a = new BoneAccess {
                Particles = Access.Get<IList>(type, "m_Particles"), Root = Access.Get<Transform>(type, "m_Root"),
                Weight = Access.Get<float>(type, "m_Weight"), Position = Access.Get<Vector3>(p, "m_Position"),
                Previous = Access.Get<Vector3>(p, "m_PrevPosition"), InitialPosition = Access.Get<Vector3>(p, "m_InitLocalPosition"),
                InitialRotation = Access.Get<Quaternion>(p, "m_InitLocalRotation"), EndOffset = Access.Get<Vector3>(p, "m_EndOffset"),
                Transform = Access.Get<Transform>(p, "m_Transform"), Parent = Access.Get<int>(p, "m_ParentIndex"),
                Radius = Access.Get<float>(p, "m_Radius"), SetPosition = Access.Set<Vector3>(p, "m_Position"),
                Damping = Access.Get<float>(p, "m_Damping"), Elasticity = Access.Get<float>(p, "m_Elasticity"),
                Stiffness = Access.Get<float>(p, "m_Stiffness"), Inert = Access.Get<float>(p, "m_Inert"),
                Gravity = Access.Get<Vector3>(type, "m_Gravity"), Force = Access.Get<Vector3>(type, "m_Force"),
                SetPrevious = Access.Set<Vector3>(p, "m_PrevPosition"), SetInitialRotation = Access.Set<Quaternion>(p, "m_InitLocalRotation"),
                Late = Access.Call(type, "LateUpdate"),
                Apply = Access.Call(type, "ApplyParticlesToTransforms"), Reset = Access.Call(type, "ResetParticlesPosition"),
                // The plugin steps the native integrator itself, one fixed step at a
                // time with its own solve after each, so these are the pieces of
                // UpdateDynamicBones it needs to drive directly.
                UpdateRate = Access.Get<float>(type, "m_UpdateRate"), ObjectScale = Access.Get<float>(type, "m_ObjectScale"),
                ObjectMove = Access.Get<Vector3>(type, "m_ObjectMove"), ObjectPrevPosition = Access.Get<Vector3>(type, "m_ObjectPrevPosition"),
                SetObjectScale = Access.Set<float>(type, "m_ObjectScale"), SetObjectMove = Access.Set<Vector3>(type, "m_ObjectMove"),
                SetObjectPrevPosition = Access.Set<Vector3>(type, "m_ObjectPrevPosition"),
                Integrate = Access.Call(type, "UpdateParticles1"), Constrain = Access.Call(type, "UpdateParticles2")
            };
            if (type == typeof(DynamicBone)) { a.LocalGravity = Access.Get<Vector3>(type, "m_LocalGravity"); a.DistantDisabled = Access.Get<bool>(type, "m_DistantDisabled"); a.CheckDistance = Access.Call(type, "CheckDistance"); }
            Cache.Add(type, a); return a;
        }
    }

    internal struct CachedCollider
    {
        public byte State; // 0 = disabled, 1 = enabled (inactive), 2 = activeAndEnabled
        public BodyCollider Bc;
    }

    internal struct CachedObjTransform
    {
        public Vector3 Position;
        public float ObjScale;
    }

    internal sealed class BoneAdapter
    {
        public readonly Behaviour Component;
        public readonly Transform ComponentTransform;
        public readonly BoneAccess Accessor;
        public readonly Transform Root;
        public readonly Transform RootParent;
        public readonly bool RootParentDirect;
        public readonly GameObject Owner;
        public readonly string Key;
        public readonly bool Standard;
        readonly bool isSkirtFrontZero;
        public int Order;
        public object[] Particles;
        public Transform[] Transforms;
        public int[] Parents;
        public int Offset;
        public bool Simulated;
        // Dynamic Bone runs at its own fixed rate. On a rendered frame between two
        // of its steps it only re-applies its constraints, so a fresh solve there
        // fights those constraints and the garment buzzes at the beat frequency.
        public bool Integrated;
        public int LastFrame = -1;
        static readonly bool HasKKColliders = BepInEx.Bootstrap.Chainloader.PluginInfos.ContainsKey("com.deathweasel.bepinex.colliders");
        readonly Dictionary<Transform, int> particleByTransform = new Dictionary<Transform, int>();
        // Cached per-frame reference transforms and port inputs (read on main thread, consumed on worker).
        Matrix4x4[] refMatrices = new Matrix4x4[0];
        Vector3[] refPositions = new Vector3[0];
        Vector3[] livePositions = new Vector3[0];
        Vector3[] cachedLocalScales = new Vector3[0];
        Vector3[] cachedInitPos = new Vector3[0];
        Quaternion[] cachedInitRot = new Quaternion[0];
        Matrix4x4[] cachedInitTrs = new Matrix4x4[0];
        bool[] initTrsValid = new bool[0];
        Matrix4x4 cachedRootParentMatrix;
        bool[] directParent = new bool[0];
        bool refsCached, refsNeedMath;
        readonly List<BodyCollider> tmpColliders = new List<BodyCollider>(32);
        float cachedScale = 1f, cachedWeight = 1f, cachedObjectScale = 1f;
        V3 cachedRootPosition, cachedStepForce;
        DynamicBone.FreezeAxis cachedFreeze;
        // The ported integrator's view of this chain, and the largest distance
        // by which its answer differed from native's on the last shadow step.
        ChainParticle[] chain = new ChainParticle[0];
        BodyCollider[] bodyColliders = new BodyCollider[0];
        public float PortDeviation;
        public bool Portable { get { return Component is DynamicBone; } }

        public BoneAdapter(Behaviour component, GameObject owner, string key, bool standard, int order)
        {
            Component = component; ComponentTransform = component.transform; Owner = owner; Key = key; Standard = standard; Order = order;
            LastFrame=Time.frameCount;
            Accessor = BoneAccess.For(component.GetType()); Root = Accessor.Root(component);
            int nameOrder;
            isSkirtFrontZero = Standard && Root != null && Core.SkirtName.TryOrder(Root.name, out nameOrder) && nameOrder == 0;
            IList particles = Accessor.Particles(component);
            Particles = new object[particles.Count]; Transforms = new Transform[particles.Count]; Parents = new int[particles.Count];
            refMatrices = new Matrix4x4[particles.Count]; refPositions = new Vector3[particles.Count]; livePositions = new Vector3[particles.Count]; cachedLocalScales = new Vector3[particles.Count]; directParent = new bool[particles.Count];
            cachedInitPos = new Vector3[particles.Count]; cachedInitRot = new Quaternion[particles.Count]; cachedInitTrs = new Matrix4x4[particles.Count]; initTrsValid = new bool[particles.Count];
            for (int i = 0; i < Particles.Length; i++)
            {
                Particles[i] = particles[i]; Transforms[i] = Accessor.Transform(particles[i]); Parents[i] = Accessor.Parent(particles[i]);
                if (Transforms[i] != null) particleByTransform[Transforms[i]] = i;
            }
            for (int i = 0; i < Particles.Length; i++)
            {
                int p = Parents[i];
                directParent[i] = Transforms[i] != null && p >= 0 && p < i && Transforms[p] != null && Transforms[i].parent == Transforms[p];
            }
            if (Transforms.Length > 0 && Transforms[0] != null)
            {
                Transform rp = Transforms[0].parent;
                if (rp != null && !particleByTransform.ContainsKey(rp) && (rp == Root.parent || !rp.IsChildOf(Root)))
                {
                    RootParent = rp;
                    RootParentDirect = true;
                }
            }
        }
        public bool Valid
        {
            get {
                if (Component == null || Root == null) return false;
                IList list = Accessor.Particles(Component);
                return list.Count == Particles.Length && list.Count > 0 && object.ReferenceEquals(list[0], Particles[0]);
            }
        }
        public bool Eligible { get { return Valid && Component.isActiveAndEnabled && Accessor.Weight(Component) > 0; } }
        public bool Culled
        {
            get {
                DynamicBone d = Component as DynamicBone;
                return d != null && d.m_DistantDisable && Accessor.DistantDisabled(Component);
            }
        }
        Matrix4x4 ReferenceMatrix(Transform bone)
        {
            if (bone == null) return Matrix4x4.identity;
            int index;
            if (!particleByTransform.TryGetValue(bone, out index))
            {
                // Only climb through the local skirt hierarchy.
                if (bone == Root.parent || !bone.IsChildOf(Root)) return bone.localToWorldMatrix;
                return ReferenceMatrix(bone.parent) * Matrix4x4.TRS(bone.localPosition, bone.localRotation, bone.localScale);
            }
            return ReferenceMatrix(bone.parent) * Matrix4x4.TRS(Accessor.InitialPosition(Particles[index]), Accessor.InitialRotation(Particles[index]), bone.localScale);
        }
        public Vector3 Reference(int index)
        {
            if (refsCached && index >= 0 && index < refPositions.Length) return refPositions[index];
            if (Transforms[index] != null) return ReferenceMatrix(Transforms[index]).MultiplyPoint3x4(Vector3.zero);
            int parent = Parents[index];
            return parent >= 0 ? ReferenceMatrix(Transforms[parent]).MultiplyPoint3x4(Accessor.EndOffset(Particles[index])) : Root.position;
        }
        // Read reference parent/localScale and colliders on main thread; defer TRS math to worker.
        public void CacheFrame(
            Dictionary<DynamicBoneCollider, CachedCollider> colliderCache,
            Dictionary<DynamicBoneCollider, Transform> colliderTransforms,
            Dictionary<Transform, Matrix4x4> parentMatrixCache)
        {
            int count = Particles.Length;
            if (!Simulated)
            {
                for (int i = 0; i < count; i++)
                    livePositions[i] = Transforms[i] != null ? Transforms[i].position : Reference(i);
            }
            else
            {
                ResetTransformsForApply();
            }
            refsNeedMath = false;
            if (RootParentDirect && RootParent != null)
            {
                if (parentMatrixCache == null || !parentMatrixCache.TryGetValue(RootParent, out cachedRootParentMatrix))
                {
                    cachedRootParentMatrix = RootParent.localToWorldMatrix;
                    if (parentMatrixCache != null) parentMatrixCache[RootParent] = cachedRootParentMatrix;
                }
            }
            for (int i = 0; i < count; i++)
            {
                Transform t = Transforms[i];
                if (t != null)
                {
                    if ((i == 0 && RootParentDirect) || directParent[i])
                    {
                        Vector3 ls = t.localScale;
                        Vector3 ip = Accessor.InitialPosition(Particles[i]);
                        Quaternion iq = Accessor.InitialRotation(Particles[i]);
                        if (!initTrsValid[i]
                            || ls.x != cachedLocalScales[i].x || ls.y != cachedLocalScales[i].y || ls.z != cachedLocalScales[i].z
                            || ip.x != cachedInitPos[i].x || ip.y != cachedInitPos[i].y || ip.z != cachedInitPos[i].z
                            || iq.x != cachedInitRot[i].x || iq.y != cachedInitRot[i].y || iq.z != cachedInitRot[i].z || iq.w != cachedInitRot[i].w)
                        {
                            cachedLocalScales[i] = ls;
                            cachedInitPos[i] = ip;
                            cachedInitRot[i] = iq;
                            cachedInitTrs[i] = Matrix4x4.TRS(ip, iq, ls);
                            initTrsValid[i] = true;
                        }
                        refsNeedMath = true;
                    }
                    else
                    {
                        Matrix4x4 m = ReferenceMatrix(t);
                        refMatrices[i] = m;
                        refPositions[i] = new Vector3(m.m03, m.m13, m.m23);
                    }
                }
                else
                {
                    int p = Parents[i];
                    if (p >= 0 && p < i && Transforms[p] != null)
                        refsNeedMath = true;
                    else if (p >= 0 && Transforms[p] != null)
                        refPositions[i] = ReferenceMatrix(Transforms[p]).MultiplyPoint3x4(Accessor.EndOffset(Particles[i]));
                    else
                        refPositions[i] = Root.position;
                }
            }
            if (!refsNeedMath)
            {
                refsCached = true;
                cachedRootPosition = Convert.ToV(count > 0 && object.ReferenceEquals(Transforms[0], Root) ? refPositions[0] : Root.position);
            }
            else if (count == 0 || !object.ReferenceEquals(Transforms[0], Root))
            {
                cachedRootPosition = Convert.ToV(Root.position);
            }
            DynamicBone bone = Component as DynamicBone;
            if (bone != null)
            {
                DynamicBone.FreezeAxis saved = bone.m_FreezeAxis;
                bool releaseAxis = isSkirtFrontZero && saved == DynamicBone.FreezeAxis.X && HasKKColliders;
                cachedFreeze = releaseAxis ? DynamicBone.FreezeAxis.None : saved;
                cachedStepForce = StepForceCached(bone);
                CacheBodyColliders(bone, colliderCache, colliderTransforms);
            }
        }
        static Matrix4x4 MakeTrs(Vector3 p, Quaternion q, Vector3 s)
        {
            float x = q.x * 2f, y = q.y * 2f, z = q.z * 2f;
            float xx = q.x * x, yy = q.y * y, zz = q.z * z;
            float xy = q.x * y, xz = q.x * z, yz = q.y * z;
            float wx = q.w * x, wy = q.w * y, wz = q.w * z;
            Matrix4x4 m;
            m.m00 = (1f - (yy + zz)) * s.x; m.m01 = (xy - wz) * s.y; m.m02 = (xz + wy) * s.z; m.m03 = p.x;
            m.m10 = (xy + wz) * s.x; m.m11 = (1f - (xx + zz)) * s.y; m.m12 = (yz - wx) * s.z; m.m13 = p.y;
            m.m20 = (xz - wy) * s.x; m.m21 = (yz + wx) * s.y; m.m22 = (1f - (xx + yy)) * s.z; m.m23 = p.z;
            m.m30 = 0f; m.m31 = 0f; m.m32 = 0f; m.m33 = 1f;
            return m;
        }
        // Worker-thread safe: completes TRS multiplies deferred from CacheFrame().
        public void FinishCacheMath()
        {
            if (!refsNeedMath) return;
            refsNeedMath = false;
            int count = Particles.Length;
            for (int i = 0; i < count; i++)
            {
                if (Transforms[i] != null)
                {
                    if (i == 0 && RootParentDirect)
                    {
                        Matrix4x4 m = cachedRootParentMatrix * cachedInitTrs[0];
                        refMatrices[0] = m;
                        refPositions[0] = new Vector3(m.m03, m.m13, m.m23);
                    }
                    else if (directParent[i])
                    {
                        Matrix4x4 m = refMatrices[Parents[i]] * cachedInitTrs[i];
                        refMatrices[i] = m;
                        refPositions[i] = new Vector3(m.m03, m.m13, m.m23);
                    }
                }
                else
                {
                    int p = Parents[i];
                    if (p >= 0 && p < i && Transforms[p] != null)
                        refPositions[i] = refMatrices[p].MultiplyPoint3x4(Accessor.EndOffset(Particles[i]));
                }
            }
            refsCached = true;
            if (count > 0 && object.ReferenceEquals(Transforms[0], Root))
                cachedRootPosition = Convert.ToV(refPositions[0]);
        }
        V3 StepForceCached(DynamicBone bone)
        {
            Vector3 gravity = Accessor.Gravity(Component);
            Vector3 localGrav = Accessor.LocalGravity(Component);
            if (gravity.sqrMagnitude > 0f && localGrav.sqrMagnitude > 0f)
            {
                Vector3 dir = gravity.normalized;
                Vector3 rest = Root.TransformDirection(localGrav);
                float dot = Vector3.Dot(rest, dir);
                if (dot > 0f) gravity -= dir * dot;
            }
            return Convert.ToV((gravity + Accessor.Force(Component)) * cachedObjectScale);
        }
        internal static bool IsPluginLegCollider(DynamicBoneCollider dc)
        {
            if (dc == null) return false;
            string name = dc.name;
            if (string.IsNullOrEmpty(name)) return false;
            if (!name.StartsWith("KK_Colliders_", StringComparison.OrdinalIgnoreCase)
                && !name.StartsWith("KKS_Colliders_", StringComparison.OrdinalIgnoreCase))
                return false;
            string lower = name.ToLowerInvariant();
            return lower.Contains("thigh") || lower.Contains("leg") || lower.Contains("siri") || lower.Contains("waist");
        }
        internal static CachedCollider SampleDynamicCollider(DynamicBoneCollider dc, Dictionary<DynamicBoneCollider, Transform> colliderTransforms)
        {
            CachedCollider entry = new CachedCollider();
            if (IsPluginLegCollider(dc)) return entry;
            if (dc.isActiveAndEnabled) entry.State = 2;
            else if (dc.enabled) entry.State = 1;
            else return entry;
            Transform tr;
            if (colliderTransforms == null || !colliderTransforms.TryGetValue(dc, out tr))
            {
                tr = dc.transform;
                if (colliderTransforms != null) colliderTransforms[dc] = tr;
            }
#if COM3D2
            float radius = dc.m_Radius * Mathf.Abs(tr.lossyScale.x);
            float half = dc.m_Height * 0.5f - dc.m_Radius;
#else
            float radius = dc.m_Radius * Mathf.Abs(tr.lossyScale.z);
            float half = (dc.m_Height - dc.m_Radius) * 0.5f;
#endif
            Vector3 c0 = dc.m_Center, c1 = dc.m_Center;
            if (half > 0f)
            {
                if (dc.m_Direction == DynamicBoneCollider.Direction.X) { c0.x -= half; c1.x += half; }
                else if (dc.m_Direction == DynamicBoneCollider.Direction.Y) { c0.y -= half; c1.y += half; }
                else { c0.z -= half; c1.z += half; }
            }
            entry.Bc.A = Convert.ToV(tr.TransformPoint(c0));
            entry.Bc.B = Convert.ToV(tr.TransformPoint(c1));
            entry.Bc.Radius = radius;
            entry.Bc.Inside = dc.m_Bound != DynamicBoneCollider.Bound.Outside;
            return entry;
        }
        void CacheBodyColliders(DynamicBone bone, Dictionary<DynamicBoneCollider, CachedCollider> colliderCache, Dictionary<DynamicBoneCollider, Transform> colliderTransforms)
        {
#if COM3D2
            List<DynamicBoneColliderBase> list = bone.m_Colliders;
#else
            List<DynamicBoneCollider> list = bone.m_Colliders;
#endif
            tmpColliders.Clear();
            if (list != null)
            {
                int listCount = list.Count;
                for (int i = 0; i < listCount; i++)
                {
                    DynamicBoneCollider dc = list[i] as DynamicBoneCollider;
                    if (object.ReferenceEquals(dc, null)) continue;
                    CachedCollider entry;
                    if (colliderCache != null && colliderCache.TryGetValue(dc, out entry))
                    {
                        if (entry.State != 0) tmpColliders.Add(entry.Bc);
                        continue;
                    }
                    if (dc == null) continue;
                    entry = SampleDynamicCollider(dc, colliderTransforms);
                    if (colliderCache != null) colliderCache[dc] = entry;
                    if (entry.State != 0) tmpColliders.Add(entry.Bc);
                }
            }
            int count = tmpColliders.Count;
            if (bodyColliders.Length != count) bodyColliders = new BodyCollider[count];
            if (count > 0) tmpColliders.CopyTo(bodyColliders);
        }
        public void ApplyNativeParticles(float[] outPos, float[] outPrev)
        {
            int count = Particles.Length;
            for (int i = 0; i < count; i++)
            {
                int o = (Offset + i) * 3;
                Accessor.SetPosition(Particles[i], new Vector3(outPos[o], outPos[o + 1], outPos[o + 2]));
                Accessor.SetPrevious(Particles[i], new Vector3(outPrev[o], outPrev[o + 1], outPrev[o + 2]));
            }
            Accessor.SetObjectMove(Component, Vector3.zero);
            Integrated = true;
        }
        internal void FillNative(ref SgChainFrame cf, SgNodeFrame[] nodes, ref SgBodyCollider[] bodyCols, ref int bcCursor)
        {
            cf.RootParentMat = cachedRootParentMatrix;
            cf.CachedScale = cachedScale;
            cf.CachedWeight = cachedWeight;
            cf.CachedObjectScale = cachedObjectScale;
            cf.RootPx = cachedRootPosition.X; cf.RootPy = cachedRootPosition.Y; cf.RootPz = cachedRootPosition.Z;
            cf.ForceX = cachedStepForce.X; cf.ForceY = cachedStepForce.Y; cf.ForceZ = cachedStepForce.Z;
            Vector3 mv = Accessor.ObjectMove(Component);
            cf.MoveX = mv.x; cf.MoveY = mv.y; cf.MoveZ = mv.z;
            cf.FreezeAxis = (int)cachedFreeze;
            cf.BcStart = bcCursor;
            int bcc = bodyColliders.Length;
            cf.BcCount = bcc;
            if (bcc > 0)
            {
                if (bcCursor + bcc > bodyCols.Length) Array.Resize(ref bodyCols, Math.Max(bodyCols.Length * 2, bcCursor + bcc));
                for (int c = 0; c < bcc; c++)
                {
                    BodyCollider bc = bodyColliders[c];
                    SgBodyCollider sbc;
                    sbc.Ax = bc.A.X; sbc.Ay = bc.A.Y; sbc.Az = bc.A.Z;
                    sbc.Bx = bc.B.X; sbc.By = bc.B.Y; sbc.Bz = bc.B.Z;
                    sbc.Radius = bc.Radius; sbc.Inside = bc.Inside ? (byte)1 : (byte)0;
                    sbc.P0 = sbc.P1 = sbc.P2 = 0;
                    bodyCols[bcCursor++] = sbc;
                }
            }
            int count = Particles.Length;
            for (int i = 0; i < count; i++)
            {
                object part = Particles[i];
                SgNodeFrame nf = new SgNodeFrame();
                Vector3 pos = Accessor.Position(part), prev = Accessor.Previous(part);
                nf.PosX = pos.x; nf.PosY = pos.y; nf.PosZ = pos.z;
                nf.PrevX = prev.x; nf.PrevY = prev.y; nf.PrevZ = prev.z;
                nf.Damp = Accessor.Damping(part); nf.Elast = Accessor.Elasticity(part);
                nf.Stiff = Accessor.Stiffness(part); nf.Inert = Accessor.Inert(part);
                nf.Radius = Accessor.Radius(part);
                if (Transforms[i] != null)
                {
                    if ((i == 0 && RootParentDirect) || directParent[i])
                    {
                        nf.Mode = (byte)(i == 0 && RootParentDirect ? 0 : 1);
                        Vector3 sc = cachedLocalScales[i], ip = Accessor.InitialPosition(part);
                        Quaternion iq = Accessor.InitialRotation(part);
                        nf.ScaleX = sc.x; nf.ScaleY = sc.y; nf.ScaleZ = sc.z;
                        nf.InitPx = ip.x; nf.InitPy = ip.y; nf.InitPz = ip.z;
                        nf.InitQx = iq.x; nf.InitQy = iq.y; nf.InitQz = iq.z; nf.InitQw = iq.w;
                    }
                    else
                    {
                        nf.Mode = 3;
                        nf.FbMat = refMatrices[i];
                        nf.FbPos = refPositions[i];
                    }
                }
                else
                {
                    int p = Parents[i];
                    if (p >= 0 && p < i && Transforms[p] != null)
                    {
                        nf.Mode = 2;
                        Vector3 eo = Accessor.EndOffset(part);
                        nf.EndOx = eo.x; nf.EndOy = eo.y; nf.EndOz = eo.z;
                    }
                    else
                    {
                        nf.Mode = 4;
                        nf.FbPos = refPositions[i];
                    }
                }
                nodes[Offset + i] = nf;
            }
        }
        public void Read(Node[] output)
        {
            float scale = refsCached ? cachedScale : Mathf.Max(Mathf.Abs(Component.transform.lossyScale.x), 0.00001f);
            for (int i = 0; i < Particles.Length; i++)
            {
                V3 pos, prev;
                if (Simulated)
                {
                    pos = Convert.ToV(Accessor.Position(Particles[i]));
                    prev = Convert.ToV(Accessor.Previous(Particles[i]));
                }
                else
                {
                    Vector3 current = refsCached ? livePositions[i] : (Transforms[i] != null ? Transforms[i].position : Reference(i));
                    pos = prev = Convert.ToV(current);
                }
                output[Offset + i] = new Node {
                    Position = pos, Previous = prev,
                    Reference = Convert.ToV(Reference(i)), Radius = Mathf.Max(0, Accessor.Radius(Particles[i]) * scale),
                    InverseMass = Simulated && Parents[i] >= 0 ? 1 : 0
                };
            }
        }
        public void Write(Node[] input)
        {
            if (!Simulated) return;
            for (int i = 0; i < Particles.Length; i++)
            {
                Accessor.SetPosition(Particles[i], Convert.ToUnity(input[Offset + i].Position));
                Accessor.SetPrevious(Particles[i], Convert.ToUnity(input[Offset + i].Previous));
            }
        }
        // Native Dynamic Bone integrates on a fixed 60 Hz accumulator and, when
        // a frame is late, runs up to three steps back to back. Left to itself
        // it ran those three with nothing of this plugin's between them: the
        // garment drifted three steps toward native's own rest target and was
        // snapped back by the next solve - 30 mm on a standing character. So
        // the plugin owns the stepping. Prepare mirrors the head of native's
        // UpdateDynamicBones, Substep is one native integrate-and-constrain,
        // and the garment solves after every one of them.
        public bool Prepare(Dictionary<Transform, CachedObjTransform> objCache, bool alreadyValid, int frame)
        {
            Simulated = false; Integrated = false;
            if ((!alreadyValid && !Valid) || !Component.isActiveAndEnabled || Accessor.Weight(Component) <= 0 || LastFrame == frame) return false;
            LastFrame = frame;
            DynamicBone db = Component as DynamicBone;
            if (db != null && db.m_DistantDisable)
            {
                if (Accessor.CheckDistance != null) Accessor.CheckDistance(Component);
                if (Accessor.DistantDisabled(Component)) return false;
            }
            Transform t = ComponentTransform;
            CachedObjTransform ot;
            if (objCache == null || !objCache.TryGetValue(t, out ot))
            {
                ot.ObjScale = Mathf.Abs(t.lossyScale.x);
                ot.Position = t.position;
                if (objCache != null) objCache[t] = ot;
            }
            float objScale = ot.ObjScale;
            Vector3 pos = ot.Position;
            cachedObjectScale = objScale;
            cachedScale = objScale > 0.00001f ? objScale : 0.00001f;
            cachedWeight = Accessor.Weight(Component);
            Accessor.SetObjectScale(Component, objScale);
            Accessor.SetObjectMove(Component, pos - Accessor.ObjectPrevPosition(Component));
            Accessor.SetObjectPrevPosition(Component, pos);
            Simulated = true;
            return true;
        }
        public bool Prepare() { return Prepare(null, false, Time.frameCount); }
        public float Rate { get { return Accessor.UpdateRate(Component); } }
        bool[] heldLocal = new bool[0];
        public void Substep(bool[] held) { Substep(held, null, null); }
        // rest: the rig's rest pose for every node of the garment; draped: the
        // same pose laid over the body (Core.Drape). The port's springs pull
        // toward draped; lengths still come from the rig.
        public void ResetTransformsForApply()
        {
            for (int i = 0; i < Particles.Length; i++)
            {
                Transform t = Transforms[i];
                if (t == null) continue;
                t.localPosition = Accessor.InitialPosition(Particles[i]);
                t.localRotation = Accessor.InitialRotation(Particles[i]);
            }
        }
        // Pure-math substep for the ported integrator; requires CacheFrame() on main thread first.
        public void SubstepMath(bool[] held, V3[] rest, V3[] draped)
        {
            if (!Simulated) return;
            if (heldLocal.Length != Particles.Length) heldLocal = new bool[Particles.Length];
            for (int i = 0; i < Particles.Length; i++) heldLocal[i] = held != null && Offset + i < held.Length && held[Offset + i];
            loadedMove = Convert.ToV(Accessor.ObjectMove(Component));
            LoadChainCached(cachedFreeze, rest, draped);
            RunPortCached();
            Accessor.SetObjectMove(Component, Vector3.zero);
            Integrated = true;
        }
        void LoadChainCached(DynamicBone.FreezeAxis freeze, V3[] rest, V3[] draped)
        {
            if (chain.Length != Particles.Length) chain = new ChainParticle[Particles.Length];
            if (rigRest.Length != Particles.Length) rigRest = new V3[Particles.Length];
            bool given = rest != null && Offset + Particles.Length <= rest.Length;
            bool laid = given && draped != null && Offset + Particles.Length <= draped.Length;
            for (int i = 0; i < Particles.Length; i++) rigRest[i] = given ? rest[Offset + i] : Convert.ToV(refPositions[i]);
            for (int i = 0; i < Particles.Length; i++)
            {
                object particle = Particles[i];
                ChainParticle c;
                c.Position = Convert.ToV(Accessor.Position(particle)); c.Previous = Convert.ToV(Accessor.Previous(particle));
                c.Rest = laid ? draped[Offset + i] : rigRest[i];
                c.Damping = Accessor.Damping(particle); c.Elasticity = Accessor.Elasticity(particle); c.Stiffness = Accessor.Stiffness(particle);
                c.Inert = Accessor.Inert(particle); c.Radius = Accessor.Radius(particle); c.Parent = Parents[i];
                c.RestLength = c.Parent >= 0 ? (rigRest[i] - rigRest[c.Parent]).Length : 0;
                c.FreezeNormal = new V3();
                if (freeze != DynamicBone.FreezeAxis.None && c.Parent >= 0 && Transforms[c.Parent] != null)
                {
                    Matrix4x4 frame = refMatrices[c.Parent];
                    Vector3 axis = freeze == DynamicBone.FreezeAxis.X ? frame.GetColumn(0) : freeze == DynamicBone.FreezeAxis.Y ? frame.GetColumn(1) : frame.GetColumn(2);
                    c.FreezeNormal = Convert.ToV(axis.normalized);
                }
                chain[i] = c;
            }
        }
        void RunPortCached()
        {
            if (Solver.Trace)
            {
                if (PortTrace.Length != chain.Length * 5) PortTrace = new float[chain.Length * 5];
                if (traceStart.Length != chain.Length) traceStart = new V3[chain.Length];
                for (int i = 0; i < chain.Length; i++) traceStart[i] = chain[i].Position;
            }
            NativeStep.Integrate(chain, cachedRootPosition, cachedStepForce, loadedMove);
            if (Solver.Trace) for (int i = 0; i < chain.Length; i++) PortTrace[i * 5] = (chain[i].Position - traceStart[i]).Length;
            NativeStep.Constrain(chain, cachedWeight, cachedObjectScale, bodyColliders, Tuning.Active.HeldRelax ? heldLocal : null, Solver.Trace ? PortTrace : null);
            for (int i = 0; i < Particles.Length; i++)
            {
                Accessor.SetPosition(Particles[i], Convert.ToUnity(chain[i].Position));
                Accessor.SetPrevious(Particles[i], Convert.ToUnity(chain[i].Previous));
            }
        }
        public void Substep(bool[] held, V3[] rest, V3[] draped)
        {
            if (!Simulated) return;
            if (heldLocal.Length != Particles.Length) heldLocal = new bool[Particles.Length];
            for (int i = 0; i < Particles.Length; i++) heldLocal[i] = held != null && Offset + i < held.Length && held[Offset + i];
            DynamicBone bone = Component as DynamicBone;
            DynamicBone.FreezeAxis saved = bone != null ? bone.m_FreezeAxis : DynamicBone.FreezeAxis.None;
            bool releaseAxis = isSkirtFrontZero && saved == DynamicBone.FreezeAxis.X && HasKKColliders;
            ResetTransformsForApply();
            bool port = Portable && (Coordinator.UsePort || Coordinator.ShadowPort);
            if (port) { loadedMove = Convert.ToV(Accessor.ObjectMove(Component)); LoadChain(releaseAxis ? DynamicBone.FreezeAxis.None : saved, rest, draped); }
            if (!Coordinator.UsePort || !Portable)
            {
                try
                {
                    if (releaseAxis) bone.m_FreezeAxis = DynamicBone.FreezeAxis.None;
                    Coordinator.Invoking = true; Coordinator.CurrentBone = this;
                    Accessor.Integrate(Component); Accessor.Constrain(Component);
                    Accessor.SetObjectMove(Component, Vector3.zero);
                    Integrated = true;
                }
                finally
                {
                    Coordinator.Invoking = false; Coordinator.CurrentBone = null;
                    if (releaseAxis && bone != null) bone.m_FreezeAxis = saved;
                }
                if (port) ShadowCompare();
                return;
            }
            RunPort();
            Accessor.SetObjectMove(Component, Vector3.zero);
            Integrated = true;
        }
        // Fill the port's chain from the live component: positions, the rest
        // pose from the rig, per-particle settings, and every collider the
        // component lists, placed in world space the way the game places them.
        void LoadChain(DynamicBone.FreezeAxis freeze, V3[] rest, V3[] draped)
        {
            if (chain.Length != Particles.Length) chain = new ChainParticle[Particles.Length];
            if (rigRest.Length != Particles.Length) rigRest = new V3[Particles.Length];
            bool given = rest != null && Offset + Particles.Length <= rest.Length;
            bool laid = given && draped != null && Offset + Particles.Length <= draped.Length;
            for (int i = 0; i < Particles.Length; i++) rigRest[i] = given ? rest[Offset + i] : Convert.ToV(Reference(i));
            DynamicBone bone = (DynamicBone)Component;
            for (int i = 0; i < Particles.Length; i++)
            {
                object particle = Particles[i];
                ChainParticle c;
                c.Position = Convert.ToV(Accessor.Position(particle)); c.Previous = Convert.ToV(Accessor.Previous(particle));
                c.Rest = laid ? draped[Offset + i] : rigRest[i];
                c.Damping = Accessor.Damping(particle); c.Elasticity = Accessor.Elasticity(particle); c.Stiffness = Accessor.Stiffness(particle);
                c.Inert = Accessor.Inert(particle); c.Radius = Accessor.Radius(particle); c.Parent = Parents[i];
                c.RestLength = c.Parent >= 0 ? (rigRest[i] - rigRest[c.Parent]).Length : 0;
                c.FreezeNormal = new V3();
                if (freeze != DynamicBone.FreezeAxis.None && c.Parent >= 0 && Transforms[c.Parent] != null)
                {
                    Matrix4x4 frame = ReferenceMatrix(Transforms[c.Parent]);
                    Vector3 axis = freeze == DynamicBone.FreezeAxis.X ? frame.GetColumn(0) : freeze == DynamicBone.FreezeAxis.Y ? frame.GetColumn(1) : frame.GetColumn(2);
                    c.FreezeNormal = Convert.ToV(axis.normalized);
                }
                chain[i] = c;
            }
#if COM3D2
            List<DynamicBoneColliderBase> list = bone.m_Colliders;
#else
            List<DynamicBoneCollider> list = bone.m_Colliders;
#endif
            int count = 0;
            if (list != null) foreach (DynamicBoneCollider dc in list) if (dc != null && dc.enabled && !IsPluginLegCollider(dc)) count++;
            if (bodyColliders.Length != count) bodyColliders = new BodyCollider[count];
            int n = 0;
            if (list != null) foreach (DynamicBoneCollider dc in list)
            {
                if (dc == null || !dc.enabled || IsPluginLegCollider(dc)) continue;
                BodyCollider bc;
#if COM3D2
                float radius = dc.m_Radius * Mathf.Abs(dc.transform.lossyScale.x);
                float half = dc.m_Height * 0.5f - dc.m_Radius;
#else
                float radius = dc.m_Radius * Mathf.Abs(dc.transform.lossyScale.z);
                float half = (dc.m_Height - dc.m_Radius) * 0.5f;
#endif
                Vector3 c0 = dc.m_Center, c1 = dc.m_Center;
                if (half > 0f)
                {
                    if (dc.m_Direction == DynamicBoneCollider.Direction.X) { c0.x -= half; c1.x += half; }
                    else if (dc.m_Direction == DynamicBoneCollider.Direction.Y) { c0.y -= half; c1.y += half; }
                    else { c0.z -= half; c1.z += half; }
                }
                bc.A = Convert.ToV(dc.transform.TransformPoint(c0)); bc.B = Convert.ToV(dc.transform.TransformPoint(c1));
                bc.Radius = radius; bc.Inside = dc.m_Bound != DynamicBoneCollider.Bound.Outside;
                bodyColliders[n++] = bc;
            }
        }
        V3 StepForce()
        {
            DynamicBone bone = (DynamicBone)Component;
            Vector3 gravity = Accessor.Gravity(Component);
            Vector3 dir = gravity.normalized;
            Vector3 rest = bone.m_Root.TransformDirection(Accessor.LocalGravity(Component));
            gravity -= dir * Mathf.Max(Vector3.Dot(rest, dir), 0f);
            return Convert.ToV((gravity + Accessor.Force(Component)) * Accessor.ObjectScale(Component));
        }
        void RunPort()
        {
            if (Solver.Trace)
            {
                if (PortTrace.Length != chain.Length * 5) PortTrace = new float[chain.Length * 5];
                if (traceStart.Length != chain.Length) traceStart = new V3[chain.Length];
                for (int i = 0; i < chain.Length; i++) traceStart[i] = chain[i].Position;
            }
            NativeStep.Integrate(chain, Convert.ToV(Root.position), StepForce(), Convert.ToV(Accessor.ObjectMove(Component)));
            if (Solver.Trace) for (int i = 0; i < chain.Length; i++) PortTrace[i * 5] = (chain[i].Position - traceStart[i]).Length;
            NativeStep.Constrain(chain, Accessor.Weight(Component), Accessor.ObjectScale(Component), bodyColliders, Tuning.Active.HeldRelax ? heldLocal : null, Solver.Trace ? PortTrace : null);
            for (int i = 0; i < Particles.Length; i++)
            {
                Accessor.SetPosition(Particles[i], Convert.ToUnity(chain[i].Position));
                Accessor.SetPrevious(Particles[i], Convert.ToUnity(chain[i].Previous));
            }
        }
        // Shadow: the port runs on the same input native just had, and the
        // largest difference between the two answers is kept for Diagnostics.
        // The particles keep native's answer.
        void ShadowCompare()
        {
            NativeStep.Integrate(chain, Convert.ToV(Root.position), StepForce(), loadedMove);
            NativeStep.Constrain(chain, Accessor.Weight(Component), Accessor.ObjectScale(Component), bodyColliders);
            float worst = 0;
            for (int i = 0; i < Particles.Length; i++)
            {
                float d = (chain[i].Position - Convert.ToV(Accessor.Position(Particles[i]))).Length;
                if (d > worst) worst = d;
            }
            PortDeviation = Mathf.Max(worst, PortDeviation * .98f);
        }
        V3 loadedMove;
        V3[] rigRest = new V3[0];
        // Diagnostics (Solver.Trace): what the last port step did to each particle.
        public float[] PortTrace = new float[0];
        V3[] traceStart = new V3[0];
        // A frame with no fixed step due: native's skip path would shift the
        // particles with the object and then re-impose its own stiffness
        // envelope on particles this plugin has placed. Keep the placement and
        // do only the shift.
        public void Carry()
        {
            if (!Simulated) return;
            Vector3 move = Accessor.ObjectMove(Component);
            Accessor.SetObjectMove(Component, Vector3.zero);
            if (move.sqrMagnitude <= 0) return;
            for (int i = 0; i < Particles.Length; i++)
            {
                if (Parents[i] < 0) continue;
                Accessor.SetPosition(Particles[i], Accessor.Position(Particles[i]) + move);
                Accessor.SetPrevious(Particles[i], Accessor.Previous(Particles[i]) + move);
            }
        }
        public void MarkIntegrated() { Integrated = true; }
    }
    internal static class Convert
    {
        public static V3 ToV(Vector3 v) { return new V3(v.x, v.y, v.z); }
        public static Vector3 ToUnity(V3 v) { return new Vector3(v.X, v.Y, v.Z); }
    }
}
