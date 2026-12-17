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
                Gravity = Access.Get<Vector3>(type, "m_Gravity"), Force = Access.Get<Vector3>(type, "m_Force"), LocalGravity = Access.Get<Vector3>(type, "m_LocalGravity"),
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
            if (type == typeof(DynamicBone)) { a.DistantDisabled = Access.Get<bool>(type, "m_DistantDisabled"); a.CheckDistance = Access.Call(type, "CheckDistance"); }
            Cache.Add(type, a); return a;
        }
    }

    internal sealed class BoneAdapter
    {
        public readonly Behaviour Component;
        public readonly BoneAccess Accessor;
        public readonly Transform Root;
        public readonly GameObject Owner;
        public readonly string Key;
        public readonly bool Standard;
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
        readonly Dictionary<Transform, int> particleByTransform = new Dictionary<Transform, int>();
        // The ported integrator's view of this chain, and the largest distance
        // by which its answer differed from native's on the last shadow step.
        ChainParticle[] chain = new ChainParticle[0];
        BodyCollider[] bodyColliders = new BodyCollider[0];
        public float PortDeviation;
        public bool Portable { get { return Component is DynamicBone; } }

        public BoneAdapter(Behaviour component, GameObject owner, string key, bool standard, int order)
        {
            Component = component; Owner = owner; Key = key; Standard = standard; Order = order;
            LastFrame=Time.frameCount;
            Accessor = BoneAccess.For(component.GetType()); Root = Accessor.Root(component);
            IList particles = Accessor.Particles(component);
            Particles = new object[particles.Count]; Transforms = new Transform[particles.Count]; Parents = new int[particles.Count];
            for (int i = 0; i < Particles.Length; i++)
            {
                Particles[i] = particles[i]; Transforms[i] = Accessor.Transform(particles[i]); Parents[i] = Accessor.Parent(particles[i]);
                if (Transforms[i] != null) particleByTransform[Transforms[i]] = i;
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
            if (Transforms[index] != null) return ReferenceMatrix(Transforms[index]).MultiplyPoint3x4(Vector3.zero);
            int parent = Parents[index];
            return parent >= 0 ? ReferenceMatrix(Transforms[parent]).MultiplyPoint3x4(Accessor.EndOffset(Particles[index])) : Root.position;
        }
        public void Read(Node[] output)
        {
            float scale = Mathf.Max(Mathf.Abs(Component.transform.lossyScale.x), 0.00001f);
            for (int i = 0; i < Particles.Length; i++)
            {
                Vector3 current = Transforms[i] != null ? Transforms[i].position : Reference(i);
                // Hand the solver the previous position Dynamic Bone actually left
                // behind. Rebuilding it from the velocity measured BEFORE the native
                // projection re-injects that pre-projection velocity every frame, so
                // a garment resting on a thigh can never reach a state where nothing
                // moves: the elasticity pull and this plugin's push-out chase each
                // other forever and the cloth buzzes at rest.
                output[Offset + i] = new Node {
                    Position = Convert.ToV(Simulated ? Accessor.Position(Particles[i]) : current), Previous = Convert.ToV(Simulated ? Accessor.Previous(Particles[i]) : current),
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
        public bool Prepare()
        {
            Simulated = false; Integrated = false;
            if (!Eligible || LastFrame == Time.frameCount) return false;
            LastFrame = Time.frameCount;
            if (Accessor.CheckDistance != null && Component is DynamicBone && ((DynamicBone)Component).m_DistantDisable) Accessor.CheckDistance(Component);
            if (Culled) return false;
            Transform t = Component.transform;
            Accessor.SetObjectScale(Component, Mathf.Abs(t.lossyScale.x));
            Accessor.SetObjectMove(Component, t.position - Accessor.ObjectPrevPosition(Component));
            Accessor.SetObjectPrevPosition(Component, t.position);
            Simulated = true;
            return true;
        }
        public float Rate { get { return Accessor.UpdateRate(Component); } }
        bool[] heldLocal = new bool[0];
        public void Substep(bool[] held) { Substep(held, null, null); }
        // rest: the rig's rest pose for every node of the garment; draped: the
        // same pose laid over the body (Core.Drape). The port's springs pull
        // toward draped; lengths still come from the rig.
        public void Substep(bool[] held, V3[] rest, V3[] draped)
        {
            if (!Simulated) return;
            if (heldLocal.Length != Particles.Length) heldLocal = new bool[Particles.Length];
            for (int i = 0; i < Particles.Length; i++) heldLocal[i] = held != null && Offset + i < held.Length && held[Offset + i];
            DynamicBone bone = Component as DynamicBone;
            DynamicBone.FreezeAxis saved = bone != null ? bone.m_FreezeAxis : DynamicBone.FreezeAxis.None;
            bool releaseAxis = Order == 0 && saved == DynamicBone.FreezeAxis.X && BepInEx.Bootstrap.Chainloader.PluginInfos.ContainsKey("com.deathweasel.bepinex.colliders");
            // Native reads its rest pose off the bone transforms, and the
            // garment is applied to those transforms after every step, so the
            // init pose goes back before each one, as native's own Update does.
            for (int i = 0; i < Particles.Length; i++)
            {
                Transform t = Transforms[i];
                if (t == null) continue;
                t.localPosition = Accessor.InitialPosition(Particles[i]);
                t.localRotation = Accessor.InitialRotation(Particles[i]);
            }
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
            List<DynamicBoneCollider> list = bone.m_Colliders;
            int count = 0;
            if (list != null) foreach (DynamicBoneCollider dc in list) if (dc != null && dc.enabled) count++;
            if (bodyColliders.Length != count) bodyColliders = new BodyCollider[count];
            int n = 0;
            if (list != null) foreach (DynamicBoneCollider dc in list)
            {
                if (dc == null || !dc.enabled) continue;
                BodyCollider bc;
                float radius = dc.m_Radius * Mathf.Abs(dc.transform.lossyScale.z);
                float half = (dc.m_Height - dc.m_Radius) * 0.5f;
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
