using System.Collections.Generic;
using UnityEngine;
#if COM3D2
using ChaControl = TBody;
#endif

namespace SkirtGuard
{
    internal sealed class BindPose
    {
        readonly Dictionary<Transform, Matrix4x4> matrices = new Dictionary<Transform, Matrix4x4>();
        public BindPose(ChaControl cc, List<BoneAdapter> bones)
        {
            foreach (BoneAdapter b in bones)
                foreach (SkinnedMeshRenderer r in b.Owner.GetComponentsInChildren<SkinnedMeshRenderer>(true)) Add(r);
            foreach (SkinnedMeshRenderer r in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true)) Add(r);
#if COM3D2
            // The drawn body has its own copy of the skeleton; the colliders hang on the real one.
            SkinnedMeshRenderer body = BodyColliders.Renderer(cc);
            if (body != null)
                foreach (Transform copy in body.bones)
                {
                    Transform real = copy == null ? null : cc.GetBone(copy.name);
                    if (real != null && !matrices.ContainsKey(real) && matrices.ContainsKey(copy)) matrices.Add(real, matrices[copy]);
                }
#endif
        }
        void Add(SkinnedMeshRenderer renderer)
        {
            if (renderer.sharedMesh == null) return;
            Transform[] bones = renderer.bones; Matrix4x4[] poses = renderer.sharedMesh.bindposes;
            Matrix4x4 origin = renderer.transform.localToWorldMatrix;
            for (int i=0;i<bones.Length && i<poses.Length;i++)
            {
                Matrix4x4 known;
                if (bones[i]!=null && matrices.TryGetValue(bones[i],out known)) { origin=known*poses[i]; break; }
            }
            for (int i=0;i<bones.Length && i<poses.Length;i++)
                if (bones[i]!=null && !matrices.ContainsKey(bones[i])) matrices.Add(bones[i],origin*poses[i].inverse);
        }
        public bool TryGet(Transform transform, out Matrix4x4 matrix)
        {
            matrix = Matrix4x4.identity;
            if (transform == null) return false;
            if (matrices.TryGetValue(transform, out matrix)) return true;
            // A joint can be absent from the skin but have a bound shape bone.
            for(int i=0;i<transform.childCount;i++)
            {
                Transform child=transform.GetChild(i);Matrix4x4 childBind;
                if(matrices.TryGetValue(child,out childBind))
                { matrix=childBind*Matrix4x4.TRS(child.localPosition,child.localRotation,child.localScale).inverse;return true; }
            }
            Matrix4x4 parent;
            if (!TryGet(transform.parent,out parent)) return false;
            matrix=parent*Matrix4x4.TRS(transform.localPosition,transform.localRotation,transform.localScale);
            return true;
        }
    }
}
