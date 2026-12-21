using System;
using System.Collections.Generic;
using UnityEngine;
using SkirtGuard.Core;
#if COM3D2
using ChaControl = TBody;
#endif

namespace SkirtGuard
{
    // Linearize the rendered surface near its current bone panel.
    // Resample after write-back because skin rotations are not linear translations.
    internal sealed class SkinnedSurface : IDisposable
    {
        sealed class Skin
        {
            public SkinnedMeshRenderer Renderer;
            public int[] Owners;
            public int[] Indices;
            public int SelectedCount;
            public Mesh Baked;
            public List<Vector3> Vertices=new List<Vector3>();
        }
        readonly List<Skin> skins=new List<Skin>();
        const float Band=.03f;
        float[] measured=new float[0];
        readonly Solver solver;
        public int SelectedVertices,SampledVertices;
        public SkinnedSurface(ChaControl cc,List<BoneAdapter> bones,Solver target)
        {
            solver=target;Dictionary<Transform,int> selected=new Dictionary<Transform,int>();
            List<Skin> candidates=new List<Skin>();
            foreach(BoneAdapter bone in bones)for(int i=0;i<bone.Transforms.Length;i++)if(bone.Transforms[i]!=null)selected[bone.Transforms[i]]=bone.Offset+i;
            int count=0;
            foreach(SkinnedMeshRenderer renderer in cc.GetComponentsInChildren<SkinnedMeshRenderer>(true))
            {
                if(renderer.sharedMesh==null)continue;
                Transform[] rig=renderer.bones;bool any=false;int[] owned=new int[rig.Length];
                for(int i=0;i<rig.Length;i++){int node;owned[i]=rig[i]!=null && selected.TryGetValue(rig[i],out node)?node:-1;any|=owned[i]>=0;}
                if(!any)continue;
                BoneWeight[] weights=renderer.sharedMesh.boneWeights;Skin skin=new Skin{Renderer=renderer,Owners=new int[weights.Length]};
                for(int i=0;i<weights.Length;i++)
                {
                    BoneWeight w=weights[i];float influence=Weight(owned,w.boneIndex0,w.weight0)+Weight(owned,w.boneIndex1,w.weight1)+Weight(owned,w.boneIndex2,w.weight2)+Weight(owned,w.boneIndex3,w.weight3);
                    int index=w.boneIndex0;float largest=Weight(owned,index,w.weight0);
                    float next=Weight(owned,w.boneIndex1,w.weight1);if(next>largest){largest=next;index=w.boneIndex1;}
                    next=Weight(owned,w.boneIndex2,w.weight2);if(next>largest){largest=next;index=w.boneIndex2;}
                    next=Weight(owned,w.boneIndex3,w.weight3);if(next>largest){largest=next;index=w.boneIndex3;}
                    skin.Owners[i]=influence>.5f?owned[index]:-1;
                }
                skin.SelectedCount=SurfaceMapping.SelectedIndices(skin.Owners).Length;
                skin.Indices=SurfaceMapping.SampledIndices(skin.Owners,2048);
                if(skin.SelectedCount==0)continue;
                skin.Vertices.Capacity=weights.Length;candidates.Add(skin);
            }
            int bestSelected=0,bestTotal=1;
            foreach(Skin skin in candidates)
                if(skin.SelectedCount*(long)bestTotal>bestSelected*(long)skin.Owners.Length)
                {bestSelected=skin.SelectedCount;bestTotal=skin.Owners.Length;}
            foreach(Skin skin in candidates)
                if(SurfaceMapping.IncludeRenderer(skin.SelectedCount,skin.Owners.Length,bestSelected,bestTotal))
                {skin.Baked=new Mesh();count+=skin.Indices.Length;SelectedVertices+=skin.SelectedCount;SampledVertices+=skin.Indices.Length;skins.Add(skin);}
            solver.SurfaceContacts=new SurfaceContact[0];
        }
        static float Weight(int[] selected,int index,float weight){return index>=0 && index<selected.Length && selected[index]>=0?weight:0;}
        // For every capsule and every node: how much further in than the node
        // does the cloth the node carries reach, measured along the capsule's
        // radial. That is the extra clearance the node needs so its cloth clears
        // the body. Only vertices already inside the clearance band count, so a
        // satisfied requirement measures as what it is and nothing is pushed
        // twice. Written into the solver; nothing is moved here.
        public int Sample()
        {
            Node[] nodes=solver.Nodes;Capsule[] caps=solver.Colliders;
            int size=caps.Length*nodes.Length;
            if(solver.SurfaceExtra.Length!=size)solver.SurfaceExtra=new float[size];
            if(measured.Length!=size)measured=new float[size];else for(int i=0;i<size;i++)measured[i]=0;
            int contacts=0;
            foreach(Skin skin in skins)
            {
                SkinnedMeshRenderer renderer=skin.Renderer;
                if(renderer==null || !renderer.enabled || !renderer.gameObject.activeInHierarchy)continue;
                renderer.BakeMesh(skin.Baked);skin.Baked.GetVertices(skin.Vertices);
                Vector3 rPos=renderer.transform.position;Quaternion rRot=renderer.transform.rotation;
                for(int i=0;i<skin.Indices.Length;i++)
                {
                    int v=skin.Indices[i];if(v>=skin.Vertices.Count)continue;
                    int owner=skin.Owners[v];if(owner<0||owner>=nodes.Length||nodes[owner].InverseMass<=0)continue;
                    V3 point=Convert.ToV(rPos+rRot*skin.Vertices[v]);
                    for(int c=0;c<caps.Length;c++)
                    {
                        Capsule cap=caps[c];if(cap.Radius<=0)continue;
                        // Measured for any cloth near the capsule, not only cloth already
                        // inside it: a requirement that vanished the moment it was met
                        // let the node fall back in and be pushed out again at the
                        // sample rate.
                        if(!Geometry.NearCapsuleBounds(point,cap,solver.Margin+Band))continue;
                        float clearance=cap.Radius+solver.Margin;
                        float vertexDistance=(point-Geometry.OnSegment(point,cap.A,cap.B)).Length;
                        if(vertexDistance>=clearance+Band)continue;
                        V3 nodePoint=nodes[owner].Position;
                        float nodeDistance=(nodePoint-Geometry.OnSegment(nodePoint,cap.A,cap.B)).Length;
                        float extra=nodeDistance-vertexDistance;
                        if(extra<=0)continue;
                        int slot=c*nodes.Length+owner;
                        if(extra>measured[slot]){if(measured[slot]<=0)contacts++;measured[slot]=extra;}
                    }
                }
            }
            float limit=solver.MaxSurfaceExtra,blend=solver.SurfaceExtraBlend;
            for(int i=0;i<size;i++)
            {
                float target=measured[i]>limit?limit:measured[i];
                solver.SurfaceExtra[i]+=(target-solver.SurfaceExtra[i])*blend;
                if(solver.SurfaceExtra[i]<.0002f)solver.SurfaceExtra[i]=0;
            }
            solver.SurfaceCount=0;
            return contacts;
        }
        public void Dispose(){foreach(Skin skin in skins)if(skin.Baked!=null)UnityEngine.Object.Destroy(skin.Baked);skins.Clear();}
    }
}
