using System;
using System.Collections.Generic;
using ExtensibleSaveFormat;
using KKAPI;
using KKAPI.Chara;
using UnityEngine;
using SkirtGuard.Core;

namespace SkirtGuard
{
    internal sealed class Candidate
    {
        public Behaviour Component;
        public GameObject Owner;
        public Transform Root;
        public string Key, Name, Group;
        public int Order;
        public bool Standard;
        public bool Automatic, DetectedClosed;
        public float DetectedLength;
        public int OwnedVertices, TotalVertices;
        public string Reason = "";
    }

    internal sealed class GroupDecision
    {
        public bool Closed;
        public float Length;
        public int OwnedVertices, TotalVertices;
        public Dictionary<string, int> Ranks;
    }

    internal sealed class DetectionSkin
    {
        public int Total, Owned;
        public int[] ChainOwned;
    }

    public sealed class GuardController : CharaCustomFunctionController
    {
        internal readonly List<Candidate> Candidates = new List<Candidate>();
        internal readonly List<Garment> Garments = new List<Garment>();
        internal readonly List<Behaviour> Aliases = new List<Behaviour>();
        readonly Dictionary<string, GroupDecision> decisions = new Dictionary<string, GroupDecision>();
        public OutfitProfile Profile = new OutfitProfile();
        internal bool Dirty = true;
        float nextScan;
        int fingerprint;
        int profileSlot = -1;
        Vector3 boundScale;
        Transform selfTransform;
        GameObject scaleWatchOwner;
        Transform[] scaleWatchBones;
        static readonly string[] ScaleWatchNames = new[]
        {
            "cf_s_waist02",
            "cf_s_thigh01_L", "cf_s_thigh01_R",
            "cf_s_thigh02_L", "cf_s_thigh02_R",
            "cf_s_leg01_L", "cf_s_leg01_R",
            "cf_j_thigh00_L", "cf_j_thigh00_R",
            "cf_j_leg01_L", "cf_j_leg01_R"
        };
        Studio.OCIChar studioCharacter;
        bool wasFk;
        public int GarmentCount { get { return Garments.Count; } }
        public int ChainCount { get { int n = 0; foreach (Garment g in Garments) n += g.Bones.Count; return n; } }
        bool StudioFk { get { return studioCharacter!=null && studioCharacter.oiCharInfo.enableFK && studioCharacter.oiCharInfo.activeFK.Length>6 && studioCharacter.oiCharInfo.activeFK[6]; } }
        public bool ProtectionEnabled { get { return Plugin.Instance != null && Plugin.EnabledSetting.Value && Profile.Enabled && isActiveAndEnabled && !StudioFk; } }
        public string DisplayName { get { return ChaControl != null ? ChaControl.chaFile.parameter.fullname : "Character"; } }

        protected override void OnReload(GameMode mode, bool maintainState)
        {
            if (!maintainState) LoadProfile();
            decisions.Clear(); Dirty = true;
            if (!Coordinator.Controllers.Contains(this)) Coordinator.Controllers.Add(this);
        }
        protected override void OnCoordinateBeingLoaded(ChaFileCoordinate coordinate, bool maintainState)
        { if (!maintainState) LoadProfile(); decisions.Clear(); Dirty = true; }
        protected override void OnCoordinateBeingSaved(ChaFileCoordinate coordinate) { SaveProfile(); }
        protected override void OnCardBeingSaved(GameMode mode) { SaveProfile(); }
        protected override void OnDestroy()
        { Release(); Coordinator.Controllers.Remove(this); base.OnDestroy(); }

        void LoadProfile()
        {
            profileSlot = (int)ChaControl.fileStatus.coordinateType;
            try
            {
                PluginData data = GetClothesExtData(); object value;
                Profile = data != null && data.version == 1 && data.data.TryGetValue("profile", out value) && value is string ? OutfitProfile.Read((string)value) : new OutfitProfile();
                if (Profile.Chains == null) Profile.Chains = new List<ChainChoice>();
                if (Profile.Excluded == null) Profile.Excluded = new List<string>();
            }
            catch (Exception e) { Profile = new OutfitProfile(); Plugin.Log.LogWarning("Could not load skirt settings: " + e.Message); }
        }
        public void SaveProfile()
        {
            EnsureCoordinate();
            PluginData data = new PluginData { version = 1 }; data.data["profile"] = Profile.Write(); SetClothesExtData(data);
            // nowCoordinate is a working copy. Slot changes reload the saved slot.
            if(profileSlot>=0 && profileSlot<ChaControl.chaFile.coordinate.Length) SetClothesExtData(data,profileSlot);
        }
        internal void EnsureCoordinate()
        {
            if (ChaControl == null || profileSlot == (int)ChaControl.fileStatus.coordinateType) return;
            Release(); LoadProfile(); decisions.Clear(); Dirty = true;
        }
        public void RecoverSkirts() { foreach (Garment garment in Garments) garment.RequestRecovery(); }
        // The manual rescan is the one place a recognised garment is reconsidered:
        // the user presses it after editing a rig, and expects a fresh answer.
        public void Rescan() { decisions.Clear(); Dirty = true; clothFailed = false; }

        internal void Tick()
        {
            List<Garment> parallelGarments = null;
            PrepareGarments(parallelGarments, Time.deltaTime);
            if (Cloth != null || (ProtectionEnabled && !Dirty && Time.deltaTime > 0f))
            {
                if (PrepareCloth(Time.deltaTime))
                {
                    Cloth.ComputeFrame();
                    Cloth.ApplyFrame();
                }
            }
        }
        bool tickFk, tickEnabled;
        internal void PrepareGarments(List<Garment> parallelOut, float deltaTime)
        {
            tickEnabled = false;
            if (ChaControl == null) return;
            EnsureCoordinate();
            bool fk = tickFk = StudioFk;
            if (fk != wasFk) { Release(); Dirty = true; wasFk = fk; }
            if (Time.unscaledTime >= nextScan)
            {
                nextScan = Time.unscaledTime + 1;
                int current = ScanCandidates();
                if (current != fingerprint) { fingerprint = current; Dirty = true; clothFailed = false; }
            }
            if (selfTransform == null) selfTransform = transform;
            Vector3 scale = selfTransform.lossyScale;
            if ((scale - boundScale).sqrMagnitude > 0.0001f) Dirty = true;
            if (Dirty) { Rebuild(); boundScale = scale; }
            bool enabled = Plugin.Instance != null && Plugin.EnabledSetting.Value && Profile.Enabled && !fk && isActiveAndEnabled;
            tickEnabled = enabled;
            if (!enabled) { DropCloth(); return; }
            if (deltaTime <= 0f) return;
            float margin = SafeValue(Profile.Margin, Plugin.MarginSetting.Value, 0, 0.05f);
            float strength = SafeValue(Profile.Strength, Plugin.StrengthSetting.Value, 0.1f, 1);
            int frame = Time.frameCount;
            for (int i = 0; i < Garments.Count; i++)
            {
                Garment garment = Garments[i];
                if (!garment.Valid) { Dirty = true; continue; }
                if (garment.PrepareStep(margin, strength, deltaTime, true, frame))
                {
                    if (parallelOut != null) parallelOut.Add(garment);
                    else { garment.ComputeStep(); garment.ApplyStep(); }
                }
            }
        }
        // Pushes the drawn cloth itself out of the drawn body, after every bone has moved. It moves no bone, so it also
        // covers a skirt the solver must leave alone because two sets of bones drive it (a jacket over a cheerleader skirt).
        internal ClothPass Cloth;
        internal bool PrepareClothBody(float deltaTime)
        {
            if (ChaControl == null || Dirty || !tickEnabled || deltaTime <= 0f) return false;
            if (!Tuning.Active.ClothPass || !Tuning.StopClipping.Value || tickFk || clothFailed) { DropCloth(); return false; }
            if (Cloth != null && Cloth.Stale) { DropCloth(); nextScan = 0; return false; }
            try
            {
                if (Cloth == null)
                {
                    List<Transform> roots = new List<Transform>();
                    foreach (Candidate c in Candidates)
                    {
                        if (c.Component == null || c.Root == null) { nextScan = 0; return false; }
                        if (c.Component.isActiveAndEnabled && Selected(c)) roots.Add(c.Root);
                    }
                    Cloth = new ClothPass(ChaControl, roots);
                }
                return Cloth.PrepareBody(deltaTime);
            }
            catch (Exception e)
            {
                HandleClothError(e);
                return false;
            }
        }
        internal bool PrepareCloth(float deltaTime)
        {
            if (!PrepareClothBody(deltaTime)) return false;
            Cloth.ComputeBody();
            return Cloth.PrepareCloths();
        }
        internal void HandleClothError(Exception e)
        {
            DropCloth(); clothFailed = true;
            Plugin.Log.LogWarning("Stop clipping does not work with this outfit and is off until it changes. The rest of SkirtGuard keeps running. " + e);
        }
        // Until the outfit changes or the skirt is rescanned.
        bool clothFailed;
        void DropCloth() { if (Cloth != null) { Cloth.Dispose(); Cloth = null; } }
        static float SafeValue(float value, float fallback, float min, float max)
        { return float.IsNaN(value) || float.IsInfinity(value) || value < 0 ? Mathf.Clamp(fallback, min, max) : Mathf.Clamp(value, min, max); }
        int ScanCandidates()
        {
            Dictionary<string,Candidate> previous=new Dictionary<string,Candidate>();
            foreach(Candidate candidate in Candidates)previous[candidate.Key]=candidate;
            Candidates.Clear();
            if(KoikatuAPI.GetCurrentGameMode()==GameMode.Studio && studioCharacter==null && Singleton<Studio.Studio>.IsInstance())
                foreach(Studio.ObjectCtrlInfo obj in Singleton<Studio.Studio>.Instance.dicObjectCtrl.Values)
                { Studio.OCIChar candidate=obj as Studio.OCIChar;if(candidate!=null && candidate.charInfo==ChaControl){studioCharacter=candidate;break;} }
            if (ChaControl.objClothes != null)
                for (int i = 0; i < ChaControl.objClothes.Length; i++) Collect(ChaControl.objClothes[i], "clothes:" + i);
            if (ChaControl.objAccessory != null)
                for (int i = 0; i < ChaControl.objAccessory.Length; i++) Collect(ChaControl.objAccessory[i], "accessory:" + i);
            int hash = 17;
            foreach (Candidate c in Candidates)
            {
                Candidate old;
                if(previous.TryGetValue(c.Key,out old))
                {
                    c.Automatic=old.Automatic;c.DetectedClosed=old.DetectedClosed;c.DetectedLength=old.DetectedLength;
                    c.OwnedVertices=old.OwnedVertices;c.TotalVertices=old.TotalVertices;c.Reason=old.Reason;
                }
                unchecked { hash = hash * 31 + c.Component.GetInstanceID(); hash = hash * 31 + (c.Component.isActiveAndEnabled ? 1 : 0); hash = hash * 31 + (c.Root == null ? 0 : c.Root.GetInstanceID()); }
                DynamicBone db=c.Component as DynamicBone;
                DynamicBone_Ver01 db1=c.Component as DynamicBone_Ver01;
                List<DynamicBoneCollider> colliders=db!=null?db.m_Colliders:db1.m_Colliders;
                if(colliders!=null)foreach(DynamicBoneCollider collider in colliders)
                    unchecked { hash=hash*31+(collider==null?0:collider.GetInstanceID()); hash=hash*31+(collider!=null && collider.isActiveAndEnabled?1:0); }
            }
            if (ChaControl.objBodyBone != null)
            {
                if (scaleWatchBones == null || scaleWatchOwner != ChaControl.objBodyBone)
                {
                    scaleWatchOwner = ChaControl.objBodyBone;
                    scaleWatchBones = new Transform[ScaleWatchNames.Length];
                    foreach (Transform t in ChaControl.objBodyBone.GetComponentsInChildren<Transform>(true))
                    {
                        for (int i = 0; i < ScaleWatchNames.Length; i++)
                            if (scaleWatchBones[i] == null && t.name == ScaleWatchNames[i]) scaleWatchBones[i] = t;
                    }
                }
                for (int i = 0; i < scaleWatchBones.Length; i++)
                {
                    Transform t = scaleWatchBones[i];
                    if (t == null) continue;
                    Vector3 s = t.localScale;
                    unchecked
                    {
                        hash = hash * 31 + Mathf.RoundToInt(s.x * 50f);
                        hash = hash * 31 + Mathf.RoundToInt(s.y * 50f);
                        hash = hash * 31 + Mathf.RoundToInt(s.z * 50f);
                    }
                }
            }
            return hash;
        }
        readonly List<DynamicBone> scanDb = new List<DynamicBone>();
        readonly List<DynamicBone_Ver01> scanDb1 = new List<DynamicBone_Ver01>();
        void Collect(GameObject owner, string ownerKey)
        {
            if (owner == null) return;
            scanDb.Clear(); owner.GetComponentsInChildren<DynamicBone>(true, scanDb);
            for (int i = 0; i < scanDb.Count; i++) AddCandidate(scanDb[i], scanDb[i].m_Root, owner, ownerKey);
            scanDb1.Clear(); owner.GetComponentsInChildren<DynamicBone_Ver01>(true, scanDb1);
            for (int i = 0; i < scanDb1.Count; i++) AddCandidate(scanDb1[i], scanDb1[i].m_Root, owner, ownerKey);
        }
        void AddCandidate(Behaviour component, Transform root, GameObject owner, string ownerKey)
        {
            if (root == null) return;
            int order;
            bool standard = Core.SkirtName.TryOrder(root.name,out order);
            Behaviour[] same = component.GetComponents<Behaviour>(); int ordinal = 0;
            foreach (Behaviour b in same) { if (b == component) break; if (b.GetType() == component.GetType()) ordinal++; }
            string key = ownerKey + "/" + Path(component.transform, owner.transform) + ":" + component.GetType().Name + ":" + ordinal + ":" + Path(root, ChaControl.transform);
            Transform anchor = root.parent != null ? root.parent.parent : root;
            Candidates.Add(new Candidate { Component = component, Root = root, Owner = owner, Key = key, Name = owner.name + " / " + root.name, Standard = standard, Order = order, Group = owner.GetInstanceID() + ":" + (anchor != null ? anchor.GetInstanceID() : root.GetInstanceID()) });
        }
        static string Path(Transform transform, Transform stop)
        {
            if (transform == null || transform == stop) return "";
            return Path(transform.parent, stop) + "/" + transform.name + "[" + transform.GetSiblingIndex() + "]";
        }
        internal ChainChoice Choice(string key) { return Profile.Chains.Find(delegate(ChainChoice c) { return c != null && c.Key == key; }); }
        internal bool Selected(Candidate c) { return !Profile.Excluded.Contains(c.Key) && (c.Automatic || Choice(c.Key) != null); }
        void Rebuild()
        {
            Release(); fingerprint = ScanCandidates(); Dirty = false;
            Dictionary<string, List<BoneAdapter>> groups = new Dictionary<string, List<BoneAdapter>>();
            Dictionary<string, bool> closedGroups = new Dictionary<string, bool>();
            List<BoneAdapter> adapters = new List<BoneAdapter>();
            List<Candidate> active = new List<Candidate>();
            foreach (Candidate c in Candidates)
            {
                if (!c.Component.isActiveAndEnabled) continue;
                BoneAccess access = BoneAccess.For(c.Component.GetType());
                if (access.Particles(c.Component).Count == 0) { Dirty = true; continue; }
                ChainChoice choice = Choice(c.Key);
                active.Add(c);
                adapters.Add(new BoneAdapter(c.Component, c.Owner, c.Key, c.Standard, choice != null ? choice.Order : c.Order));
            }
            Classify(active,adapters);
            int[][] identities = new int[adapters.Count][]; bool[] selected = new bool[adapters.Count];
            for (int i = 0; i < adapters.Count; i++)
            {
                List<int> ids = new List<int>();
                foreach (Transform t in adapters[i].Transforms) if (t != null) ids.Add(t.GetInstanceID());
                identities[i] = ids.ToArray(); selected[i] = Selected(active[i]);
            }
            int[] owners = Core.Ownership.Resolve(identities, selected);
            for (int i = 0; i < adapters.Count; i++)
            {
                if (owners[i] < 0) continue;
                if (owners[i] != i) { Aliases.Add(active[i].Component); continue; }
                Candidate c = active[i]; BoneAdapter adapter = adapters[i]; ChainChoice choice = Choice(c.Key);
                string group = choice != null ? c.Owner.GetInstanceID() + ":custom:" + choice.Group : c.Group;
                List<BoneAdapter> list;
                if (!groups.TryGetValue(group, out list)) { list = new List<BoneAdapter>(); groups.Add(group, list); closedGroups[group] = choice != null ? choice.Closed : c.DetectedClosed; }
                list.Add(adapter);
            }
            // Commit ownership only after every garment has been constructed.
            foreach (KeyValuePair<string, List<BoneAdapter>> group in groups)
                Garments.Add(new Garment(ChaControl, group.Value[0].Owner.name, group.Value, closedGroups[group.Key]));
            foreach (Garment garment in Garments)
                foreach (BoneAdapter bone in garment.Bones) Coordinator.Managed[bone.Component] = this;
            foreach (Behaviour alias in Aliases) Coordinator.Aliases[alias] = this;
        }
        void Classify(List<Candidate> active,List<BoneAdapter> adapters)
        {
            foreach(Candidate candidate in active){candidate.Automatic=false;candidate.DetectedClosed=false;candidate.DetectedLength=0;candidate.OwnedVertices=0;candidate.TotalVertices=0;candidate.Reason="";}
            Dictionary<string,List<int>> grouped=new Dictionary<string,List<int>>();
            for(int i=0;i<active.Count;i++)
            {
                List<int> indices;
                if(!grouped.TryGetValue(active[i].Group,out indices)){indices=new List<int>();grouped.Add(active[i].Group,indices);}
                indices.Add(i);
            }
            // The evidence frame follows the PELVIS, not the character object. Read in
            // character space, a skirt stops descending the moment the dancer bends
            // over, so a rescan mid-routine dropped the whole garment and protection
            // silently went away. The body scale is the spine's own bone length for
            // the same reason: the straight line from hips to head shortens in a bow.
            Vector3 pelvisOrigin=ChaControl.transform.position;float bodyScale=.55f;
            Quaternion pelvisFrame=ChaControl.transform.rotation;
            try
            {
                Animator animator=ChaControl.animBody;
                Transform hips=animator!=null?animator.GetBoneTransform(HumanBodyBones.Hips):null;
                Transform head=animator!=null?animator.GetBoneTransform(HumanBodyBones.Head):null;
                if(hips==null)
                    foreach(Transform transform in ChaControl.GetComponentsInChildren<Transform>(true))
                        if(string.Equals(transform.name,"cf_j_hips",StringComparison.OrdinalIgnoreCase)){hips=transform;break;}
                if(hips!=null)
                {
                    pelvisOrigin=hips.position;
                    Vector3 up=PelvisUpWorld(hips);
                    // Any axis square to that one will do: the tests below measure a
                    // height along it and angular gaps around it, and both are the
                    // same whichever way the ring is rotated. Pick whichever of the
                    // character's own axes is furthest from parallel with it.
                    Vector3 forward=Square(ChaControl.transform.forward,up);
                    if(forward.sqrMagnitude<1e-6f)forward=Square(ChaControl.transform.up,up);
                    if(forward.sqrMagnitude<1e-6f)forward=Square(ChaControl.transform.right,up);
                    if(up.sqrMagnitude>1e-6f && forward.sqrMagnitude>1e-6f)pelvisFrame=Quaternion.LookRotation(forward.normalized,up.normalized);
                }
                // Koikatsu's body Animator is not humanoid, so the head lookup comes
                // back null and this keeps the default. Left as it was on purpose:
                // every detection threshold below is tuned against that constant.
                if(hips!=null && head!=null)bodyScale=(head.position-hips.position).magnitude;
            }
            catch(Exception e){Plugin.Log.LogDebug("Could not read humanoid garment frame: "+e.Message);}
            bodyScale=Mathf.Max(.1f,bodyScale);
            Quaternion toPelvis=Quaternion.Inverse(pelvisFrame);
            foreach(KeyValuePair<string,List<int>> entry in grouped)
            {
                List<int> indices=entry.Value;ChainEvidence[] evidence=new ChainEvidence[indices.Count];
                // A garment that has already been recognised stays recognised while its
                // rig is unchanged. Re-deciding on every rebuild let one awkward frame
                // of the routine un-enroll a skirt that had been protected for minutes.
                GroupDecision remembered;
                if(decisions.TryGetValue(Signature(active,adapters,indices),out remembered))
                {
                    foreach(int index in indices)
                    {
                        Candidate candidate=active[index];int rank;
                        candidate.Automatic=true;candidate.DetectedClosed=remembered.Closed;candidate.DetectedLength=remembered.Length;
                        candidate.OwnedVertices=remembered.OwnedVertices;candidate.TotalVertices=remembered.TotalVertices;candidate.Reason="kept";
                        if(remembered.Ranks.TryGetValue(candidate.Key,out rank))adapters[index].Order=rank;
                    }
                    continue;
                }
                Dictionary<Transform,int> chainByBone=new Dictionary<Transform,int>();
                for(int local=0;local<indices.Count;local++)
                {
                    BoneAdapter adapter=adapters[indices[local]];
                    foreach(Transform transform in adapter.Transforms)if(transform!=null)chainByBone[transform]=local;
                    Vector3 root=adapter.Reference(0),anchor=adapter.Reference(Math.Min(1,adapter.Particles.Length-1)),tip=adapter.Reference(adapter.Particles.Length-1);
                    evidence[local]=new ChainEvidence{Root=Relative(root,pelvisOrigin,toPelvis,bodyScale),Anchor=Relative(anchor,pelvisOrigin,toPelvis,bodyScale),Tip=Relative(tip,pelvisOrigin,toPelvis,bodyScale),Particles=adapter.Particles.Length};
                }
                int total=0,owned=0;GameObject owner=active[indices[0]].Owner;List<DetectionSkin> detectionSkins=new List<DetectionSkin>();
                foreach(SkinnedMeshRenderer renderer in owner.GetComponentsInChildren<SkinnedMeshRenderer>(true))
                {
                    if(renderer.sharedMesh==null)continue;
                    Transform[] rig=renderer.bones;int[] chainByIndex=new int[rig.Length];bool relevant=false;
                    for(int b=0;b<rig.Length;b++){int chain;chainByIndex[b]=rig[b]!=null && chainByBone.TryGetValue(rig[b],out chain)?chain:-1;relevant|=chainByIndex[b]>=0;}
                    if(!relevant)continue;
                    BoneWeight[] weights=renderer.sharedMesh.boneWeights;DetectionSkin skin=new DetectionSkin{Total=weights.Length,ChainOwned=new int[indices.Count]};
                    for(int v=0;v<weights.Length;v++)
                    {
                        BoneWeight weight=weights[v];float sum=0,best=0;int bestChain=-1;
                        AddWeight(chainByIndex,weight.boneIndex0,weight.weight0,ref sum,ref best,ref bestChain);
                        AddWeight(chainByIndex,weight.boneIndex1,weight.weight1,ref sum,ref best,ref bestChain);
                        AddWeight(chainByIndex,weight.boneIndex2,weight.weight2,ref sum,ref best,ref bestChain);
                        AddWeight(chainByIndex,weight.boneIndex3,weight.weight3,ref sum,ref best,ref bestChain);
                        if(sum<.25f || bestChain<0)continue;
                        skin.Owned++;skin.ChainOwned[bestChain]++;
                    }
                    if(skin.Owned>0)detectionSkins.Add(skin);
                }
                int bestSelected=0,bestTotal=1;
                foreach(DetectionSkin skin in detectionSkins)
                    if(skin.Owned*(long)bestTotal>bestSelected*(long)skin.Total){bestSelected=skin.Owned;bestTotal=skin.Total;}
                foreach(DetectionSkin skin in detectionSkins)
                {
                    if(!SurfaceMapping.IncludeRenderer(skin.Owned,skin.Total,bestSelected,bestTotal))continue;
                    total+=skin.Total;owned+=skin.Owned;
                    for(int chainIndex=0;chainIndex<evidence.Length;chainIndex++)
                    {ChainEvidence chain=evidence[chainIndex];chain.OwnedVertices+=skin.ChainOwned[chainIndex];evidence[chainIndex]=chain;}
                }
                bool automatic=GarmentDetection.Automatic(evidence,owned,total);bool closed=GarmentDetection.Closed(evidence);float length=GarmentDetection.Length(evidence);
                string reason=automatic?"detected":GarmentDetection.Reject(evidence,owned,total);
                int[] order=GarmentDetection.Order(evidence);
                for(int rank=0;rank<order.Length;rank++)adapters[indices[order[rank]]].Order=rank;
                GroupDecision decision=automatic?new GroupDecision{Closed=closed,Length=length,OwnedVertices=owned,TotalVertices=total,Ranks=new Dictionary<string,int>()}:null;
                foreach(int index in indices)
                {
                    Candidate candidate=active[index];candidate.Automatic=automatic;candidate.DetectedClosed=closed;candidate.DetectedLength=length;candidate.OwnedVertices=owned;candidate.TotalVertices=total;candidate.Reason=reason;
                    if(decision!=null)decision.Ranks[candidate.Key]=adapters[index].Order;
                }
                if(decision!=null)decisions[Signature(active,adapters,indices)]=decision;
            }
        }
        // Identifies the rig, not the pose: the same chains with the same particle
        // counts are the same garment whatever the dancer is doing this frame.
        static string Signature(List<Candidate> active,List<BoneAdapter> adapters,List<int> indices)
        {
            List<string> parts=new List<string>();
            foreach(int index in indices)parts.Add(active[index].Key+"#"+adapters[index].Particles.Length);
            parts.Sort(StringComparer.Ordinal);
            return string.Join("|",parts.ToArray());
        }
        // Which way is up for the PELVIS, in the pelvis's own local axes, and so
        // the same answer whatever the dancer is doing. Taking the sign from the
        // character object instead reverses the moment she goes upside down, and
        // a skirt that is not descending is not a skirt: the whole garment
        // un-enrolls halfway through a routine.
        static Vector3 PelvisUpWorld(Transform hips)
        {
            Transform spineUp=null,waistDown=null;
            foreach(Transform t in hips.GetComponentsInChildren<Transform>(true))
            {
                if(t==hips)continue;
                string name=t.name;
                if(spineUp==null && (string.Equals(name,"cf_j_spine02",StringComparison.OrdinalIgnoreCase)
                    || string.Equals(name,"cf_j_spine03",StringComparison.OrdinalIgnoreCase)))
                    spineUp=t;
                else if(waistDown==null && string.Equals(name,"cf_j_waist02",StringComparison.OrdinalIgnoreCase))
                    waistDown=t;
                if(spineUp!=null && waistDown!=null)break;
            }
            if(spineUp!=null && waistDown!=null)
            {
                Vector3 v=spineUp.position-waistDown.position;
                if(v.sqrMagnitude>1e-4f)return v.normalized;
            }
            if(spineUp!=null)
            {
                Vector3 v=spineUp.position-hips.position;
                if(v.sqrMagnitude>1e-4f)return v.normalized;
            }
            if(waistDown!=null)
            {
                Vector3 v=hips.position-waistDown.position;
                if(v.sqrMagnitude>1e-4f)return v.normalized;
            }
            return hips.up;
        }
        static Vector3 Square(Vector3 axis,Vector3 up)
        {
            Vector3 flat=axis-up*Vector3.Dot(axis,up);
            return flat.sqrMagnitude<1e-4f?Vector3.zero:flat;
        }
        static V3 Relative(Vector3 world,Vector3 origin,Quaternion toPelvis,float scale)
        {
            Vector3 local=(toPelvis*(world-origin))/scale;
            return new V3(local.x,local.y,local.z);
        }
        static void AddWeight(int[] chainByIndex,int bone,float weight,ref float sum,ref float best,ref int bestChain)
        {
            if(bone<0 || bone>=chainByIndex.Length || chainByIndex[bone]<0 || weight<=0)return;
            sum+=weight;if(weight>best){best=weight;bestChain=chainByIndex[bone];}
        }
        internal void Release()
        {
            foreach (Garment garment in Garments)
            {
                foreach (BoneAdapter bone in garment.Bones) Coordinator.Managed.Remove(bone.Component);
            }
            foreach (Behaviour alias in Aliases) Coordinator.Aliases.Remove(alias);
            foreach (Garment garment in Garments) garment.Release();
            DropCloth();
            Garments.Clear(); Aliases.Clear();
        }
    }
}
