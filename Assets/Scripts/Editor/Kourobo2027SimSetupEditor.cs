#if UNITY_EDITOR
using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using ROS2;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;
using RobotSim.Sensors;
using RobotSim.UI;

namespace RobotSim.Editor
{
    public static class Kourobo2027SimSetupEditor
    {
        private const string FieldModelPath = "Assets/Models/Field2027/robocon2027_field.fbx";
        // The FBX is authored with X = ROS x and -Z = ROS y. After Unity's FBX import (X negated),
        // a +90 deg yaw maps it onto this project's Unity frame: unity = (-ros_y, ros_z, ros_x).
        private static readonly Quaternion FieldModelRotation = Quaternion.Euler(0f, 90f, 0f);
        // The FBX also contains static copies of the buckets and balls; the scene uses physics props instead.
        private const string FieldModelStaticPropsGroup = "GameObjects";
        private const string FieldModelFloorGroup = "Floor";
        private const string BucketObjPath = "Assets/Models/Field2027/bucket.obj";
        private const string BallObjPath = "Assets/Models/Field2027/ball.obj";
        private const string MapJsonPath = "config/kourobo2027_map.json";
        private const string ScenePath = "Assets/Scenes/Kourobo2027_SimScene.unity";
        private const string DemoScenePath = "Assets/Scenes/Kourobo2027_MaxScoreDemo.unity";
        // Both robots of a tag share one chassis color, kept clear of the red/blue team colors of the props.
        public static readonly Color Tag1Chassis = new Color(0.18f, 0.66f, 0.34f);
        public static readonly Color Tag2Chassis = new Color(0.93f, 0.74f, 0.12f);

        [Serializable]
        private class MapData
        {
            public PropsData props;
        }

        [Serializable]
        private class PropsData
        {
            public PropItem[] buckets;
            public PropItem[] balls;
        }

        [Serializable]
        private class PropItem
        {
            public string id;
            public string tag;
            public string side;
            public float[] ros;
            public float[] unity;
        }

        // URP Lit, with the keywords, render states and queue its material inspector would set.
        private static Material CreateMat(string name, Color color, float metallic = 0.2f, float smoothness = 0.4f)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit");
            if (shader == null)
                throw new InvalidOperationException("URP Lit shader not found: the project renders with URP (com.unity.render-pipelines.universal).");
            Material mat = new Material(shader) { name = name };
            mat.SetColor("_BaseColor", color);
            mat.SetFloat("_Metallic", metallic);
            mat.SetFloat("_Smoothness", smoothness);
            BaseShaderGUI.SetMaterialKeywords(mat, UnityEditor.Rendering.Universal.ShaderGUI.LitGUI.SetMaterialKeywords);
            return mat;
        }

        // Clear plastic: diffuse fades with alpha while reflections stay (blend One, OneMinusSrcAlpha),
        // as the Built-in Standard shader's Transparent mode rendered it. In URP that is Alpha with
        // Preserve Specular Lighting; URP's Premultiply mode expects colors already multiplied by alpha.
        private static Material CreateTransparentMat(string name, Color color, float smoothness = 0.85f)
        {
            Material mat = CreateMat(name, color, 0.05f, smoothness);
            mat.SetFloat("_Surface", (float)BaseShaderGUI.SurfaceType.Transparent);
            mat.SetFloat("_Blend", (float)BaseShaderGUI.BlendMode.Alpha);
            mat.SetFloat("_BlendModePreserveSpecular", 1f);
            BaseShaderGUI.SetMaterialKeywords(mat, UnityEditor.Rendering.Universal.ShaderGUI.LitGUI.SetMaterialKeywords);
            return mat;
        }

        private static void AssignMaterialRecursive(GameObject obj, Material mat)
        {
            foreach (var r in obj.GetComponentsInChildren<Renderer>(true))
            {
                r.sharedMaterial = mat;
            }
        }

        public static void BuildSceneBatch()
        {
            BuildScene();
        }

        public static void BuildDemoSceneBatch()
        {
            BuildMaxScoreDemoScene();
        }

        [MenuItem("RobotSim/Build Kourobo 2027 Scene")]
        public static void BuildScene()
        {
            BuildSceneCore(isMaxScoreDemo: false, targetScenePath: ScenePath);
        }

        [MenuItem("RobotSim/Build Kourobo 2027 Max-Score Demo Scene")]
        public static void BuildMaxScoreDemoScene()
        {
            BuildSceneCore(isMaxScoreDemo: true, targetScenePath: DemoScenePath);
        }

        private static void EnsureMeshReadable(string assetPath)
        {
            if (AssetImporter.GetAtPath(assetPath) is ModelImporter importer && !importer.isReadable)
            {
                importer.isReadable = true;
                importer.SaveAndReimport();
            }
        }

        private static void BuildSceneCore(bool isMaxScoreDemo, string targetScenePath)
        {
            AssetDatabase.Refresh(ImportAssetOptions.ForceSynchronousImport);
            EnsureMeshReadable(BucketObjPath);
            EnsureMeshReadable(BallObjPath);

            var bucketAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BucketObjPath);
            var ballAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BallObjPath);

            MapData mapData = File.Exists(MapJsonPath)
                ? JsonUtility.FromJson<MapData>(File.ReadAllText(MapJsonPath))
                : null;

            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // 1. Lighting
            GameObject envObj = new GameObject("Environment");
            GameObject lightObj = new GameObject("DirectionalLight");
            lightObj.transform.SetParent(envObj.transform, false);
            lightObj.transform.rotation = Quaternion.Euler(50f, -125f, 0f);
            Light light = lightObj.AddComponent<Light>();
            lightObj.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalLightData>();
            light.type = LightType.Directional;
            light.intensity = 1.0f;
            light.color = new Color(1.0f, 0.99f, 0.97f);
            light.shadows = LightShadows.Soft;
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.38f, 0.40f, 0.43f);

            // 2. Spectator Camera
            GameObject camObj = new GameObject("Spectator Camera");
            Camera specCam = camObj.AddComponent<Camera>();
            camObj.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>();
            specCam.backgroundColor = new Color(0.18f, 0.20f, 0.23f);
            specCam.clearFlags = CameraClearFlags.SolidColor;
            camObj.tag = "MainCamera";
            camObj.transform.position = new Vector3(5.8f, 5.4f, -5.8f);
            camObj.transform.LookAt(new Vector3(0f, 0.35f, 0f));

            // 3. ROS2 Manager (active in SimScene; omitted/optional in lightweight demo)
            if (!isMaxScoreDemo)
            {
                GameObject ros2Obj = new GameObject("ROS2Manager");
                ros2Obj.AddComponent<ROS2UnityComponent>();
            }

            // 4. Static Field (origin-centered, meters, ROS REP-103 aligned; zone markings come from the model)
            GameObject fieldRoot = new GameObject("Field2027");
            InstantiateFieldModel(fieldRoot.transform);

            // 5. Dynamic Props (12 Hollow Buckets + 24 Physics Balls)
            BuildProps(fieldRoot.transform, mapData, bucketAsset, ballAsset);

            // 6. Match Manager
            GameObject matchObj = new GameObject("MatchManager");
            var matchMgr = matchObj.AddComponent<Kourobo2027MatchManager>();

            // 7. Robots (Self + Tagmate + 2 Opponents), spawned at the start zone centers of the map config.
            // Team colors are point-symmetric: Tag1 left red / right blue, Tag2 left blue / right red.
            var ruleConfig = Kourobo2027RuleConfig.LoadDefault();
            BuildRobot(
                name: "Robot_Tag1_Left",
                displayName: "Self (Tag1-Red)",
                tag: TagTeam.Tag1,
                side: FieldSide.Left,
                spawnRos: ruleConfig.GetSpawnRos(TagTeam.Tag1, FieldSide.Left),
                chassisColor: Tag1Chassis,
                isSelf: true,
                enableAi: isMaxScoreDemo,
                attachSensors: !isMaxScoreDemo,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag1_Right",
                displayName: "Tagmate (Tag1-Blue)",
                tag: TagTeam.Tag1,
                side: FieldSide.Right,
                spawnRos: ruleConfig.GetSpawnRos(TagTeam.Tag1, FieldSide.Right),
                chassisColor: Tag1Chassis,
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag2_Left",
                displayName: "Enemy-L (Tag2-Blue)",
                tag: TagTeam.Tag2,
                side: FieldSide.Left,
                spawnRos: ruleConfig.GetSpawnRos(TagTeam.Tag2, FieldSide.Left),
                chassisColor: Tag2Chassis,
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag2_Right",
                displayName: "Enemy-R (Tag2-Red)",
                tag: TagTeam.Tag2,
                side: FieldSide.Right,
                spawnRos: ruleConfig.GetSpawnRos(TagTeam.Tag2, FieldSide.Right),
                chassisColor: Tag2Chassis,
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            // 8. Demo Director (only in Max-Score Demo Scene) & Broadcast uGUI HUD
            if (isMaxScoreDemo)
            {
                GameObject demoObj = new GameObject("DemoDirector");
                demoObj.AddComponent<Kourobo2027DemoDirector>();
            }

            GameObject uiObj = new GameObject("BroadcastUI");
            var broadcastUi = uiObj.AddComponent<KouroboBroadcastUI>();
            broadcastUi.IsDemoMode = isMaxScoreDemo;

            matchMgr.RefreshSceneParticipants();

            // Save Scene
            EditorSceneManager.SaveScene(scene, targetScenePath);
            AssetDatabase.Refresh();
            if (File.Exists(ScenePath) && File.Exists(DemoScenePath))
            {
                EditorBuildSettings.scenes = new[]
                {
                    new EditorBuildSettingsScene(ScenePath, true),
                    new EditorBuildSettingsScene(DemoScenePath, true)
                };
            }
            else
            {
                EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(targetScenePath, true) };
            }
            Debug.Log($"[Kourobo2027SimSetupEditor] Scene built and saved to {targetScenePath}");
        }

        /// <summary>
        /// Instantiates the field FBX under <paramref name="fieldRoot"/> aligned to the ROS map frame,
        /// hides its static bucket/ball copies, gives every field mesh a static MeshCollider and adds the solid floor.
        /// </summary>
        public static GameObject InstantiateFieldModel(Transform fieldRoot)
        {
            var fieldAsset = AssetDatabase.LoadAssetAtPath<GameObject>(FieldModelPath);
            if (fieldAsset == null)
                throw new InvalidOperationException($"Missing field asset at {FieldModelPath}");
            if (AssetImporter.GetAtPath(FieldModelPath) is ModelImporter importer && !importer.isReadable)
                throw new InvalidOperationException($"{FieldModelPath} must be imported with Read/Write enabled for the MID-360 scene.");

            GameObject fieldInstance = (GameObject)PrefabUtility.InstantiatePrefab(fieldAsset, fieldRoot.gameObject.scene);
            fieldInstance.name = "FieldStaticMesh";
            fieldInstance.transform.SetParent(fieldRoot, false);
            fieldInstance.transform.SetAsFirstSibling();
            fieldInstance.transform.localPosition = Vector3.zero;
            fieldInstance.transform.localRotation = FieldModelRotation;
            fieldInstance.transform.localScale = Vector3.one;

            Transform staticProps = fieldInstance.transform.Find(FieldModelStaticPropsGroup);
            if (staticProps == null)
                throw new InvalidOperationException($"{FieldModelPath} has no '{FieldModelStaticPropsGroup}' group");
            staticProps.gameObject.SetActive(false);
            Transform floorGroup = fieldInstance.transform.Find(FieldModelFloorGroup);
            if (floorGroup == null)
                throw new InvalidOperationException($"{FieldModelPath} has no '{FieldModelFloorGroup}' group");

            foreach (var mf in fieldInstance.GetComponentsInChildren<MeshFilter>(false))
            {
                if (mf.sharedMesh == null) continue;
                var mc = mf.gameObject.AddComponent<MeshCollider>();
                mc.sharedMesh = mf.sharedMesh;
                mc.convex = false;
            }
            ApplyFieldPhysicsMaterials(fieldInstance);
            ConfigureFloorContacts(fieldRoot, floorGroup);
            return fieldInstance;
        }

        /// <summary>Gives every collider of the field FBX the physics material of what it is made of.</summary>
        public static void ApplyFieldPhysicsMaterials(GameObject fieldInstance)
        {
            foreach (var mc in fieldInstance.GetComponentsInChildren<MeshCollider>(true))
                mc.sharedMaterial = Kourobo2027PhysicsMaterials.Get(
                    Kourobo2027PhysicsMaterials.FieldSurface(mc.transform, fieldInstance.transform));
        }

        private const string SolidFloorName = "FloorSolidCollider";
        private const float SolidFloorThicknessM = 0.20f;

        /// <summary>
        /// The FBX floor markings are 1-4 mm thick closed meshes. A prop pressed below their top face gets contacts
        /// from their downward bottom face too and creeps through the floor. The markings' colliders therefore take
        /// part in no contacts (raycasts still hit them, so LiDAR returns are unchanged), and an invisible 0.2 m box
        /// under the whole fence interior, its top on the floor surface (y = 0), carries robots and props.
        /// </summary>
        public static GameObject ConfigureFloorContacts(Transform fieldRoot, Transform floorGroup)
        {
            foreach (var mc in floorGroup.GetComponentsInChildren<MeshCollider>(true))
                mc.excludeLayers = ~0;
            return AddSolidFloorCollider(fieldRoot);
        }

        private static GameObject AddSolidFloorCollider(Transform fieldRoot)
        {
            Transform existing = fieldRoot.Find(SolidFloorName);
            GameObject floor = existing != null ? existing.gameObject : new GameObject(SolidFloorName);
            floor.transform.SetParent(fieldRoot, false);
            RosBounds2D fence = Kourobo2027RuleConfig.LoadDefault().FenceInnerBounds;
            floor.transform.localPosition = ROSCoordinateConverter.ROSToUnityPosition(
                fence.Center.x, fence.Center.y, -0.5f * SolidFloorThicknessM);
            floor.transform.localRotation = Quaternion.identity;
            floor.transform.localScale = Vector3.one;
            BoxCollider box = floor.GetComponent<BoxCollider>();
            if (box == null) box = floor.AddComponent<BoxCollider>();
            box.center = Vector3.zero;
            // Unity x = -ROS y, Unity z = ROS x
            box.size = new Vector3(fence.max_y - fence.min_y, SolidFloorThicknessM, fence.max_x - fence.min_x);
            box.sharedMaterial = Kourobo2027PhysicsMaterials.Get(Kourobo2027PhysicsMaterials.Surface.Floor);
            floor.isStatic = true;
            return floor;
        }

        private static void BuildProps(Transform fieldRoot, MapData mapData, GameObject bucketAsset, GameObject ballAsset)
        {
            if (mapData == null || mapData.props == null) return;
            GameObject propsRoot = new GameObject("Props");
            propsRoot.transform.SetParent(fieldRoot, false);

            if (bucketAsset != null && mapData.props.buckets != null)
            {
                // Clear polycarbonate PO-24A buckets: the team color is the colored paper disc inside the bottom (rulebook ver2, VI)
                Material bucketMat = CreateTransparentMat("Mat_BucketClear", new Color(0.90f, 0.92f, 0.95f, 0.32f), 0.88f);
                Material paperRed = CreateMat("Mat_PaperRed", new Color(0.92f, 0.14f, 0.14f), 0f, 0.12f);
                Material paperBlue = CreateMat("Mat_PaperBlue", new Color(0.14f, 0.34f, 0.94f), 0f, 0.12f);
                Material rimMat = CreateMat("Mat_BucketRim", new Color(0.84f, 0.86f, 0.90f), 0.65f, 0.75f);

                foreach (var b in mapData.props.buckets)
                {
                    GameObject bObj = (GameObject)PrefabUtility.InstantiatePrefab(bucketAsset);
                    bObj.name = b.id;
                    bObj.transform.SetParent(propsRoot.transform, false);
                    Vector3 spawnPos = new Vector3(b.unity[0], b.unity[1] + 0.002f, b.unity[2]);
                    bObj.transform.position = spawnPos;
                    bool redBucket = IsRedTeam(b.tag, b.side);
                    AssignMaterialRecursive(bObj, bucketMat);
                    AddTeamDisc(bObj, redBucket ? paperRed : paperBlue);

                    // Subtle metallic handle lugs on rim sides for realistic PO-24A silhouette
                    for (int s = -1; s <= 1; s += 2)
                    {
                        GameObject lug = GameObject.CreatePrimitive(PrimitiveType.Cube);
                        lug.name = s < 0 ? "HandleLugL" : "HandleLugR";
                        lug.transform.SetParent(bObj.transform, false);
                        lug.transform.localPosition = new Vector3(s * 0.140f, 0.235f, 0f);
                        lug.transform.localScale = new Vector3(0.014f, 0.022f, 0.026f);
                        // 1 cm outside the rim wall: too small for a collider of its own.
                        UnityEngine.Object.DestroyImmediate(lug.GetComponent<BoxCollider>());
                        lug.GetComponent<Renderer>().sharedMaterial = rimMat;
                    }

                    BuildHollowBucketColliders(bObj);

                    var rbBucket = bObj.AddComponent<Rigidbody>();
                    rbBucket.mass = 0.978f;
                    rbBucket.linearDamping = 0.65f;
                    rbBucket.angularDamping = 1.60f;
                    rbBucket.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

                    var propState = bObj.AddComponent<KouroboPropState>();
                    propState.ConfigureOrigin(PropKind.Bucket,
                        b.tag == "tag1" ? TagTeam.Tag1 : TagTeam.Tag2,
                        b.side == "left" ? FieldSide.Left : FieldSide.Right,
                        spawnPos, Quaternion.identity);
                }
            }

            if (ballAsset != null && mapData.props.balls != null)
            {
                Material ballMatRed = CreateMat("Mat_BallRed", new Color(0.92f, 0.18f, 0.18f), 0.1f, 0.65f);
                Material ballMatBlue = CreateMat("Mat_BallBlue", new Color(0.16f, 0.38f, 0.94f), 0.1f, 0.65f);
                PhysicsMaterial ballPhys = Kourobo2027PhysicsMaterials.Get(Kourobo2027PhysicsMaterials.Surface.Ball);

                foreach (var bl in mapData.props.balls)
                {
                    GameObject blObj = (GameObject)PrefabUtility.InstantiatePrefab(ballAsset);
                    blObj.name = bl.id;
                    blObj.transform.SetParent(propsRoot.transform, false);
                    Vector3 spawnPos = new Vector3(bl.unity[0], bl.unity[1] + 0.002f, bl.unity[2]);
                    blObj.transform.position = spawnPos;
                    AssignMaterialRecursive(blObj, IsRedTeam(bl.tag, bl.side) ? ballMatRed : ballMatBlue);

                    var sc = blObj.AddComponent<SphereCollider>();
                    sc.radius = 0.10f;
                    sc.sharedMaterial = ballPhys;

                    var rbBall = blObj.AddComponent<Rigidbody>();
                    rbBall.mass = 0.20f;
                    rbBall.linearDamping = 0.55f;
                    rbBall.angularDamping = 2.40f;
                    rbBall.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

                    var propState = blObj.AddComponent<KouroboPropState>();
                    propState.ConfigureOrigin(PropKind.Ball,
                        bl.tag == "tag1" ? TagTeam.Tag1 : TagTeam.Tag2,
                        bl.side == "left" ? FieldSide.Left : FieldSide.Right,
                        spawnPos, Quaternion.identity);
                }
            }
        }

        private static bool IsRedTeam(string tag, string side)
        {
            return Kourobo2027RuleConfig.GetTeamColor(
                tag == "tag1" ? TagTeam.Tag1 : TagTeam.Tag2,
                side == "left" ? FieldSide.Left : FieldSide.Right) == TeamColor.Red;
        }

        /// <summary>
        /// Team color paper disc cut to fit the bottom and laid inside the bucket (rulebook ver2, VI). The bucket mesh's
        /// inner bottom is at y = 0.003 m with a 0.105 m radius; the disc is 1 mm thick. It has no collider.
        /// </summary>
        public static GameObject AddTeamDisc(GameObject bucketObj, Material paper)
        {
            GameObject disc = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            disc.name = "TeamDisc";
            disc.transform.SetParent(bucketObj.transform, false);
            disc.transform.localPosition = new Vector3(0f, 0.004f, 0f);
            disc.transform.localScale = new Vector3(0.206f, 0.0005f, 0.206f);
            UnityEngine.Object.DestroyImmediate(disc.GetComponent<CapsuleCollider>());
            var r = disc.GetComponent<Renderer>();
            r.sharedMaterial = paper;
            r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            return disc;
        }

        // bucket.obj: a 3 mm wall from r = 0.108 m at the floor to r = 0.137 m at the 0.255 m rim, so the bucket is a cone.
        private const int BucketWallSegments = 12;
        private const float BucketOuterBottomRadiusM = 0.108f;
        private const float BucketOuterRimRadiusM = 0.137f;
        private const float BucketWallThicknessM = 0.006f;
        // Balls rest on the paper disc, whose top is 4.5 mm above the bucket's underside.
        private const float BucketFloorTopM = 0.0045f;

        /// <summary>
        /// Hollow compound collider that follows bucket.obj: 12 flat wall boxes tilted to the cone, their outer faces on
        /// the outer surface, from the floor to the rim, and a square plate inside the bottom ring that carries the balls.
        /// Facet corners stand at most ~4 mm off the round surface.
        /// </summary>
        private static void BuildHollowBucketColliders(GameObject bucketObj)
        {
            GameObject colRoot = new GameObject("HollowColliders");
            colRoot.transform.SetParent(bucketObj.transform, false);

            PhysicsMaterial bucketPhys = Kourobo2027PhysicsMaterials.Get(Kourobo2027PhysicsMaterials.Surface.Bucket);

            const float height = KouroboPropState.BucketHeightM;
            const float thickness = BucketWallThicknessM;
            float tilt = Mathf.Atan((BucketOuterRimRadiusM - BucketOuterBottomRadiusM) / height);
            float midRadius = 0.5f * (BucketOuterBottomRadiusM + BucketOuterRimRadiusM);
            // The box center is half a thickness inside the outer surface's mid-height point, along the wall normal.
            float centerRadius = midRadius - 0.5f * thickness * Mathf.Cos(tilt);
            float centerY = 0.5f * height + 0.5f * thickness * Mathf.Sin(tilt);
            // Each flat spans the polygon side at mid height, plus 2 mm so that neighbours overlap below it.
            float width = 2f * midRadius * Mathf.Tan(Mathf.PI / BucketWallSegments) + 0.002f;
            var wallSize = new Vector3(width, height / Mathf.Cos(tilt), thickness);
            for (int i = 0; i < BucketWallSegments; i++)
            {
                float angleDeg = i * (360f / BucketWallSegments);
                float angleRad = angleDeg * Mathf.Deg2Rad;
                GameObject wall = new GameObject($"Wall_{i:00}");
                wall.transform.SetParent(colRoot.transform, false);
                wall.transform.localPosition = new Vector3(Mathf.Sin(angleRad) * centerRadius, centerY, Mathf.Cos(angleRad) * centerRadius);
                wall.transform.localRotation = Quaternion.Euler(tilt * Mathf.Rad2Deg, angleDeg, 0f);
                var bc = wall.AddComponent<BoxCollider>();
                bc.size = wallSize;
                bc.sharedMaterial = bucketPhys;
            }

            // Square bottom plate whose corners stay inside the walls' inner ring at the floor (r = 0.102 m).
            float innerFloorRadius = BucketOuterBottomRadiusM - thickness / Mathf.Cos(tilt);
            float plateSide = Mathf.Sqrt(2f) * innerFloorRadius - 0.002f;
            var bottom = colRoot.AddComponent<BoxCollider>();
            bottom.center = new Vector3(0f, 0.5f * BucketFloorTopM, 0f);
            bottom.size = new Vector3(plateSide, BucketFloorTopM, plateSide);
            bottom.sharedMaterial = bucketPhys;
        }

        private static GameObject BuildRobot(string name, string displayName, TagTeam tag, FieldSide side,
            Vector4 spawnRos, Color chassisColor, bool isSelf, bool enableAi, bool attachSensors, bool demoAllSummit)
        {
            GameObject robotObj = new GameObject(name);
            robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(spawnRos.x, spawnRos.y, 0.02f);
            robotObj.transform.rotation = Quaternion.Euler(0f, -spawnRos.w * Mathf.Rad2Deg, 0f);

            Rigidbody rb = robotObj.AddComponent<Rigidbody>();
            rb.mass = 20.0f;
            rb.linearDamping = 0.5f;
            rb.angularDamping = 1.0f;
            rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;

            ConfigureRobotBodyColliders(robotObj);

            // Chassis visual (within 700mm cube start footprint)
            GameObject chassis = GameObject.CreatePrimitive(PrimitiveType.Cube);
            chassis.name = "base_link";
            chassis.transform.SetParent(robotObj.transform, false);
            chassis.transform.localPosition = new Vector3(0f, 0.19f, 0f);
            chassis.transform.localScale = new Vector3(0.62f, 0.34f, 0.62f);
            UnityEngine.Object.DestroyImmediate(chassis.GetComponent<BoxCollider>());
            chassis.GetComponent<Renderer>().sharedMaterial = CreateMat($"Mat_{name}_Chassis", chassisColor, 0.35f, 0.5f);

            // Front direction indicator
            GameObject frontMarker = GameObject.CreatePrimitive(PrimitiveType.Cube);
            frontMarker.name = "FrontIndicator";
            frontMarker.transform.SetParent(robotObj.transform, false);
            frontMarker.transform.localPosition = new Vector3(0f, 0.37f, 0.23f);
            frontMarker.transform.localScale = new Vector3(0.28f, 0.03f, 0.10f);
            UnityEngine.Object.DestroyImmediate(frontMarker.GetComponent<BoxCollider>());
            frontMarker.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Front", new Color(0.95f, 0.55f, 0.10f), 0.2f, 0.5f);

            // Vertical mast (fits within 700mm start height)
            GameObject mast = GameObject.CreatePrimitive(PrimitiveType.Cube);
            mast.name = "LiftMast";
            mast.transform.SetParent(robotObj.transform, false);
            mast.transform.localPosition = new Vector3(0f, 0.35f, -0.05f);
            mast.transform.localScale = new Vector3(0.10f, 0.66f, 0.10f);
            mast.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Mast", new Color(0.32f, 0.34f, 0.38f), 0.6f, 0.6f);

            // Telescoping inner elevator mast (extends smoothly up to 1.7m when lifting to Summit)
            GameObject teleMast = GameObject.CreatePrimitive(PrimitiveType.Cube);
            teleMast.name = "TelescopingMast";
            teleMast.transform.SetParent(robotObj.transform, false);
            teleMast.transform.localPosition = new Vector3(0f, 0.42f, 0.01f);
            teleMast.transform.localScale = new Vector3(0.065f, 0.44f, 0.065f);
            teleMast.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_TeleMast", new Color(0.70f, 0.74f, 0.80f), 0.75f, 0.75f);

            // Status LED beacon (Rule IV-2-8)
            GameObject ledObj = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            ledObj.name = "DriveStatusLED";
            ledObj.transform.SetParent(robotObj.transform, false);
            ledObj.transform.localPosition = new Vector3(0f, 0.68f, -0.05f);
            ledObj.transform.localScale = new Vector3(0.06f, 0.06f, 0.06f);
            Renderer ledRenderer = ledObj.GetComponent<Renderer>();
            ledRenderer.sharedMaterial = CreateMat($"Mat_{name}_LED", new Color(0.1f, 0.95f, 0.25f), 0f, 0.8f);

            // Lift Carriage + Telescoping Arm Slide + Grip Points
            GameObject carriage = new GameObject("LiftCarriage");
            carriage.transform.SetParent(robotObj.transform, false);
            carriage.transform.localPosition = new Vector3(0f, 0.05f, 0.08f);

            GameObject slide = GameObject.CreatePrimitive(PrimitiveType.Cube);
            slide.name = "ArmSlide";
            slide.transform.SetParent(carriage.transform, false);
            slide.transform.localPosition = new Vector3(0f, 0.08f, 0f);
            slide.transform.localScale = new Vector3(0.16f, 0.04f, 0.36f);
            var armCol = slide.GetComponent<BoxCollider>();
            armCol.isTrigger = false;
            slide.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Arm", new Color(0.75f, 0.78f, 0.82f), 0.5f, 0.6f);

            GameObject bucketMount = new GameObject("BucketGripPoint");
            bucketMount.transform.SetParent(slide.transform, false);
            bucketMount.transform.localPosition = new Vector3(0f, -0.02f, 0.75f); // relative to scaled cube? No, use unscaled parent!
            // Re-parent GripPoints to an unscaled holder on slide to avoid scale distortion
            UnityEngine.Object.DestroyImmediate(bucketMount);

            GameObject armHolder = new GameObject("ArmHolder");
            armHolder.transform.SetParent(carriage.transform, false);
            armHolder.transform.localPosition = Vector3.zero;
            slide.transform.SetParent(armHolder.transform, false);

            GameObject bGrip = new GameObject("BucketGripPoint");
            bGrip.transform.SetParent(armHolder.transform, false);
            bGrip.transform.localPosition = new Vector3(0f, 0.02f, 0.42f);

            GameObject ballGrip = new GameObject("BallGripPoint");
            ballGrip.transform.SetParent(armHolder.transform, false);
            ballGrip.transform.localPosition = new Vector3(0f, 0.26f, 0.38f);

            // Animated Left/Right Bucket Clamp Jaws (visual gripper around BucketGripPoint)
            Material jawMat = CreateMat("Mat_ClampJaw", new Color(0.95f, 0.62f, 0.12f), 0.45f, 0.6f);
            GameObject leftJaw = GameObject.CreatePrimitive(PrimitiveType.Cube);
            leftJaw.name = "LeftClampJaw";
            leftJaw.transform.SetParent(armHolder.transform, false);
            leftJaw.transform.localPosition = new Vector3(-0.165f, 0.12f, 0.40f);
            leftJaw.transform.localScale = new Vector3(0.024f, 0.06f, 0.22f);
            UnityEngine.Object.DestroyImmediate(leftJaw.GetComponent<BoxCollider>());
            leftJaw.GetComponent<Renderer>().sharedMaterial = jawMat;

            GameObject rightJaw = GameObject.CreatePrimitive(PrimitiveType.Cube);
            rightJaw.name = "RightClampJaw";
            rightJaw.transform.SetParent(armHolder.transform, false);
            rightJaw.transform.localPosition = new Vector3(0.165f, 0.12f, 0.40f);
            rightJaw.transform.localScale = new Vector3(0.024f, 0.06f, 0.22f);
            UnityEngine.Object.DestroyImmediate(rightJaw.GetComponent<BoxCollider>());
            rightJaw.GetComponent<Renderer>().sharedMaterial = jawMat;

            var identity = robotObj.AddComponent<KouroboRobotIdentity>();
            identity.tagTeam = tag;
            identity.fieldSide = side;
            identity.isSelfRobot = isSelf;
            identity.displayName = displayName;
            identity.SetLedRenderer(ledRenderer);

            var drive = robotObj.AddComponent<KinematicOmniDrive>();
            drive.EnableManualInput = isSelf && !enableAi;
            drive.EnableRosControl = isSelf && !enableAi;
            drive.PublishAsPrimarySharedState = isSelf;
            drive.RosNamespace = isSelf ? string.Empty : name.ToLowerInvariant();

            var mech = robotObj.AddComponent<RobotMechanismController>();
            mech.ConfigureLinks(carriage.transform, armHolder.transform, bGrip.transform, ballGrip.transform);
            mech.ConfigureClampJaws(leftJaw.transform, rightJaw.transform, teleMast.transform);
            mech.EnableManualInput = isSelf && !enableAi;
            mech.EnableRosControl = isSelf && !enableAi;
            mech.RosNamespace = isSelf ? string.Empty : name.ToLowerInvariant();

            if (isSelf)
            {
                robotObj.AddComponent<Kourobo2027Dashboard>();
            }

            if (!isSelf || enableAi)
            {
                var ai = robotObj.AddComponent<KouroboMatchRobotAI>();
                ai.AiEnabled = enableAi;
                ai.Difficulty = AIDifficulty.Standard;
                ai.UseExchangeStrategy = true;
                ai.DemoAllSummitMode = demoAllSummit;
            }

            if (attachSensors)
            {
                // Livox Mid-360 (upright horizontal at ROS (0.18, 0.0, 0.52), matching TF)
                GameObject lidarObj = new GameObject("LivoxMid360S");
                lidarObj.transform.SetParent(robotObj.transform, false);
                lidarObj.transform.localPosition = new Vector3(0f, 0.52f, 0.18f);
                lidarObj.transform.localRotation = Quaternion.identity;
                var mid360 = lidarObj.AddComponent<LivoxMid360Sim>();
                var so = new SerializedObject(mid360);
                so.FindProperty("baseFrame").objectReferenceValue = robotObj.transform;
                so.FindProperty("sensorPositionRos").vector3Value = new Vector3(0.18f, 0f, 0.52f);
                so.FindProperty("useTransformMountPose").boolValue = true;
                so.ApplyModifiedPropertiesWithoutUndo();

                GameObject lidarVisual = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                lidarVisual.name = "Mid360Visual";
                lidarVisual.transform.SetParent(lidarObj.transform, false);
                // Place housing below the optical origin (y=0) so Mid-360 rays (-7..+52 deg) are never self-occluded
                lidarVisual.transform.localPosition = new Vector3(0f, -0.055f, 0f);
                lidarVisual.transform.localScale = new Vector3(0.058f, 0.020f, 0.058f);
                // A capsule this flat becomes a sphere taller than the housing; a box keeps its 40 mm height.
                UnityEngine.Object.DestroyImmediate(lidarVisual.GetComponent<CapsuleCollider>());
                lidarVisual.AddComponent<BoxCollider>();
                lidarVisual.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Mid360", new Color(0.15f, 0.15f, 0.17f), 0.5f, 0.7f);

                // RealSense D435i
                GameObject rsObj = new GameObject("RealSenseD435i");
                rsObj.transform.SetParent(robotObj.transform, false);
                rsObj.transform.localPosition = new Vector3(0f, 0.40f, 0.31f);
                rsObj.transform.localRotation = Quaternion.Euler(10f, 0f, 0f);
                Camera rsCam = rsObj.AddComponent<Camera>();
                rsObj.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>();
                rsCam.enabled = false;
                rsCam.fieldOfView = 58.0f;
                rsCam.nearClipPlane = 0.1f;
                rsCam.farClipPlane = 15.0f;
                rsObj.AddComponent<RealSenseDepthSim>();

                robotObj.AddComponent<ROSTfPublisher>();
            }

            AssignRobotPhysicsMaterials(robotObj);
            return robotObj;
        }

        private const string WheelContactName = "OmniWheelContact";
        // The chassis box spans 0.01-0.43 m above the robot origin; its bottom 40 mm are the wheels.
        private const float RobotBodyBottomM = 0.01f;
        private const float RobotBodyTopM = 0.43f;
        private const float RobotBodyWidthM = 0.64f;
        private const float WheelContactHeightM = 0.04f;
        private const float WheelContactInsetM = 0.005f;

        /// <summary>
        /// Collision shapes of the robot body. The root box covers the chassis and the front indicator; the parts that
        /// stick out of it keep their primitive's own collider (mast, telescoping mast, LED, arm slide, MID-360). The clamp
        /// jaws have none: grabbing is kinematic, and the AI moves with the open jaws around buckets it just put down.
        /// Below the box, OmniWheelContact stands for the wheels: the bottom 40 mm, 5 mm inside the box on every side so
        /// that only the floor touches it. It alone gets the drive's rolling friction; the box gets the frame's friction.
        /// Together they fill the 0.64 x 0.42 x 0.64 m of the former single box.
        /// </summary>
        public static void ConfigureRobotBodyColliders(GameObject robotObj)
        {
            BoxCollider body = robotObj.GetComponent<BoxCollider>();
            if (body == null) body = robotObj.AddComponent<BoxCollider>();
            float bodyBottom = RobotBodyBottomM + WheelContactHeightM;
            body.size = new Vector3(RobotBodyWidthM, RobotBodyTopM - bodyBottom, RobotBodyWidthM);
            body.center = new Vector3(0f, 0.5f * (RobotBodyTopM + bodyBottom), 0f);

            Transform existing = robotObj.transform.Find(WheelContactName);
            GameObject wheels = existing != null ? existing.gameObject : new GameObject(WheelContactName);
            wheels.transform.SetParent(robotObj.transform, false);
            wheels.transform.SetAsFirstSibling();
            wheels.transform.localPosition = Vector3.zero;
            wheels.transform.localRotation = Quaternion.identity;
            wheels.transform.localScale = Vector3.one;
            BoxCollider wheelCol = wheels.GetComponent<BoxCollider>();
            if (wheelCol == null) wheelCol = wheels.AddComponent<BoxCollider>();
            float wheelWidth = RobotBodyWidthM - 2f * WheelContactInsetM;
            wheelCol.size = new Vector3(wheelWidth, WheelContactHeightM, wheelWidth);
            wheelCol.center = new Vector3(0f, RobotBodyBottomM + 0.5f * WheelContactHeightM, 0f);
            // KinematicOmniDrive gives a material-less collider its rolling friction at Awake.
            wheelCol.sharedMaterial = null;
        }

        /// <summary>Gives every robot collider but the wheel contact the robot frame's physics material.</summary>
        public static void AssignRobotPhysicsMaterials(GameObject robotObj)
        {
            PhysicsMaterial frame = Kourobo2027PhysicsMaterials.Get(Kourobo2027PhysicsMaterials.Surface.Robot);
            foreach (var col in robotObj.GetComponentsInChildren<Collider>(true))
            {
                if (col.transform.parent == robotObj.transform && col.name == WheelContactName) continue;
                col.sharedMaterial = frame;
            }
        }
    }
}
#endif
