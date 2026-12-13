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
        private const string FieldObjPath = "Assets/Models/Field2027/field_static.obj";
        private const string BucketObjPath = "Assets/Models/Field2027/bucket.obj";
        private const string BallObjPath = "Assets/Models/Field2027/ball.obj";
        private const string MapJsonPath = "config/kourobo2027_map.json";
        private const string ScenePath = "Assets/Scenes/Kourobo2027_SimScene.unity";
        private const string DemoScenePath = "Assets/Scenes/Kourobo2027_MaxScoreDemo.unity";

        [Serializable]
        private class MapData
        {
            public ZonesData zones;
            public PropsData props;
        }

        [Serializable]
        private class ZonesData
        {
            public ZoneItem[] no_entry_zones;
            public ZoneItem[] exchange_zones;
            public StartZoneItem[] start_zones;
            public ZoneItem[] trailhead_zones;
            public ZoneItem[] object_storage_zones;
        }

        [Serializable]
        private class ZoneItem
        {
            public string id;
            public string tag;
            public string side;
            public BoundsRos bounds_ros;
        }

        [Serializable]
        private class StartZoneItem
        {
            public string id;
            public string tag;
            public string side;
            public BoundsRos bounds_ros;
            public float[] spawn_ros;
        }

        [Serializable]
        private class BoundsRos
        {
            public float min_x;
            public float max_x;
            public float min_y;
            public float max_y;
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

        private static Material CreateMat(string name, Color color, float metallic = 0.2f, float smoothness = 0.4f)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit");
            if (shader == null) shader = Shader.Find("Standard");
            if (shader == null) shader = Shader.Find("Mobile/Diffuse");
            Material mat = new Material(shader) { name = name, color = color };
            if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", color);
            if (mat.HasProperty("_Metallic")) mat.SetFloat("_Metallic", metallic);
            if (mat.HasProperty("_Smoothness")) mat.SetFloat("_Smoothness", smoothness);
            if (mat.HasProperty("_Glossiness")) mat.SetFloat("_Glossiness", smoothness);
            return mat;
        }

        private static Material CreateTransparentMat(string name, Color color, float smoothness = 0.85f)
        {
            Material mat = CreateMat(name, color, 0.05f, smoothness);
            if (mat.shader != null && mat.shader.name.Contains("Universal Render Pipeline"))
            {
                if (mat.HasProperty("_Surface")) mat.SetFloat("_Surface", 1f);
                if (mat.HasProperty("_Blend")) mat.SetFloat("_Blend", 0f);
                if (mat.HasProperty("_ZWrite")) mat.SetFloat("_ZWrite", 0f);
                mat.SetOverrideTag("RenderType", "Transparent");
                mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
                mat.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
            }
            else
            {
                // Built-in Standard Shader Transparent mode
                if (mat.HasProperty("_Mode")) mat.SetFloat("_Mode", 3f);
                mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
                mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
                mat.SetInt("_ZWrite", 0);
                mat.DisableKeyword("_ALPHATEST_ON");
                mat.EnableKeyword("_ALPHABLEND_ON");
                mat.DisableKeyword("_ALPHAPREMULTIPLY_ON");
                mat.SetOverrideTag("RenderType", "Transparent");
                mat.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
            }
            return mat;
        }

        private static void AssignMaterialRecursive(GameObject obj, Material mat)
        {
            foreach (var r in obj.GetComponentsInChildren<Renderer>(true))
            {
                r.sharedMaterial = mat;
            }
        }

        private static void CreateZoneOverlay(Transform parent, string name, BoundsRos b, Color color, float yHeight = 0.002f)
        {
            if (b == null) return;
            float cxRos = 0.5f * (b.min_x + b.max_x);
            float cyRos = 0.5f * (b.min_y + b.max_y);
            float sxRos = Mathf.Abs(b.max_x - b.min_x);
            float syRos = Mathf.Abs(b.max_y - b.min_y);

            Vector3 centerUnity = ROSCoordinateConverter.ROSToUnityPosition(cxRos, cyRos, yHeight);
            Vector3 scaleUnity = new Vector3(syRos, 0.002f, sxRos);

            GameObject go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.position = centerUnity;
            go.transform.localScale = scaleUnity;
            UnityEngine.Object.DestroyImmediate(go.GetComponent<BoxCollider>());
            go.GetComponent<Renderer>().sharedMaterial = CreateMat($"Mat_{name}", color, 0f, 0.2f);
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
            EnsureMeshReadable(FieldObjPath);
            EnsureMeshReadable(BucketObjPath);
            EnsureMeshReadable(BallObjPath);

            var fieldAsset = AssetDatabase.LoadAssetAtPath<GameObject>(FieldObjPath);
            var bucketAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BucketObjPath);
            var ballAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BallObjPath);

            if (fieldAsset == null)
                throw new InvalidOperationException($"Missing field asset at {FieldObjPath}");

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
            light.type = LightType.Directional;
            light.intensity = 1.0f;
            light.color = new Color(1.0f, 0.99f, 0.97f);
            light.shadows = LightShadows.Soft;
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.38f, 0.40f, 0.43f);

            // 2. Spectator Camera
            GameObject camObj = new GameObject("Spectator Camera");
            Camera specCam = camObj.AddComponent<Camera>();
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

            // 4. Static Field (origin-centered, meters, ROS REP-103 aligned)
            GameObject fieldRoot = new GameObject("Field2027");
            GameObject fieldInstance = (GameObject)PrefabUtility.InstantiatePrefab(fieldAsset);
            fieldInstance.name = "FieldStaticMesh";
            fieldInstance.transform.SetParent(fieldRoot.transform, false);

            Material fieldMat = CreateMat("Mat_FieldStatic", new Color(0.75f, 0.76f, 0.78f), 0.1f, 0.3f);
            AssignMaterialRecursive(fieldInstance, fieldMat);
            foreach (var mf in fieldInstance.GetComponentsInChildren<MeshFilter>(true))
            {
                if (mf.sharedMesh != null)
                {
                    var mc = mf.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = mf.sharedMesh;
                    mc.convex = false;
                }
            }

            // 5. Zone Visual Overlays
            BuildZoneOverlays(fieldRoot.transform, mapData);

            // 6. Dynamic Props (12 Hollow Buckets + 24 Physics Balls)
            BuildProps(fieldRoot.transform, mapData, bucketAsset, ballAsset);

            // 7. Match Manager
            GameObject matchObj = new GameObject("MatchManager");
            var matchMgr = matchObj.AddComponent<Kourobo2027MatchManager>();

            // 8. Robots (Self + Tagmate + 2 Opponents)
            BuildRobot(
                name: "Robot_Tag1_Left",
                displayName: "Self (Tag1-Red)",
                tag: TagTeam.Tag1,
                side: FieldSide.Left,
                spawnRos: new Vector4(-2.75f, -2.80f, 0f, 1.5708f),
                chassisColor: new Color(0.72f, 0.22f, 0.22f),
                isSelf: true,
                enableAi: isMaxScoreDemo,
                attachSensors: !isMaxScoreDemo,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag1_Right",
                displayName: "Tagmate (Tag1-Blue)",
                tag: TagTeam.Tag1,
                side: FieldSide.Right,
                spawnRos: new Vector4(2.75f, -2.80f, 0f, 1.5708f),
                chassisColor: new Color(0.20f, 0.35f, 0.75f),
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag2_Left",
                displayName: "Enemy-L (Tag2-Red)",
                tag: TagTeam.Tag2,
                side: FieldSide.Left,
                spawnRos: new Vector4(-2.75f, 2.80f, 0f, -1.5708f),
                chassisColor: new Color(0.58f, 0.25f, 0.38f),
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            BuildRobot(
                name: "Robot_Tag2_Right",
                displayName: "Enemy-R (Tag2-Blue)",
                tag: TagTeam.Tag2,
                side: FieldSide.Right,
                spawnRos: new Vector4(2.75f, 2.80f, 0f, -1.5708f),
                chassisColor: new Color(0.22f, 0.45f, 0.62f),
                isSelf: false,
                enableAi: true,
                attachSensors: false,
                demoAllSummit: isMaxScoreDemo);

            // 9. Demo Director (only in Max-Score Demo Scene) & Broadcast uGUI HUD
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

        private static void BuildZoneOverlays(Transform fieldRoot, MapData mapData)
        {
            if (mapData == null || mapData.zones == null) return;
            GameObject zonesRoot = new GameObject("Zones");
            zonesRoot.transform.SetParent(fieldRoot, false);

            if (mapData.zones.trailhead_zones != null)
            {
                foreach (var z in mapData.zones.trailhead_zones)
                    CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, new Color(0.45f, 0.72f, 0.68f), 0.001f);
            }
            if (mapData.zones.object_storage_zones != null)
            {
                foreach (var z in mapData.zones.object_storage_zones)
                {
                    Color col = z.side == "left" ? new Color(0.45f, 0.25f, 0.28f) : new Color(0.25f, 0.30f, 0.50f);
                    CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, col, 0.001f);
                }
            }
            if (mapData.zones.no_entry_zones != null)
            {
                foreach (var z in mapData.zones.no_entry_zones)
                    CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, new Color(0.95f, 0.85f, 0.15f), 0.002f);
            }
            if (mapData.zones.exchange_zones != null)
            {
                foreach (var z in mapData.zones.exchange_zones)
                    CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, new Color(0.22f, 0.82f, 0.35f), 0.002f);
            }
            if (mapData.zones.start_zones != null)
            {
                foreach (var z in mapData.zones.start_zones)
                {
                    Color col = z.side == "left" ? new Color(0.85f, 0.22f, 0.22f) : new Color(0.18f, 0.38f, 0.88f);
                    CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, col, 0.002f);
                }
            }

            // Center tagmate boundary tape visual (x = 0)
            CreateZoneOverlay(zonesRoot.transform, "tagmate_boundary_line",
                new BoundsRos { min_x = -0.02f, max_x = 0.02f, min_y = -3.30f, max_y = 3.30f },
                new Color(0.92f, 0.92f, 0.92f), 0.0015f);
        }

        private static void BuildProps(Transform fieldRoot, MapData mapData, GameObject bucketAsset, GameObject ballAsset)
        {
            if (mapData == null || mapData.props == null) return;
            GameObject propsRoot = new GameObject("Props");
            propsRoot.transform.SetParent(fieldRoot, false);

            if (bucketAsset != null && mapData.props.buckets != null)
            {
                // Semi-transparent polycarbonate buckets so 2 balls nested inside are clearly visible
                Material bucketMatRed = CreateTransparentMat("Mat_BucketRedClear", new Color(0.96f, 0.72f, 0.72f, 0.36f), 0.88f);
                Material bucketMatBlue = CreateTransparentMat("Mat_BucketBlueClear", new Color(0.72f, 0.80f, 0.98f, 0.36f), 0.88f);
                Material tapeRed = CreateMat("Mat_TapeRed", new Color(0.92f, 0.14f, 0.14f), 0.05f, 0.45f);
                Material tapeBlue = CreateMat("Mat_TapeBlue", new Color(0.14f, 0.34f, 0.94f), 0.05f, 0.45f);
                Material rimMat = CreateMat("Mat_BucketRim", new Color(0.84f, 0.86f, 0.90f), 0.65f, 0.75f);

                foreach (var b in mapData.props.buckets)
                {
                    GameObject bObj = (GameObject)PrefabUtility.InstantiatePrefab(bucketAsset);
                    bObj.name = b.id;
                    bObj.transform.SetParent(propsRoot.transform, false);
                    Vector3 spawnPos = new Vector3(b.unity[0], b.unity[1] + 0.002f, b.unity[2]);
                    bObj.transform.position = spawnPos;
                    AssignMaterialRecursive(bObj, b.side == "left" ? bucketMatRed : bucketMatBlue);

                    // Team identification tape ring (Rule V: team color tape for RGB recognition)
                    GameObject tape = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                    tape.name = "TeamTape";
                    tape.transform.SetParent(bObj.transform, false);
                    tape.transform.localPosition = new Vector3(0f, 0.036f, 0f);
                    tape.transform.localScale = new Vector3(0.246f, 0.016f, 0.246f);
                    UnityEngine.Object.DestroyImmediate(tape.GetComponent<CapsuleCollider>());
                    tape.GetComponent<Renderer>().sharedMaterial = b.side == "left" ? tapeRed : tapeBlue;

                    // Subtle metallic handle lugs on rim sides for realistic PO-24A silhouette
                    for (int s = -1; s <= 1; s += 2)
                    {
                        GameObject lug = GameObject.CreatePrimitive(PrimitiveType.Cube);
                        lug.name = s < 0 ? "HandleLugL" : "HandleLugR";
                        lug.transform.SetParent(bObj.transform, false);
                        lug.transform.localPosition = new Vector3(s * 0.140f, 0.235f, 0f);
                        lug.transform.localScale = new Vector3(0.014f, 0.022f, 0.026f);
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
                PhysicsMaterial ballPhys = new PhysicsMaterial("FriendBall8")
                {
                    bounciness = 0.02f,
                    dynamicFriction = 0.80f,
                    staticFriction = 0.85f,
                    frictionCombine = PhysicsMaterialCombine.Maximum,
                    bounceCombine = PhysicsMaterialCombine.Minimum
                };

                foreach (var bl in mapData.props.balls)
                {
                    GameObject blObj = (GameObject)PrefabUtility.InstantiatePrefab(ballAsset);
                    blObj.name = bl.id;
                    blObj.transform.SetParent(propsRoot.transform, false);
                    Vector3 spawnPos = new Vector3(bl.unity[0], bl.unity[1] + 0.002f, bl.unity[2]);
                    blObj.transform.position = spawnPos;
                    AssignMaterialRecursive(blObj, bl.side == "left" ? ballMatRed : ballMatBlue);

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

        private static void BuildHollowBucketColliders(GameObject bucketObj)
        {
            GameObject colRoot = new GameObject("HollowColliders");
            colRoot.transform.SetParent(bucketObj.transform, false);

            PhysicsMaterial bucketPhys = new PhysicsMaterial("BucketInnerGrip")
            {
                bounciness = 0.0f,
                dynamicFriction = 0.82f,
                staticFriction = 0.88f,
                frictionCombine = PhysicsMaterialCombine.Maximum,
                bounceCombine = PhysicsMaterialCombine.Minimum
            };

            // Thin bottom disk (top surface at y = 0.012m)
            var bottom = colRoot.AddComponent<BoxCollider>();
            bottom.center = new Vector3(0f, 0.006f, 0f);
            bottom.size = new Vector3(0.23f, 0.012f, 0.23f);
            bottom.sharedMaterial = bucketPhys;

            // 16 radial side walls forming a 264mm-inner-diameter cylinder (effective rim y = 0.290m models rubber-ball rim grip)
            const int segments = 16;
            const float wallRadius = 0.136f;
            for (int i = 0; i < segments; i++)
            {
                float angleDeg = i * (360f / segments);
                float angleRad = angleDeg * Mathf.Deg2Rad;
                GameObject wall = new GameObject($"Wall_{i:00}");
                wall.transform.SetParent(colRoot.transform, false);
                wall.transform.localPosition = new Vector3(Mathf.Sin(angleRad) * wallRadius, 0.148f, Mathf.Cos(angleRad) * wallRadius);
                wall.transform.localRotation = Quaternion.Euler(0f, angleDeg, 0f);
                var bc = wall.AddComponent<BoxCollider>();
                bc.size = new Vector3(0.058f, 0.284f, 0.008f);
                bc.sharedMaterial = bucketPhys;
            }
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

            BoxCollider robotCol = robotObj.AddComponent<BoxCollider>();
            robotCol.size = new Vector3(0.64f, 0.42f, 0.64f);
            robotCol.center = new Vector3(0f, 0.22f, 0f);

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
            UnityEngine.Object.DestroyImmediate(mast.GetComponent<BoxCollider>());
            mast.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Mast", new Color(0.32f, 0.34f, 0.38f), 0.6f, 0.6f);

            // Telescoping inner elevator mast (extends smoothly up to 1.7m when lifting to Summit)
            GameObject teleMast = GameObject.CreatePrimitive(PrimitiveType.Cube);
            teleMast.name = "TelescopingMast";
            teleMast.transform.SetParent(robotObj.transform, false);
            teleMast.transform.localPosition = new Vector3(0f, 0.42f, 0.01f);
            teleMast.transform.localScale = new Vector3(0.065f, 0.44f, 0.065f);
            UnityEngine.Object.DestroyImmediate(teleMast.GetComponent<BoxCollider>());
            teleMast.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_TeleMast", new Color(0.70f, 0.74f, 0.80f), 0.75f, 0.75f);

            // Status LED beacon (Rule IV-2-8)
            GameObject ledObj = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            ledObj.name = "DriveStatusLED";
            ledObj.transform.SetParent(robotObj.transform, false);
            ledObj.transform.localPosition = new Vector3(0f, 0.68f, -0.05f);
            ledObj.transform.localScale = new Vector3(0.06f, 0.06f, 0.06f);
            UnityEngine.Object.DestroyImmediate(ledObj.GetComponent<SphereCollider>());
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
                UnityEngine.Object.DestroyImmediate(lidarVisual.GetComponent<CapsuleCollider>());
                lidarVisual.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Mid360", new Color(0.15f, 0.15f, 0.17f), 0.5f, 0.7f);

                // RealSense D435i
                GameObject rsObj = new GameObject("RealSenseD435i");
                rsObj.transform.SetParent(robotObj.transform, false);
                rsObj.transform.localPosition = new Vector3(0f, 0.40f, 0.31f);
                rsObj.transform.localRotation = Quaternion.Euler(10f, 0f, 0f);
                Camera rsCam = rsObj.AddComponent<Camera>();
                rsCam.enabled = false;
                rsCam.fieldOfView = 58.0f;
                rsCam.nearClipPlane = 0.1f;
                rsCam.farClipPlane = 15.0f;
                rsObj.AddComponent<RealSenseDepthSim>();

                robotObj.AddComponent<ROSTfPublisher>();
            }

            return robotObj;
        }
    }
}
#endif
