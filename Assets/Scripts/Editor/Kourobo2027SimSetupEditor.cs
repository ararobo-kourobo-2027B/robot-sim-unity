#if UNITY_EDITOR
using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using ROS2;
using RobotSim.Control;
using RobotSim.Core;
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
        }

        [Serializable]
        private class ZoneItem
        {
            public string id;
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
            // ROS X -> Unity Z, ROS Y -> Unity -X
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

        [MenuItem("RobotSim/Build Kourobo 2027 Scene")]
        public static void BuildScene()
        {
            AssetDatabase.Refresh(ImportAssetOptions.ForceSynchronousImport);

            var fieldAsset = AssetDatabase.LoadAssetAtPath<GameObject>(FieldObjPath);
            var bucketAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BucketObjPath);
            var ballAsset = AssetDatabase.LoadAssetAtPath<GameObject>(BallObjPath);

            if (fieldAsset == null)
                throw new InvalidOperationException($"Missing field asset at {FieldObjPath}");

            MapData mapData = null;
            if (File.Exists(MapJsonPath))
            {
                mapData = JsonUtility.FromJson<MapData>(File.ReadAllText(MapJsonPath));
            }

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
            camObj.transform.position = new Vector3(5.8f, 5.2f, -5.8f);
            camObj.transform.LookAt(new Vector3(0f, 0.25f, 0f));

            // 3. ROS2 Unity Manager
            GameObject ros2Obj = new GameObject("ROS2Manager");
            ros2Obj.AddComponent<ROS2UnityComponent>();

            // 4. Static Field (origin-centered, meters, ROS REP-103 aligned)
            GameObject fieldRoot = new GameObject("Field2027");
            GameObject fieldInstance = (GameObject)PrefabUtility.InstantiatePrefab(fieldAsset);
            fieldInstance.name = "FieldStaticMesh";
            fieldInstance.transform.SetParent(fieldRoot.transform, false);
            fieldInstance.transform.localPosition = Vector3.zero;
            fieldInstance.transform.localRotation = Quaternion.identity;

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
            if (mapData != null && mapData.zones != null)
            {
                GameObject zonesRoot = new GameObject("Zones");
                zonesRoot.transform.SetParent(fieldRoot.transform, false);

                if (mapData.zones.no_entry_zones != null)
                {
                    foreach (var z in mapData.zones.no_entry_zones)
                        CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, new Color(0.95f, 0.85f, 0.15f));
                }
                if (mapData.zones.exchange_zones != null)
                {
                    foreach (var z in mapData.zones.exchange_zones)
                        CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, new Color(0.25f, 0.78f, 0.35f));
                }
                if (mapData.zones.start_zones != null)
                {
                    foreach (var z in mapData.zones.start_zones)
                    {
                        Color col = (z.side == "left") ? new Color(0.85f, 0.22f, 0.22f) : new Color(0.18f, 0.38f, 0.88f);
                        CreateZoneOverlay(zonesRoot.transform, z.id, z.bounds_ros, col);
                    }
                }
            }

            // 6. Dynamic Props (12 Buckets + 24 Balls)
            if (mapData != null && mapData.props != null)
            {
                GameObject propsRoot = new GameObject("Props");
                propsRoot.transform.SetParent(fieldRoot.transform, false);

                if (bucketAsset != null && mapData.props.buckets != null)
                {
                    Material bucketMatRed = CreateMat("Mat_BucketRed", new Color(0.90f, 0.55f, 0.55f), 0.1f, 0.8f);
                    Material bucketMatBlue = CreateMat("Mat_BucketBlue", new Color(0.55f, 0.65f, 0.92f), 0.1f, 0.8f);
                    foreach (var b in mapData.props.buckets)
                    {
                        GameObject bObj = (GameObject)PrefabUtility.InstantiatePrefab(bucketAsset);
                        bObj.name = b.id;
                        bObj.transform.SetParent(propsRoot.transform, false);
                        bObj.transform.position = new Vector3(b.unity[0], b.unity[1] + 0.002f, b.unity[2]);
                        AssignMaterialRecursive(bObj, b.side == "left" ? bucketMatRed : bucketMatBlue);

                        var rbBucket = bObj.AddComponent<Rigidbody>();
                        rbBucket.mass = 0.978f;
                        var mf = bObj.GetComponentInChildren<MeshFilter>();
                        if (mf != null && mf.sharedMesh != null)
                        {
                            var mc = mf.gameObject.AddComponent<MeshCollider>();
                            mc.sharedMesh = mf.sharedMesh;
                            mc.convex = true;
                        }
                    }
                }

                if (ballAsset != null && mapData.props.balls != null)
                {
                    Material ballMatRed = CreateMat("Mat_BallRed", new Color(0.90f, 0.18f, 0.18f), 0.1f, 0.6f);
                    Material ballMatBlue = CreateMat("Mat_BallBlue", new Color(0.16f, 0.36f, 0.90f), 0.1f, 0.6f);
                    foreach (var bl in mapData.props.balls)
                    {
                        GameObject blObj = (GameObject)PrefabUtility.InstantiatePrefab(ballAsset);
                        blObj.name = bl.id;
                        blObj.transform.SetParent(propsRoot.transform, false);
                        blObj.transform.position = new Vector3(bl.unity[0], bl.unity[1] + 0.002f, bl.unity[2]);
                        AssignMaterialRecursive(blObj, bl.side == "left" ? ballMatRed : ballMatBlue);

                        var rbBall = blObj.AddComponent<Rigidbody>();
                        rbBall.mass = 0.20f;
                        var sc = blObj.AddComponent<SphereCollider>();
                        sc.radius = 0.10f;
                    }
                }
            }

            // 7. Build Robot (within 700mm x 700mm x 700mm start limit, 20 kg)
            GameObject robotObj = new GameObject("Robot");
            // Spawn at start_tag1_left: ROS (-2.75, -2.80, 0.0), facing +Y_ros (-90 deg Unity Y)
            robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-2.75f, -2.80f, 0.01f);
            robotObj.transform.rotation = Quaternion.Euler(0f, -90f, 0f);

            Rigidbody rb = robotObj.AddComponent<Rigidbody>();
            rb.mass = 20.0f;
            rb.linearDamping = 0.5f;
            rb.angularDamping = 1.0f;
            rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;

            BoxCollider robotCol = robotObj.AddComponent<BoxCollider>();
            robotCol.size = new Vector3(0.65f, 0.50f, 0.65f);
            robotCol.center = new Vector3(0f, 0.25f, 0f);

            // Simple chassis visual (base_link)
            GameObject chassis = GameObject.CreatePrimitive(PrimitiveType.Cube);
            chassis.name = "base_link";
            chassis.transform.SetParent(robotObj.transform, false);
            chassis.transform.localPosition = new Vector3(0f, 0.22f, 0f);
            chassis.transform.localScale = new Vector3(0.65f, 0.40f, 0.65f);
            UnityEngine.Object.DestroyImmediate(chassis.GetComponent<BoxCollider>());
            chassis.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Chassis", new Color(0.22f, 0.26f, 0.34f), 0.4f, 0.5f);

            // Front direction indicator
            GameObject frontMarker = GameObject.CreatePrimitive(PrimitiveType.Cube);
            frontMarker.name = "FrontIndicator";
            frontMarker.transform.SetParent(robotObj.transform, false);
            frontMarker.transform.localPosition = new Vector3(0f, 0.44f, 0.24f);
            frontMarker.transform.localScale = new Vector3(0.30f, 0.04f, 0.12f);
            UnityEngine.Object.DestroyImmediate(frontMarker.GetComponent<BoxCollider>());
            frontMarker.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Front", new Color(0.95f, 0.45f, 0.10f), 0.2f, 0.5f);

            // Attach Controllers & Dashboard
            robotObj.AddComponent<KinematicOmniDrive>();
            robotObj.AddComponent<Kourobo2027Dashboard>();

            // 8. Livox Mid-360 Sensor Child
            GameObject lidarObj = new GameObject("LivoxMid360S");
            lidarObj.transform.SetParent(robotObj.transform, false);
            lidarObj.transform.localPosition = new Vector3(0f, 0.52f, 0.18f);
            lidarObj.transform.localRotation = Quaternion.identity;
            lidarObj.AddComponent<LivoxMid360Sim>();

            GameObject lidarVisual = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            lidarVisual.name = "Mid360Visual";
            lidarVisual.transform.SetParent(lidarObj.transform, false);
            lidarVisual.transform.localScale = new Vector3(0.065f, 0.03f, 0.065f);
            UnityEngine.Object.DestroyImmediate(lidarVisual.GetComponent<CapsuleCollider>());
            lidarVisual.GetComponent<Renderer>().sharedMaterial = CreateMat("Mat_Mid360", new Color(0.15f, 0.15f, 0.17f), 0.5f, 0.7f);

            // 9. RealSense D435i Sensor Child
            GameObject rsObj = new GameObject("RealSenseD435i");
            rsObj.transform.SetParent(robotObj.transform, false);
            rsObj.transform.localPosition = new Vector3(0f, 0.40f, 0.33f);
            rsObj.transform.localRotation = Quaternion.Euler(10f, 0f, 0f);
            Camera rsCam = rsObj.AddComponent<Camera>();
            rsCam.enabled = false;
            rsCam.fieldOfView = 58.0f;
            rsCam.nearClipPlane = 0.1f;
            rsCam.farClipPlane = 15.0f;
            rsObj.AddComponent<RealSenseDepthSim>();

            // Save Scene & set as active build scene
            EditorSceneManager.SaveScene(scene, ScenePath);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            Debug.Log($"[Kourobo2027SimSetupEditor] Scene built and saved to {ScenePath}");
        }
    }
}
#endif
