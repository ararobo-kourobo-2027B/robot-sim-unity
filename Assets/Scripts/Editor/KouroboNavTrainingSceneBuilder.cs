#if UNITY_EDITOR
using System;
using System.IO;
using System.Reflection;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.RL;
using RobotSim.Rules;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace RobotSim.Editor
{
    /// <summary>
    /// Builds the ML-Agents training scene for the RL go-to-pose controller: copies of the competition field (the same
    /// FBX, colliders and physics materials as Kourobo2027_SimScene), each with one sensorless robot built by
    /// <see cref="Kourobo2027SimSetupEditor"/> and a <see cref="KouroboNavAgent"/>.
    /// </summary>
    public static class KouroboNavTrainingSceneBuilder
    {
        public const string ScenePath = "Assets/Scenes/Kourobo2027_RLNavTraining.unity";
        public const string BehaviorName = "KouroboNav";
        public const string PlayerPath = "Builds/RLNavTraining/KouroboNavTraining.x86_64";
        public const int DefaultFieldCount = 16;
        private const int Columns = 4;
        private const float FieldSpacing = 9f;
        // 30 s of physics at 50 Hz.
        private const int MaxEpisodeSteps = 1500;

        [MenuItem("RobotSim/RL Navigation/Build Training Scene")]
        public static void BuildSceneMenu() => Build(DefaultFieldCount);

        [MenuItem("RobotSim/RL Navigation/Build Linux Training Player")]
        public static void BuildPlayerMenu() => BuildLinuxPlayer();

        public static string Build(int fieldCount)
        {
            NavSpec spec = NavSpec.Load();
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            var light = new GameObject("DirectionalLight");
            light.transform.rotation = Quaternion.Euler(50f, -125f, 0f);
            var l = light.AddComponent<Light>();
            light.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalLightData>();
            l.type = LightType.Directional;
            l.shadows = LightShadows.None;
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.45f, 0.47f, 0.5f);

            int rows = (fieldCount + Columns - 1) / Columns;
            var cam = new GameObject("Overview Camera");
            var camera = cam.AddComponent<Camera>();
            cam.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>();
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = new Color(0.18f, 0.2f, 0.23f);
            cam.tag = "MainCamera";
            Vector3 center = new Vector3((Columns - 1) * FieldSpacing * 0.5f, 0f, (rows - 1) * FieldSpacing * 0.5f);
            cam.transform.position = center + new Vector3(0f, 14f + 4f * rows, -6f - 4f * rows);
            cam.transform.LookAt(center);

            MethodInfo buildRobot = typeof(Kourobo2027SimSetupEditor).GetMethod("BuildRobot",
                BindingFlags.NonPublic | BindingFlags.Static)
                ?? throw new MissingMethodException("Kourobo2027SimSetupEditor.BuildRobot");

            var fields = new GameObject("TrainingFields");
            for (int i = 0; i < fieldCount; i++)
            {
                var field = new GameObject($"Field_{i:D2}");
                field.transform.SetParent(fields.transform, false);
                field.transform.localPosition = new Vector3(i % Columns * FieldSpacing, 0f, i / Columns * FieldSpacing);
                Kourobo2027SimSetupEditor.InstantiateFieldModel(field.transform);
                foreach (var r in field.GetComponentsInChildren<Renderer>(true))
                    r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;

                var spawn = new Vector4(-2.8f, -2.85f, 0f, Mathf.PI * 0.5f);
                var robot = (GameObject)buildRobot.Invoke(null, new object[]
                {
                    $"NavRobot_{i:D2}", $"RL Nav {i:D2}", TagTeam.Tag1, FieldSide.Left, spawn,
                    Kourobo2027SimSetupEditor.Tag1Chassis, false, false, false, false,
                });
                // A sensorless drive-only robot: no match AI, mechanism or referee identity.
                UnityEngine.Object.DestroyImmediate(robot.GetComponent<KouroboMatchRobotAI>());
                UnityEngine.Object.DestroyImmediate(robot.GetComponent<RobotMechanismController>());
                UnityEngine.Object.DestroyImmediate(robot.GetComponent<KouroboRobotIdentity>());
                robot.transform.SetParent(field.transform, false);
                robot.transform.localPosition = ROSCoordinateConverter.ROSToUnityPosition(spawn.x, spawn.y, 0.02f);

                var drive = robot.GetComponent<KinematicOmniDrive>();
                drive.EnableManualInput = false;
                drive.EnableRosControl = false;
                drive.PublishAsPrimarySharedState = false;

                var agent = robot.AddComponent<KouroboNavAgent>();
                agent.MaxStep = MaxEpisodeSteps;
                var so = new SerializedObject(agent);
                so.FindProperty("fieldOrigin").objectReferenceValue = field.transform;
                so.ApplyModifiedPropertiesWithoutUndo();

                var behavior = robot.GetComponent<BehaviorParameters>();
                behavior.BehaviorName = BehaviorName;
                behavior.BrainParameters.VectorObservationSize = spec.observation_size;
                behavior.BrainParameters.NumStackedVectorObservations = 1;
                behavior.BrainParameters.ActionSpec = ActionSpec.MakeContinuous(spec.action_size);

                var requester = robot.AddComponent<DecisionRequester>();
                requester.DecisionPeriod = Mathf.RoundToInt((float)(spec.control_period_s / Time.fixedDeltaTime));
                requester.TakeActionsBetweenDecisions = false;
            }

            EditorSceneManager.SaveScene(scene, ScenePath);
            Debug.Log($"[KouroboNavTrainingSceneBuilder] {fieldCount} training fields saved to {ScenePath}");
            return ScenePath;
        }

        /// <summary>Builds a Linux player of the training scene for mlagents-learn --env (run it with --no-graphics).</summary>
        public static string BuildLinuxPlayer()
        {
            if (!File.Exists(ScenePath)) throw new FileNotFoundException($"Build the training scene first: {ScenePath}");
            var options = new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = PlayerPath,
                target = BuildTarget.StandaloneLinux64,
                options = BuildOptions.None,
            };
            BuildReport report = BuildPipeline.BuildPlayer(options);
            if (report.summary.result != BuildResult.Succeeded)
                throw new InvalidOperationException($"Player build {report.summary.result}: {report.summary.totalErrors} errors");
            return Path.GetFullPath(PlayerPath);
        }
    }
}
#endif
