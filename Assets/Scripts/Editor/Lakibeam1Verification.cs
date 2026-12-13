#if UNITY_EDITOR
using System;
using UnityEditor;
using UnityEngine;
using RobotSim.Sensors;
using Debug = UnityEngine.Debug;

namespace RobotSim.Editor
{
    public static class Lakibeam1Verification
    {
        private static void Assert(bool condition, string message)
        {
            if (!condition)
            {
                throw new Exception($"[Lakibeam1Verification FAIL] {message}");
            }
        }

        [MenuItem("RobotSim/Verify Lakibeam1 Sensor")]
        public static void RunMenu()
        {
            Debug.Log(Run());
        }

        public static string Run()
        {
            Debug.Log("[Lakibeam1Verification] Starting verification...");

            // 1. Test Component lifecycle and defaults
            // Far beyond the 25 m range of anything in the open scene: the field has colliders
            // at the world origin, such as the mountain hut 0.65 m ahead.
            Vector3 origin = new Vector3(1000f, 2000f, 3000f);
            GameObject sensorObj = new GameObject("TestLakibeam");
            sensorObj.transform.position = origin;
            sensorObj.transform.rotation = Quaternion.identity;

            // Create a test obstacle box 2.0m ahead (forward in Unity / angle = 0 in sensor frame)
            GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
            obstacle.name = "TestWall";
            obstacle.transform.position = origin + new Vector3(0f, 0f, 2.0f);
            obstacle.transform.localScale = new Vector3(10f, 2f, 0.1f);
            Physics.SyncTransforms();

            try
            {
                var sensor = sensorObj.AddComponent<Lakibeam1Sim>();
                Assert(sensor.Topic == "/lakibeam/scan", $"Topic mismatch: {sensor.Topic}");
                Assert(sensor.FrameId == "lakibeam_frame", $"FrameId mismatch: {sensor.FrameId}");
                Assert(sensor.ScanRateHz == 30.0f, $"ScanRateHz mismatch: {sensor.ScanRateHz}");
                Assert(sensor.NumBeams == 1080, $"NumBeams mismatch: {sensor.NumBeams}");

                // 2. Test Raycast acquisition
                sensor.AcquireAndPublishScan(10.0, 1.0 / 30.0);

                // Use reflection or check private ranges
                var rangeProp = typeof(Lakibeam1Sim).GetField("_ranges", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                Assert(rangeProp != null, "Could not access _ranges field");
                float[] ranges = (float[])rangeProp.GetValue(sensor);
                Assert(ranges != null && ranges.Length == 1080, "Ranges array null or wrong length");

                // Beam at angle 0 deg: index = numBeams / 2 = 540 (since range is [-180, 180])
                int centerIdx = 540;
                float centerDist = ranges[centerIdx];
                // Obstacle front surface is at z = 2.0m - 0.05m = 1.95m
                Debug.Log($"[Lakibeam1Verification] Center beam (0 deg) distance to obstacle: {centerDist:F3} m");
                Assert(centerDist >= 1.90f && centerDist <= 2.05f, $"Center beam expected ~1.95m, got {centerDist}");

                // Beam pointing sideways (e.g. at index 0, -180 deg, pointing backward) should hit infinity
                float backwardDist = ranges[0];
                Assert(float.IsPositiveInfinity(backwardDist), $"Backward beam should be infinity, got {backwardDist}");

                Debug.Log("[Lakibeam1Verification] Wall detection and range calculations PASSED!");

                // 3. Test Motion Distortion
                // A robot body turning at 10 rad/s yaw. Start() finds the body at runtime; Edit Mode
                // does not run it, so set it here. Edit Mode does not simulate, so the velocity stays.
                var rb = sensorObj.AddComponent<Rigidbody>();
                rb.useGravity = false;
                rb.angularVelocity = new Vector3(0f, 10.0f, 0f);
                typeof(Lakibeam1Sim).GetField("_baseBody", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)
                    .SetValue(sensor, rb);

                // As LateUpdate does, the scan ends now: each beam is cast from the pose at its own time.
                const double scanPeriod = 0.1;
                sensor.AcquireAndPublishScan(LivoxMid360Sim.CurrentSimTimeSec - scanPeriod, scanPeriod);
                float[] distortedRanges = (float[])rangeProp.GetValue(sensor);
                Assert(distortedRanges != null && distortedRanges.Length == 1080, "Distorted ranges array null or wrong length");

                // The center beam is cast half a period (0.05 s) earlier, turned 0.5 rad from the wall normal.
                float distortedCenterDist = distortedRanges[centerIdx];
                float expectedDistorted = 1.95f / Mathf.Cos(10.0f * 0.05f);
                Debug.Log($"[Lakibeam1Verification] Center beam distance under 10 rad/s rotation: {distortedCenterDist:F3} m");
                Assert(Mathf.Abs(distortedCenterDist - expectedDistorted) < 0.01f,
                    $"Center beam under rotation expected ~{expectedDistorted:F3}m, got {distortedCenterDist}");

                return "[Lakibeam1Verification] All checks PASSED successfully!";
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(obstacle);
                UnityEngine.Object.DestroyImmediate(sensorObj);
            }
        }
    }
}
#endif
