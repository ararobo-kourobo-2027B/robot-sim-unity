using System;
using UnityEngine;

namespace RobotSim.RL
{
    /// <summary>A randomized parameter: a draw from [min, max], pulled toward nominal by the randomization scale.</summary>
    [Serializable]
    public struct RandomRange
    {
        public float nominal;
        public float min;
        public float max;

        public RandomRange(float nominal, float min, float max)
        {
            this.nominal = nominal;
            this.min = min;
            this.max = max;
        }

        public float Sample(System.Random rng, float scale)
        {
            float u = min + (max - min) * (float)rng.NextDouble();
            return Mathf.Lerp(nominal, u, Mathf.Clamp01(scale));
        }
    }

    /// <summary>Drive and actuation ranges. Nominal values are the simulator's KinematicOmniDrive defaults.</summary>
    [Serializable]
    public class DriveRandomization
    {
        [Header("Drive limits (KinematicOmniDrive)")]
        public RandomRange maxLinearSpeed = new RandomRange(2.0f, 1.5f, 2.2f);
        public RandomRange maxAngularSpeed = new RandomRange(3.14f, 2.4f, 3.5f);
        public RandomRange linearAcceleration = new RandomRange(4f, 2.5f, 6f);
        public RandomRange brakingAcceleration = new RandomRange(6f, 3.5f, 9f);
        public RandomRange angularAcceleration = new RandomRange(8f, 5f, 12f);
        public RandomRange angularBrakingAcceleration = new RandomRange(12f, 7f, 16f);
        public RandomRange maxDriveAcceleration = new RandomRange(10f, 6f, 14f);
        public RandomRange maxYawDriveAcceleration = new RandomRange(16f, 12f, 24f);
        [Tooltip("Wheel contact friction. The chassis-level contact resists yaw: at 0.065 with a 10 rad/s² yaw motor the " +
                 "robot cannot turn, so the range stays at or below the simulator's 0.05 plus a margin.")]
        public RandomRange rollingFriction = new RandomRange(0.05f, 0.02f, 0.055f);
        [Tooltip("Body mass in kg; payload (bucket, balls) and build variation.")]
        public RandomRange mass = new RandomRange(20f, 16f, 27f);

        [Header("Command path (lower controller, transport)")]
        [Tooltip("Delay from the policy's decision to the drive, in seconds.")]
        public RandomRange commandLatency = new RandomRange(0.02f, 0f, 0.08f);
        [Tooltip("Per-axis gain error of the wheel controllers.")]
        public RandomRange commandGain = new RandomRange(1f, 0.85f, 1.15f);
        [Tooltip("Linear velocity offset in m/s (drift, uneven wheels).")]
        public RandomRange linearBias = new RandomRange(0f, -0.03f, 0.03f);
        [Tooltip("Yaw rate offset in rad/s (a robot that curves).")]
        public RandomRange yawBias = new RandomRange(0f, -0.06f, 0.06f);
        [Tooltip("Per-step command noise as a fraction of the maximum speeds.")]
        public RandomRange commandNoise = new RandomRange(0f, 0f, 0.03f);

        [Header("Disturbances")]
        [Tooltip("Random pushes per second.")]
        public RandomRange pushRate = new RandomRange(0f, 0f, 0.2f);
        [Tooltip("Velocity change of a push in m/s.")]
        public RandomRange pushSpeed = new RandomRange(0.3f, 0.1f, 0.6f);
    }

    /// <summary>
    /// Self-localization error ranges for the gn10-pointcloud-localization emulator. Nominal values are gn10 (v1.4.1,
    /// kourobo2027_sim params) measured on Kourobo2027_SimScene on 2026-12-18 with tools/unity/RLNavSimTools.cs and
    /// rl/tools/analyze_localization.py: 50 Hz without gaps, delay 35 ms mean / 50 ms p95 / 70 ms max, position error
    /// 16 mm mean / 61 mm max with a location-dependent bias up to 13 mm (correlation 0.5 s), white noise 3.6 mm,
    /// yaw error under 0.1 deg. The ranges are wider so the policy also copes with the real field and LiDAR.
    /// </summary>
    [Serializable]
    public class LocalizationRandomization
    {
        [Tooltip("Pose output rate in Hz.")]
        public RandomRange rateHz = new RandomRange(50f, 12f, 50f);
        [Tooltip("Relative jitter of the output period.")]
        public RandomRange rateJitter = new RandomRange(0.02f, 0f, 0.2f);
        [Tooltip("Smallest delay from the stamp to the pose reaching the controller, in seconds.")]
        public RandomRange latency = new RandomRange(0.025f, 0.01f, 0.08f);
        [Tooltip("Extra per-sample delay, uniform in [0, this], in seconds.")]
        public RandomRange latencyJitter = new RandomRange(0.025f, 0f, 0.05f);
        [Tooltip("How far behind its stamp the estimate lags the true motion (scan accumulation), in seconds.")]
        public RandomRange motionLag = new RandomRange(0f, 0f, 0.04f);
        [Tooltip("White position noise per axis in m.")]
        public RandomRange whiteXy = new RandomRange(0.0036f, 0.002f, 0.01f);
        [Tooltip("White yaw noise in rad.")]
        public RandomRange whiteYaw = new RandomRange(0.0003f, 0.0002f, 0.003f);
        [Tooltip("Standard deviation of the per-episode position bias per axis in m.")]
        public RandomRange biasXy = new RandomRange(0.008f, 0f, 0.015f);
        [Tooltip("Standard deviation of the per-episode yaw bias in rad.")]
        public RandomRange biasYaw = new RandomRange(0.0005f, 0f, 0.004f);
        [Tooltip("Slowly varying (Ornstein-Uhlenbeck) position error per axis in m.")]
        public RandomRange driftXy = new RandomRange(0.008f, 0.002f, 0.015f);
        [Tooltip("Slowly varying yaw error in rad.")]
        public RandomRange driftYaw = new RandomRange(0.001f, 0f, 0.003f);
        [Tooltip("Correlation time of the slow error in s.")]
        public RandomRange driftTime = new RandomRange(0.5f, 0.2f, 2f);
        [Tooltip("Outage starts per second (rejected frames, LiDAR occlusion).")]
        public RandomRange dropoutRate = new RandomRange(0f, 0f, 0.3f);
        [Tooltip("Outage length in s.")]
        public RandomRange dropoutLength = new RandomRange(0.2f, 0.1f, 0.6f);
        [Tooltip("Probability that one output is an outlier.")]
        public RandomRange outlierProbability = new RandomRange(0f, 0f, 0.01f);
        [Tooltip("Outlier position error in m (yaw error is half this in rad).")]
        public RandomRange outlierXy = new RandomRange(0.05f, 0.02f, 0.10f);
    }
}
