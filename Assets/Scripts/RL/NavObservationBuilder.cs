using System;
using System.Collections.Generic;

namespace RobotSim.RL
{
    /// <summary>One self-localization result: the pose estimate and the time it refers to (header.stamp).</summary>
    public struct PoseSample
    {
        public double Stamp;
        public double X;
        public double Y;
        public double Yaw;

        public PoseSample(double stamp, double x, double y, double yaw)
        {
            Stamp = stamp;
            X = x;
            Y = y;
            Yaw = yaw;
        }
    }

    /// <summary>
    /// Builds the policy observation from localization samples only (gn10 in deployment, the error model in training),
    /// the goal, the previous action and the static forbidden regions. No ground truth enters here.
    /// Mirrored line for line by ros2/kourobo2027_rl_nav/kourobo2027_rl_nav/nav_features.py.
    ///
    /// Layout (spec.observation_size values):
    ///  0-1  goal position in the robot frame / goal_coarse_scale, clipped to +-goal_coarse_clip
    ///  2-3  tanh(goal position in the robot frame / goal_fine_scale)
    ///  4    min(goal distance, goal_distance_clip) / goal_distance_clip
    ///  5-6  sin, cos of the yaw error (goal yaw - estimated yaw)
    ///  7    tanh(yaw error / yaw_fine_scale)
    ///  8-10 velocity estimated from the pose history in the robot frame / max speeds, clipped to +-velocity_clip
    ///  11-13 previous action
    ///  14   clamp((now - latest stamp) / pose_age_scale_s, 0, 1)
    ///  15-  ray_count distances to forbidden regions from the estimated pose / ray_max_range, ray i at 2*pi*i/ray_count
    ///       counterclockwise from the robot's heading. ray_mode footprint: how far the footprint at the estimated yaw
    ///       can translate along the ray; center: from the robot center.
    /// </summary>
    public sealed class NavObservationBuilder
    {
        public const int FixedObservationCount = 15;

        private readonly NavSpec _spec;
        private readonly List<PoseSample> _history = new List<PoseSample>();

        public NavObservationBuilder(NavSpec spec)
        {
            _spec = spec;
        }

        public bool HasPose => _history.Count > 0;
        public PoseSample Latest => _history[_history.Count - 1];
        public int HistoryCount => _history.Count;

        public void Reset() => _history.Clear();

        /// <summary>Adds a localization result. Results that are not newer than the latest one are ignored.</summary>
        public void AddPose(PoseSample sample)
        {
            if (_history.Count > 0 && sample.Stamp <= Latest.Stamp) return;
            _history.Add(sample);
            double oldest = sample.Stamp - _spec.pose_history_s;
            int drop = 0;
            while (drop < _history.Count - 1 && _history[drop].Stamp < oldest) drop++;
            if (drop > 0) _history.RemoveRange(0, drop);
        }

        /// <summary>Velocity in the robot frame of the latest sample, from the latest sample and the newest sample at
        /// least velocity_window_s older (or the oldest one if it spans velocity_min_span_s).</summary>
        public void EstimateVelocity(out double vx, out double vy, out double wz)
        {
            vx = vy = wz = 0.0;
            int n = _history.Count;
            if (n < 2) return;
            PoseSample k = _history[n - 1];
            int j = -1;
            for (int i = n - 2; i >= 0; i--)
            {
                if (k.Stamp - _history[i].Stamp >= _spec.velocity_window_s)
                {
                    j = i;
                    break;
                }
            }
            if (j < 0)
            {
                if (k.Stamp - _history[0].Stamp < _spec.velocity_min_span_s) return;
                j = 0;
            }
            PoseSample p = _history[j];
            double dt = k.Stamp - p.Stamp;
            double vxw = (k.X - p.X) / dt;
            double vyw = (k.Y - p.Y) / dt;
            wz = WrapAngle(k.Yaw - p.Yaw) / dt;
            double c = Math.Cos(k.Yaw), s = Math.Sin(k.Yaw);
            vx = c * vxw + s * vyw;
            vy = -s * vxw + c * vyw;
        }

        public void Build(double now, double goalX, double goalY, double goalYaw,
            float prevVx, float prevVy, float prevWz, NavGeometry geometry, float[] output)
        {
            if (output.Length < _spec.observation_size)
                throw new ArgumentException($"observation buffer needs {_spec.observation_size} values");
            Array.Clear(output, 0, _spec.observation_size);
            if (!HasPose) return;

            PoseSample pose = Latest;
            double c = Math.Cos(pose.Yaw), s = Math.Sin(pose.Yaw);
            double dxw = goalX - pose.X, dyw = goalY - pose.Y;
            double dx = c * dxw + s * dyw;
            double dy = -s * dxw + c * dyw;
            double dist = Math.Sqrt(dx * dx + dy * dy);
            double yawErr = WrapAngle(goalYaw - pose.Yaw);

            output[0] = (float)Clamp(dx / _spec.goal_coarse_scale, -_spec.goal_coarse_clip, _spec.goal_coarse_clip);
            output[1] = (float)Clamp(dy / _spec.goal_coarse_scale, -_spec.goal_coarse_clip, _spec.goal_coarse_clip);
            output[2] = (float)Math.Tanh(dx / _spec.goal_fine_scale);
            output[3] = (float)Math.Tanh(dy / _spec.goal_fine_scale);
            output[4] = (float)(Math.Min(dist, _spec.goal_distance_clip) / _spec.goal_distance_clip);
            output[5] = (float)Math.Sin(yawErr);
            output[6] = (float)Math.Cos(yawErr);
            output[7] = (float)Math.Tanh(yawErr / _spec.yaw_fine_scale);

            EstimateVelocity(out double vx, out double vy, out double wz);
            output[8] = (float)Clamp(vx / _spec.max_linear_speed, -_spec.velocity_clip, _spec.velocity_clip);
            output[9] = (float)Clamp(vy / _spec.max_linear_speed, -_spec.velocity_clip, _spec.velocity_clip);
            output[10] = (float)Clamp(wz / _spec.max_angular_speed, -_spec.velocity_clip, _spec.velocity_clip);

            output[11] = prevVx;
            output[12] = prevVy;
            output[13] = prevWz;
            output[14] = (float)Clamp((now - pose.Stamp) / _spec.pose_age_scale_s, 0.0, 1.0);

            for (int i = 0; i < _spec.ray_count; i++)
            {
                double angle = pose.Yaw + 2.0 * Math.PI * i / _spec.ray_count;
                double r = _spec.FootprintRays
                    ? geometry.FootprintSweep(pose.X, pose.Y, pose.Yaw, _spec.footprint_half_x, _spec.footprint_half_y,
                        angle, _spec.ray_max_range)
                    : geometry.RayDistance(pose.X, pose.Y, angle, _spec.ray_max_range);
                output[FixedObservationCount + i] = (float)(r / _spec.ray_max_range);
            }
        }

        public static double WrapAngle(double a)
        {
            a = Math.IEEERemainder(a, 2.0 * Math.PI);
            if (a <= -Math.PI) a += 2.0 * Math.PI;
            return a;
        }

        private static double Clamp(double v, double lo, double hi) => v < lo ? lo : (v > hi ? hi : v);
    }
}
