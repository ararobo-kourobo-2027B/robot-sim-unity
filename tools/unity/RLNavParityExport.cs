// Writes inputs and C# outputs of the RL navigation observation code, so the ROS 2 node's Python port
// (ros2/kourobo2027_rl_nav/kourobo2027_rl_nav/nav_features.py) can be checked against them:
//   unity command script run --file tools/unity/RLNavParityExport.cs --entry RLNavParityExport.Export \
//       --args '["ros2/kourobo2027_rl_nav/test/fixtures/nav_features_fixture.json"]'
// Rerun it whenever NavSpec, NavGeometry or NavObservationBuilder change.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using RobotSim.RL;

public static class RLNavParityExport
{
    public static string Export(string outPath)
    {
        NavSpec spec = NavSpec.Load();
        var rng = new Random(20261218);
        var cases = new List<string>();
        for (int c = 0; c < 200; c++)
        {
            var team = (NavTeam)(c % 4);
            var geometry = new NavGeometry(spec, team);
            var builder = new NavObservationBuilder(spec);
            int n = c % 10 == 0 ? 1 : 2 + rng.Next(40);
            double t = 10.0 + rng.NextDouble() * 100.0;
            double x = geometry.SignX * (-3.4 + 3.9 * rng.NextDouble());
            double y = geometry.SignY * (-3.4 + 3.5 * rng.NextDouble());
            double yaw = (2 * rng.NextDouble() - 1) * Math.PI;
            double vx = (2 * rng.NextDouble() - 1) * 2.0, vy = (2 * rng.NextDouble() - 1) * 2.0;
            double w = (2 * rng.NextDouble() - 1) * 3.0;
            var samples = new List<PoseSample>();
            for (int i = 0; i < n; i++)
            {
                // Irregular periods, an occasional duplicate or out-of-order stamp, and yaw wrapping.
                double dt = 0.005 + rng.NextDouble() * 0.06;
                double stamp = rng.NextDouble() < 0.05 ? t - 0.01 : t + dt;
                if (stamp > t) t = stamp;
                x += vx * dt; y += vy * dt; yaw = NavObservationBuilder.WrapAngle(yaw + w * dt);
                var s = new PoseSample(stamp, x + 0.003 * (rng.NextDouble() - 0.5), y, yaw);
                samples.Add(s);
                builder.AddPose(s);
            }
            double now = t + rng.NextDouble() * 0.6;
            double gx = x + (2 * rng.NextDouble() - 1) * (c % 3 == 0 ? 0.2 : 5.0);
            double gy = y + (2 * rng.NextDouble() - 1) * (c % 3 == 0 ? 0.2 : 5.0);
            double gyaw = (2 * rng.NextDouble() - 1) * Math.PI;
            float[] prev = { (float)(2 * rng.NextDouble() - 1), (float)(2 * rng.NextDouble() - 1), (float)(2 * rng.NextDouble() - 1) };
            var obs = new float[spec.observation_size];
            builder.Build(now, gx, gy, gyaw, prev[0], prev[1], prev[2], geometry, obs);
            double pen = geometry.FootprintPenetration(x, y, yaw, spec.footprint_half_x, spec.footprint_half_y, 0.02);

            var sb = new StringBuilder();
            sb.Append("{\"team\":\"").Append(TeamName(team)).Append("\",\"samples\":[");
            sb.Append(string.Join(",", samples.Select(s => $"[{D(s.Stamp)},{D(s.X)},{D(s.Y)},{D(s.Yaw)}]")));
            sb.Append($"],\"now\":{D(now)},\"goal\":[{D(gx)},{D(gy)},{D(gyaw)}],\"prev_action\":[{D(prev[0])},{D(prev[1])},{D(prev[2])}]");
            sb.Append($",\"pose\":[{D(x)},{D(y)},{D(yaw)}],\"penetration_inflated_0_02\":{D(pen)}");
            sb.Append(",\"observation\":[").Append(string.Join(",", obs.Select(v => D(v)))).Append("]}");
            cases.Add(sb.ToString());
        }
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath)));
        File.WriteAllText(outPath, "{\"generator\":\"tools/unity/RLNavParityExport.cs\",\"cases\":[\n" +
                                   string.Join(",\n", cases) + "\n]}\n", new UTF8Encoding(false));
        return $"{cases.Count} cases -> {Path.GetFullPath(outPath)}";
    }

    private static string TeamName(NavTeam t) => t switch
    {
        NavTeam.Tag1Left => "tag1_left",
        NavTeam.Tag1Right => "tag1_right",
        NavTeam.Tag2Left => "tag2_left",
        _ => "tag2_right",
    };

    private static string D(double v) => double.IsInfinity(v) || double.IsNaN(v)
        ? "null" : v.ToString("R", CultureInfo.InvariantCulture);
}
