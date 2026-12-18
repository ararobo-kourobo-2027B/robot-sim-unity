// Editor-side helpers for the RL navigation work in Kourobo2027_SimScene (Play Mode).
// Run with the Unity Pipeline CLI, for example:
//   unity command script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.PrepareScene
//   unity command script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.DriveCalibrationRoute \
//       --args '["Temp/rl_nav/calib_gt.csv"]' --timeout 300
//   unity command script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.RecordGroundTruth \
//       --args '[600, "Temp/rl_nav/eval_gt.csv", "Temp/rl_nav/eval_gt.stop"]' --timeout 700
// Ground truth is written with the simulator's ROS time (LivoxMid360Sim.CurrentSimTimeSec, the /clock and header
// stamps), so it lines up with gn10 output recorded on the ROS side. The policy never reads these files.
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;
using RobotSim.Sensors;
using UnityEngine;

public static class RLNavSimTools
{
    private const string SelfRobot = "Robot_Tag1_Left";

    /// <summary>Stops the match AI robots and the forced-retry teleport so only the self robot moves.</summary>
    public static string PrepareScene()
    {
        if (!Application.isPlaying) throw new InvalidOperationException("Enter Play Mode in Kourobo2027_SimScene first.");
        int stopped = 0;
        foreach (var ai in UnityEngine.Object.FindObjectsByType<KouroboMatchRobotAI>())
        {
            ai.AiEnabled = false;
            stopped++;
        }
        var match = UnityEngine.Object.FindAnyObjectByType<Kourobo2027MatchManager>();
        if (match != null) match.EnforceFoulForcedRetry = false;
        return $"match AI disabled on {stopped} robots, forced retry off";
    }

    /// <summary>Drives the self robot through a fixed route with a ground-truth P controller and records ground truth.
    /// Used to measure gn10's error, rate and latency while the robot stands still, accelerates and drives fast.</summary>
    public static async Task<string> DriveCalibrationRoute(string outPath)
    {
        PrepareScene();
        var drive = SelfDrive(out Rigidbody rb);
        // (x, y, yaw, max speed m/s, hold s) in the ROS map frame, all inside tag1_left's allowed area.
        double[][] route =
        {
            new[] { -2.80, -2.85, 1.5708, 0.0, 6.0 },
            new[] { -0.80, -2.75, 1.5708, 1.0, 2.0 },
            new[] { -0.75, -1.40, 3.1416, 1.0, 2.0 },
            new[] { -2.55, -1.10, 0.0000, 2.0, 2.0 },
            new[] { -1.20, -2.00, -1.5708, 2.0, 2.0 },
            new[] { -2.70, -2.30, 0.7854, 2.0, 2.0 },
            new[] { -0.70, -1.30, 1.5708, 2.0, 2.0 },
            new[] { -2.60, -0.80, -0.7854, 2.0, 2.0 },
            new[] { -2.80, -2.85, 1.5708, 2.0, 4.0 },
        };
        var log = BeginLog(outPath);
        foreach (var wp in route)
        {
            double holdUntil = double.NaN;
            while (true)
            {
                await Task.Yield();
                Record(log, rb);
                GroundTruth(rb, out double x, out double y, out double yaw);
                double ex = wp[0] - x, ey = wp[1] - y;
                double eyaw = Math.IEEERemainder(wp[2] - yaw, 2 * Math.PI);
                double dist = Math.Sqrt(ex * ex + ey * ey);
                double speed = Math.Min(wp[3] > 0 ? wp[3] : 1.0, 1.8 * dist);
                double vxw = dist > 1e-6 ? ex / dist * speed : 0, vyw = dist > 1e-6 ? ey / dist * speed : 0;
                double c = Math.Cos(yaw), s = Math.Sin(yaw);
                drive.SetExternalCommand(new Vector3((float)(c * vxw + s * vyw), (float)(-s * vxw + c * vyw), 0f),
                    (float)Math.Max(-2.5, Math.Min(2.5, 3.0 * eyaw)));
                bool arrived = dist < 0.03 && Math.Abs(eyaw) < 0.03;
                if (arrived && double.IsNaN(holdUntil)) holdUntil = Time.timeAsDouble + wp[4];
                if (!double.IsNaN(holdUntil) && Time.timeAsDouble >= holdUntil) break;
            }
        }
        drive.SetExternalCommand(Vector3.zero, 0f);
        log.Close();
        return Path.GetFullPath(outPath);
    }

    /// <summary>Records the self robot's ground truth for at most <paramref name="seconds"/> of game time, or until
    /// <paramref name="stopFile"/> exists.</summary>
    public static async Task<string> RecordGroundTruth(double seconds, string outPath, string stopFile = "")
    {
        SelfDrive(out Rigidbody rb);
        var log = BeginLog(outPath);
        double end = Time.timeAsDouble + seconds;
        while (Time.timeAsDouble < end && (string.IsNullOrEmpty(stopFile) || !File.Exists(stopFile)))
        {
            await Task.Yield();
            Record(log, rb);
        }
        log.Close();
        return Path.GetFullPath(outPath);
    }

    /// <summary>Puts the self robot at rest on a ROS pose (for evaluation starts) and clears its commands.</summary>
    public static string PlaceSelfRobot(double x, double y, double yaw)
    {
        var drive = SelfDrive(out Rigidbody rb);
        Vector3 p = ROSCoordinateConverter.ROSToUnityPosition((float)x, (float)y, 0.02f);
        drive.ResetBody(p, Quaternion.Euler(0f, (float)(-yaw * Mathf.Rad2Deg), 0f), Vector3.zero, 0f);
        return $"placed at ({x:F3}, {y:F3}, {yaw:F3})";
    }

    private static KinematicOmniDrive SelfDrive(out Rigidbody rb)
    {
        var robot = GameObject.Find(SelfRobot) ?? throw new InvalidOperationException($"{SelfRobot} not found");
        rb = robot.GetComponent<Rigidbody>();
        return robot.GetComponent<KinematicOmniDrive>();
    }

    private static void GroundTruth(Rigidbody rb, out double x, out double y, out double yaw)
    {
        Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(rb.position);
        x = ros.x;
        y = ros.y;
        yaw = -Mathf.DeltaAngle(0f, rb.rotation.eulerAngles.y) * Mathf.Deg2Rad;
    }

    private static StreamWriter BeginLog(string outPath)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath)));
        _lastRecorded = double.NegativeInfinity;
        var w = new StreamWriter(outPath, false, new UTF8Encoding(false));
        w.WriteLine("sim_time,x,y,yaw,vx,vy,wz");
        return w;
    }

    private static double _lastRecorded = double.NegativeInfinity;

    private static void Record(StreamWriter w, Rigidbody rb)
    {
        double t = LivoxMid360Sim.CurrentSimTimeSec;
        if (t <= _lastRecorded) return;
        _lastRecorded = t;
        GroundTruth(rb, out double x, out double y, out double yaw);
        Vector3 v = ROSCoordinateConverter.UnityToROSVelocity(rb.linearVelocity);
        w.WriteLine(string.Join(",", new[] { t, x, y, yaw, v.x, v.y, -rb.angularVelocity.y }
            .Select(d => d.ToString("R", CultureInfo.InvariantCulture))));
    }
}
