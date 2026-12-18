// Runs an exported policy without a trainer in Kourobo2027_RLNavTraining (Play Mode, full randomization) to
// measure what training statistics cannot: the deterministic policy's episodes and violations. Training
// statistics include the exploration noise of the stochastic policy.
//   unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.ImportModel \
//       --args '["rl/results/kourobo_nav_v7/KouroboNav.onnx"]'
//   (open the training scene, enter Play Mode)
//   unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.Run --args '[true, 8]'
//   unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.Summary
// Each violation is logged by KouroboNavAgent as "[NavViolation] region=...".
using System;
using System.IO;
using System.Linq;
using RobotSim.RL;
using Unity.InferenceEngine;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using UnityEditor;
using UnityEngine;

public static class RLNavPolicyCheck
{
    // Assets/ML-Agents/ is ignored by git (.gitignore).
    private const string ModelPath = "Assets/ML-Agents/PolicyCheck/policy.onnx";

    public static string ImportModel(string onnxPath)
    {
        if (Application.isPlaying) throw new InvalidOperationException("Import the model in Edit Mode.");
        Directory.CreateDirectory(Path.GetDirectoryName(ModelPath));
        File.Copy(onnxPath, ModelPath, true);
        AssetDatabase.ImportAsset(ModelPath, ImportAssetOptions.ForceUpdate);
        var model = AssetDatabase.LoadAssetAtPath<ModelAsset>(ModelPath);
        if (model == null) throw new InvalidOperationException("model did not import: " + ModelPath);
        return "imported " + ModelPath;
    }

    public static string Run(bool deterministic, float timeScale)
    {
        if (!Application.isPlaying) throw new InvalidOperationException("Enter Play Mode in the training scene first.");
        var model = AssetDatabase.LoadAssetAtPath<ModelAsset>(ModelPath);
        if (model == null) throw new InvalidOperationException("run ImportModel first");
        var agents = UnityEngine.Object.FindObjectsByType<KouroboNavAgent>();
        foreach (var agent in agents)
        {
            var parameters = agent.GetComponent<BehaviorParameters>();
            parameters.DeterministicInference = deterministic;
            // Behavior type Default runs the model when no trainer is connected.
            agent.SetModel(parameters.BehaviorName, model, InferenceDevice.Default);
            agent.EndEpisode();
        }
        Time.timeScale = timeScale;
        return $"{agents.Length} agents on {ModelPath}, deterministic={deterministic}, timeScale={timeScale}, " +
               $"start sim time {Time.timeAsDouble:F1}";
    }

    public static string Summary()
    {
        var agents = UnityEngine.Object.FindObjectsByType<KouroboNavAgent>();
        int episodes = agents.Sum(a => a.CompletedEpisodes);
        return $"agents={agents.Length} completed_episodes={episodes} sim_time={Time.timeAsDouble:F1} " +
               $"goals_in_current_episodes={agents.Sum(a => a.GoalsReached)}";
    }
}
