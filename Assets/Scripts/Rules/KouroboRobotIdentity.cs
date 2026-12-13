using UnityEngine;

namespace RobotSim.Rules
{
    /// <summary>
    /// Identifies a robot's tag team, field side, and power/LED/retry status.
    /// </summary>
    public class KouroboRobotIdentity : MonoBehaviour
    {
        public TagTeam tagTeam = TagTeam.Tag1;
        public FieldSide fieldSide = FieldSide.Left;
        public bool isSelfRobot = true;
        public string displayName = "Self (Tag1-Red)";

        [Header("Status LED (Rule IV-2-8)")]
        [SerializeField] private Renderer driveLedRenderer;
        [SerializeField] private Color ledOnColor = new Color(0.1f, 0.95f, 0.25f);
        [SerializeField] private Color ledEstopedColor = new Color(0.95f, 0.12f, 0.12f);

        public bool IsEmergencyStopped { get; private set; }
        public int ForcedRetryCount { get; private set; }
        public int VoluntaryRetryCount { get; private set; }
        public string LastFoulReason { get; private set; } = string.Empty;

        public void SetLedRenderer(Renderer r)
        {
            driveLedRenderer = r;
            UpdateLedVisual();
        }

        public void SetEmergencyStop(bool estop)
        {
            IsEmergencyStopped = estop;
            UpdateLedVisual();
        }

        public void RecordForcedRetry(string reason)
        {
            ForcedRetryCount++;
            LastFoulReason = reason;
        }

        public void RecordVoluntaryRetry()
        {
            VoluntaryRetryCount++;
            LastFoulReason = "Manual/Requested Retry";
        }

        public void ResetStats()
        {
            IsEmergencyStopped = false;
            ForcedRetryCount = 0;
            VoluntaryRetryCount = 0;
            LastFoulReason = string.Empty;
            UpdateLedVisual();
        }

        private void UpdateLedVisual()
        {
            if (driveLedRenderer == null) return;
            var mat = Application.isPlaying ? driveLedRenderer.material : driveLedRenderer.sharedMaterial;
            if (mat == null) return;
            Color c = IsEmergencyStopped ? ledEstopedColor : ledOnColor;
            mat.color = c;
            if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", c);
            if (mat.HasProperty("_EmissionColor"))
            {
                mat.EnableKeyword("_EMISSION");
                mat.SetColor("_EmissionColor", c * 1.5f);
            }
        }
    }
}
