using UnityEngine;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.UI
{
    /// <summary>
    /// Runtime control & camera coordinator for Kourobo2027_SimScene.
    /// Pairs with KouroboBroadcastUI for polished uGUI HUD rendering.
    /// </summary>
    public class Kourobo2027Dashboard : MonoBehaviour
    {
        public enum SimCameraPreset
        {
            Overview = 0,
            FollowSelf = 1,
            ExchangeZoneTag1 = 2,
            SummitAndNoEntry = 3,
            LowAngleArena = 4
        }

        [Header("Spawn Reset")]
        [SerializeField] private Vector3 initialPositionUnity = new Vector3(2.85f, 0.02f, -2.80f);
        [SerializeField] private Quaternion initialRotationUnity = Quaternion.Euler(0f, -90f, 0f);
        [SerializeField] private bool showFullMatchHud = true;

        private Rigidbody _rb;
        private KinematicOmniDrive _drive;
        private KouroboRobotIdentity _identity;
        private Kourobo2027MatchManager _match;
        private KouroboMatchRobotAI[] _allAis;
        private Camera _spectatorCamera;
        private SimCameraPreset _camPreset = SimCameraPreset.Overview;
        private AIDifficulty _currentAiDifficulty = AIDifficulty.Standard;

        private Kourobo2027RuleConfig _fallbackConfig;

        public bool ShowFullMatchHud { get => showFullMatchHud; set => showFullMatchHud = value; }
        public bool InNoEntryZone { get; private set; }
        public AIDifficulty CurrentAiDifficulty => _currentAiDifficulty;

        public string CurrentCameraPresetName
        {
            get
            {
                switch (_camPreset)
                {
                    case SimCameraPreset.FollowSelf: return "自機追従";
                    case SimCameraPreset.ExchangeZoneTag1: return "交換ゾーン";
                    case SimCameraPreset.SummitAndNoEntry: return "山頂拡大";
                    case SimCameraPreset.LowAngleArena: return "ローアングル";
                    default: return "全体俯瞰";
                }
            }
        }

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
            _drive = GetComponent<KinematicOmniDrive>();
            _identity = GetComponent<KouroboRobotIdentity>();
        }

        private void Start()
        {
            _match = FindFirstObjectByType<Kourobo2027MatchManager>();
            _allAis = FindObjectsByType<KouroboMatchRobotAI>(FindObjectsSortMode.None);
            _spectatorCamera = Camera.main;
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.R))
            {
                if ((Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift)) && _match != null)
                {
                    RestartMatch();
                }
                else
                {
                    ResetRobotPose();
                }
            }

            if (Input.GetKeyDown(KeyCode.X) && _drive != null)
            {
                bool next = !_drive.IsEmergencyStopped;
                _drive.SetEmergencyStop(next);
                if (_identity != null) _identity.SetEmergencyStop(next);
            }

            if (Input.GetKeyDown(KeyCode.T) && _match != null && _identity != null)
            {
                _match.RequestVoluntaryRetry(_identity);
            }

            if (showFullMatchHud && Input.GetKeyDown(KeyCode.C))
            {
                CycleCameraPreset();
            }

            Vector3 rosPos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            Kourobo2027RuleConfig cfg = _match != null && _match.Config != null
                ? _match.Config
                : (_fallbackConfig ??= Kourobo2027RuleConfig.LoadDefault());
            InNoEntryZone = cfg.NoEntryTag1.Contains(rosPos.x, rosPos.y) || cfg.NoEntryTag2.Contains(rosPos.x, rosPos.y);

            if (showFullMatchHud)
            {
                UpdateSimCamera();
            }
        }

        public void ResetRobotPose()
        {
            if (_match != null && _identity != null)
            {
                _match.TeleportRobotToStart(_identity);
                return;
            }
            if (_rb != null)
            {
                _rb.linearVelocity = Vector3.zero;
                _rb.angularVelocity = Vector3.zero;
                _rb.position = initialPositionUnity;
                _rb.rotation = initialRotationUnity;
            }
            transform.SetPositionAndRotation(initialPositionUnity, initialRotationUnity);
        }

        public void RestartMatch()
        {
            if (_match == null) return;
            _match.StartMatch(true);
            if (_allAis != null)
            {
                foreach (var ai in _allAis)
                {
                    if (ai != null) ai.ResetAI();
                }
            }
        }

        public void ToggleCapMode()
        {
            if (_match == null) return;
            _match.CapMode = _match.CapMode == ScoringCapMode.UnlimitedPerTier_Max600
                ? ScoringCapMode.OneSetPerTier_Max350
                : ScoringCapMode.UnlimitedPerTier_Max600;
            _match.EvaluateScores();
        }

        public void ToggleRandomizeStorage()
        {
            if (_match == null) return;
            _match.RandomizeStorageOnReset = !_match.RandomizeStorageOnReset;
        }

        public void SetAllAiDifficulty(AIDifficulty diff)
        {
            _currentAiDifficulty = diff;
            if (_allAis == null) return;
            foreach (var ai in _allAis)
            {
                if (ai != null) ai.Difficulty = diff;
            }
        }

        public void CycleCameraPreset()
        {
            _camPreset = (SimCameraPreset)(((int)_camPreset + 1) % 5);
        }

        public void SetCameraPreset(SimCameraPreset preset)
        {
            _camPreset = preset;
        }

        private void UpdateSimCamera()
        {
            if (_spectatorCamera == null) _spectatorCamera = Camera.main;
            if (_spectatorCamera == null) return;

            Vector3 targetPos;
            Vector3 lookAt;
            switch (_camPreset)
            {
                case SimCameraPreset.FollowSelf:
                    Vector3 p = transform.position;
                    targetPos = p + new Vector3(2.4f, 2.1f, -2.2f);
                    lookAt = p + Vector3.up * 0.6f;
                    break;
                case SimCameraPreset.ExchangeZoneTag1:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-1.6f, -4.2f, 2.2f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0f, -2.70f, 0.2f);
                    break;
                case SimCameraPreset.SummitAndNoEntry:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-2.5f, -2.5f, 2.7f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0f, -0.2f, 1.2f);
                    break;
                case SimCameraPreset.LowAngleArena:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-3.6f, -3.5f, 1.15f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0.0f, -0.4f, 0.85f);
                    break;
                default:
                    targetPos = new Vector3(4.85f, 4.65f, -4.85f);
                    lookAt = new Vector3(0f, 0.35f, 0f);
                    break;
            }

            _spectatorCamera.transform.position = Vector3.Lerp(_spectatorCamera.transform.position, targetPos, Time.unscaledDeltaTime * 5f);
            _spectatorCamera.transform.LookAt(lookAt);
        }
    }
}
