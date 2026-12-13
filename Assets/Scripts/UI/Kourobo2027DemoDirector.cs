using UnityEngine;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.UI
{
    /// <summary>
    /// Spectator director for Kourobo2027_MaxScoreDemo.unity.
    /// Runs all 4 robots autonomously toward maximum score (600pt all-summit or 350pt all-tiers),
    /// manages playback speed and 5 broadcast camera angles, and pairs with KouroboBroadcastUI.
    /// </summary>
    public class Kourobo2027DemoDirector : MonoBehaviour
    {
        public enum CameraPreset
        {
            Overview = 0,
            ExchangeZoneTag1 = 1,
            SummitAndNoEntry = 2,
            FollowSelf = 3,
            LowAngleArena = 4
        }

        [SerializeField] private bool startWithMax600Mode = true;
        [SerializeField] private Camera spectatorCamera;

        private Kourobo2027MatchManager _match;
        private KouroboMatchRobotAI[] _ais;
        private KouroboRobotIdentity _selfRobot;
        private CameraPreset _camPreset = CameraPreset.Overview;
        private float _timeScale = 1f;
        private float _lastNonZeroTimeScale = 1f;
        private bool _is600Mode;

        public bool Is600Mode => _is600Mode;
        public float CurrentTimeScale => _timeScale;
        public CameraPreset CurrentCameraPreset => _camPreset;

        private void Awake()
        {
            _is600Mode = startWithMax600Mode;
        }

        private void Start()
        {
            if (spectatorCamera == null) spectatorCamera = Camera.main;
            _match = FindFirstObjectByType<Kourobo2027MatchManager>();
            _ais = FindObjectsByType<KouroboMatchRobotAI>(FindObjectsSortMode.None);

            foreach (var id in FindObjectsByType<KouroboRobotIdentity>(FindObjectsSortMode.None))
            {
                if (id.isSelfRobot) _selfRobot = id;
            }

            ApplyScenarioMode(_is600Mode, restartMatch: true);
        }

        private void OnDisable()
        {
            Time.timeScale = 1f;
        }

        private void OnDestroy()
        {
            Time.timeScale = 1f;
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.Alpha1)) SetCameraPreset(CameraPreset.Overview);
            if (Input.GetKeyDown(KeyCode.Alpha2)) SetCameraPreset(CameraPreset.ExchangeZoneTag1);
            if (Input.GetKeyDown(KeyCode.Alpha3)) SetCameraPreset(CameraPreset.SummitAndNoEntry);
            if (Input.GetKeyDown(KeyCode.Alpha4)) SetCameraPreset(CameraPreset.FollowSelf);
            if (Input.GetKeyDown(KeyCode.Alpha5)) SetCameraPreset(CameraPreset.LowAngleArena);
            if (Input.GetKeyDown(KeyCode.Space)) TogglePause();

            UpdateSpectatorCamera();
        }

        public void ApplyScenarioMode(bool max600, bool restartMatch)
        {
            _is600Mode = max600;
            if (_match != null)
            {
                _match.CapMode = max600 ? ScoringCapMode.UnlimitedPerTier_Max600 : ScoringCapMode.OneSetPerTier_Max350;
            }

            if (_ais != null)
            {
                foreach (var ai in _ais)
                {
                    if (ai == null) continue;
                    ai.AiEnabled = true;
                    ai.Difficulty = AIDifficulty.Aggressive;
                    ai.UseExchangeStrategy = true;
                    ai.DemoAllSummitMode = max600;
                    var drive = ai.GetComponent<KinematicOmniDrive>();
                    if (drive != null) drive.EnableManualInput = false;
                    var mech = ai.GetComponent<RobotMechanismController>();
                    if (mech != null) mech.EnableManualInput = false;
                    var dash = ai.GetComponent<Kourobo2027Dashboard>();
                    if (dash != null) dash.ShowFullMatchHud = false;
                }
            }

            if (restartMatch && _match != null)
            {
                _match.StartMatch(true);
                if (_ais != null) foreach (var ai in _ais) if (ai != null) ai.ResetAI();
            }
        }

        public void RestartCurrentScenario()
        {
            ApplyScenarioMode(_is600Mode, restartMatch: true);
        }

        public void TogglePause()
        {
            if (_timeScale > 0.01f)
            {
                _lastNonZeroTimeScale = _timeScale;
                SetTimeScale(0f);
            }
            else
            {
                SetTimeScale(_lastNonZeroTimeScale > 0.01f ? _lastNonZeroTimeScale : 1f);
            }
        }

        public void SetTimeScale(float scale)
        {
            _timeScale = Mathf.Clamp(scale, 0f, 8f);
            if (_timeScale > 0.01f) _lastNonZeroTimeScale = _timeScale;
            Time.timeScale = _timeScale;
        }

        public void SetCameraPreset(CameraPreset preset, bool snapImmediately = false)
        {
            _camPreset = preset;
            if (snapImmediately) UpdateSpectatorCamera(snap: true);
        }

        private void UpdateSpectatorCamera(bool snap = false)
        {
            if (spectatorCamera == null) spectatorCamera = Camera.main;
            if (spectatorCamera == null) return;

            Vector3 targetPos;
            Vector3 lookAt;
            switch (_camPreset)
            {
                case CameraPreset.ExchangeZoneTag1:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-1.25f, -4.35f, 2.25f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0.05f, -2.75f, 0.20f);
                    break;
                case CameraPreset.SummitAndNoEntry:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-2.15f, -2.15f, 2.45f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0f, -0.15f, 1.35f);
                    break;
                case CameraPreset.FollowSelf:
                    if (_selfRobot != null)
                    {
                        Vector3 p = _selfRobot.transform.position;
                        targetPos = p + new Vector3(2.2f, 2.0f, -2.0f);
                        lookAt = p + Vector3.up * 0.55f;
                        break;
                    }
                    goto default;
                case CameraPreset.LowAngleArena:
                    targetPos = ROSCoordinateConverter.ROSToUnityPosition(-3.45f, -3.35f, 1.15f);
                    lookAt = ROSCoordinateConverter.ROSToUnityPosition(0.0f, -0.35f, 0.85f);
                    break;
                default:
                    targetPos = new Vector3(4.85f, 4.65f, -4.85f);
                    lookAt = new Vector3(0f, 0.35f, 0f);
                    break;
            }

            spectatorCamera.transform.position = snap
                ? targetPos
                : Vector3.Lerp(spectatorCamera.transform.position, targetPos, Time.unscaledDeltaTime * 6f);
            spectatorCamera.transform.LookAt(lookAt);
        }
    }
}
