using UnityEngine;
using RobotSim.Control;
using RobotSim.Core;

namespace RobotSim.UI
{
    /// <summary>
    /// Lightweight runtime HUD for Kourobo 2027 "Mt. Fuji Climbing" simulation.
    /// Displays robot pose in ROS REP-103 coordinates, velocity, no-entry zone alerts, and controls.
    /// </summary>
    public class Kourobo2027Dashboard : MonoBehaviour
    {
        [Header("Spawn Reset")]
        [SerializeField] private Vector3 initialPositionUnity = new Vector3(2.80f, 0.02f, -2.75f);
        [SerializeField] private Quaternion initialRotationUnity = Quaternion.Euler(0f, -90f, 0f);

        private Rigidbody _rb;
        private bool _inNoEntryZone;

        // No-entry zones in ROS coordinates (meters), matching config/kourobo2027_map.json
        private static readonly Rect NoEntryTag1Ros = Rect.MinMaxRect(-0.648f, -0.925f, 0.648f, -0.465f);
        private static readonly Rect NoEntryTag2Ros = Rect.MinMaxRect(-0.648f, 0.465f, 0.648f, 0.925f);

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.R))
            {
                ResetRobotPose();
            }

            Vector3 rosPos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            Vector2 p2d = new Vector2(rosPos.x, rosPos.y);
            _inNoEntryZone = NoEntryTag1Ros.Contains(p2d) || NoEntryTag2Ros.Contains(p2d);
        }

        public void ResetRobotPose()
        {
            if (_rb != null)
            {
                _rb.linearVelocity = Vector3.zero;
                _rb.angularVelocity = Vector3.zero;
                _rb.position = initialPositionUnity;
                _rb.rotation = initialRotationUnity;
            }
            transform.SetPositionAndRotation(initialPositionUnity, initialRotationUnity);
        }

        private void OnGUI()
        {
            Vector3 rosPos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            float yawRad = KinematicOmniDrive.SharedRobotYawRad;
            Vector3 rosVel = ROSCoordinateConverter.UnityToROSVelocity(KinematicOmniDrive.SharedLinearVelocityWorld);

            GUILayout.BeginArea(new Rect(14, 14, 380, 220), GUI.skin.box);
            GUILayout.Label("<b>Kourobo 2027 Sim (Mt. Fuji Climbing)</b>");
            GUILayout.Label($"ROS Pose (map): x={rosPos.x:F2} m, y={rosPos.y:F2} m, yaw={yawRad * Mathf.Rad2Deg:F1} deg");
            GUILayout.Label($"ROS Vel  (world): vx={rosVel.x:F2}, vy={rosVel.y:F2} m/s");
            GUILayout.Label("Controls: [W/A/S/D] Move  [Q/E] Rotate  [R] Reset");
            GUILayout.Label("ROS 2 Topics: /cmd_vel, /livox/lidar, /livox/imu, /camera/*");

            if (_inNoEntryZone)
            {
                GUIStyle warnStyle = new GUIStyle(GUI.skin.label);
                warnStyle.normal.textColor = Color.yellow;
                warnStyle.fontStyle = FontStyle.Bold;
                GUILayout.Label("WARNING: Robot inside NO-ENTRY ZONE (Forced Retry)!", warnStyle);
            }

            if (GUILayout.Button("Reset to Start Zone (R)"))
            {
                ResetRobotPose();
            }
            GUILayout.EndArea();
        }
    }
}
