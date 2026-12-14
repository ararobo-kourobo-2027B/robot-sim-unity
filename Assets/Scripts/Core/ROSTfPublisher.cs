using System;
using System.Collections.Generic;
using UnityEngine;
using ROS2;
using RobotSim.Sensors;

namespace RobotSim.Core
{
    /// <summary>
    /// Publishes sensor extrinsics (base_link -> livox_frame, base_link -> camera_depth_optical_frame)
    /// derived directly from Unity child Transforms so ROS 2 TF always matches simulator geometry.
    /// </summary>
    public class ROSTfPublisher : MonoBehaviour
    {
        [Serializable]
        public struct SensorTransformEntry
        {
            public string childFrameId;
            public Transform targetTransform;
            public bool isOpticalCamera;
        }

        [SerializeField] private string parentFrameId = "base_link";
        [SerializeField] private float publishRateHz = 20f;
        [SerializeField] private List<SensorTransformEntry> entries = new List<SensorTransformEntry>();

        private static readonly Quaternion OpticalFrameOffsetRos = new Quaternion(-0.5f, 0.5f, -0.5f, 0.5f);

        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private IPublisher<tf2_msgs.msg.TFMessage> _tfPub;
        private readonly object _lock = new object();
        private tf2_msgs.msg.TFMessage _cachedMsg;
        private double _lastPubSec = -1.0;
        private bool _registered;

        public void ConfigureEntries(string parentFrame, IEnumerable<SensorTransformEntry> initialEntries)
        {
            parentFrameId = string.IsNullOrEmpty(parentFrame) ? "base_link" : parentFrame;
            entries.Clear();
            if (initialEntries != null) entries.AddRange(initialEntries);
        }

        private void Start()
        {
            AutoDiscoverIfEmpty();
            // ROS 2 first: message types load their native libraries from the plugin
            // folder that ROS2ForUnity sets up when it starts.
            InitROS2();
            RefreshCachedTransforms();
        }

        private void OnDestroy()
        {
            if (_ros2Unity != null && _registered)
            {
                _ros2Unity.UnregisterExecutable(OnBackgroundTick);
                _registered = false;
            }
        }

        private void AutoDiscoverIfEmpty()
        {
            if (entries.Count > 0) return;

            var lidar = GetComponentInChildren<LivoxMid360Sim>();
            if (lidar != null)
            {
                entries.Add(new SensorTransformEntry
                {
                    childFrameId = "livox_frame",
                    targetTransform = lidar.transform,
                    isOpticalCamera = false
                });
            }

            var rs = GetComponentInChildren<RealSenseDepthSim>();
            if (rs != null)
            {
                entries.Add(new SensorTransformEntry
                {
                    childFrameId = "camera_depth_optical_frame",
                    targetTransform = rs.transform,
                    isOpticalCamera = true
                });
            }
        }

        private void InitROS2()
        {
            if (_node != null) return;
            _ros2Unity = FindAnyObjectByType<ROS2UnityComponent>();
            if (_ros2Unity != null && _ros2Unity.Ok())
            {
                _node = _ros2Unity.CreateNode($"tf_pub_{gameObject.name.ToLowerInvariant().Replace(' ', '_')}");
                _tfPub = _node.CreatePublisher<tf2_msgs.msg.TFMessage>("/tf");
                if (!_registered)
                {
                    _ros2Unity.RegisterExecutable(OnBackgroundTick);
                    _registered = true;
                }
            }
        }

        private void Update()
        {
            if (_node == null) InitROS2();
            RefreshCachedTransforms();
        }

        private void RefreshCachedTransforms()
        {
            // Without a publisher (ROS 2 offline) there is nothing to send.
            if (entries.Count == 0 || _tfPub == null) return;

            var list = new List<geometry_msgs.msg.TransformStamped>(entries.Count);
            foreach (var e in entries)
            {
                if (e.targetTransform == null || string.IsNullOrEmpty(e.childFrameId)) continue;

                Vector3 relPosUnity = transform.InverseTransformPoint(e.targetTransform.position);
                Quaternion relRotUnity = Quaternion.Inverse(transform.rotation) * e.targetTransform.rotation;

                Vector3 rosPos = Transformations.Unity2Ros(relPosUnity);
                Quaternion rosRot = Transformations.Unity2Ros(relRotUnity);
                if (e.isOpticalCamera)
                {
                    rosRot = rosRot * OpticalFrameOffsetRos;
                }

                var ts = new geometry_msgs.msg.TransformStamped();
                ts.Header.Frame_id = parentFrameId;
                ts.Child_frame_id = e.childFrameId;
                ts.Transform.Translation.X = rosPos.x;
                ts.Transform.Translation.Y = rosPos.y;
                ts.Transform.Translation.Z = rosPos.z;
                ts.Transform.Rotation.X = rosRot.x;
                ts.Transform.Rotation.Y = rosRot.y;
                ts.Transform.Rotation.Z = rosRot.z;
                ts.Transform.Rotation.W = rosRot.w;
                list.Add(ts);
            }

            if (list.Count == 0) return;

            var msg = new tf2_msgs.msg.TFMessage { Transforms = list.ToArray() };
            lock (_lock)
            {
                _cachedMsg = msg;
            }
        }

        private void OnBackgroundTick()
        {
            if (_tfPub == null) return;

            double simNow = LivoxMid360Sim.CurrentSimTimeSec;
            double interval = 1.0 / Mathf.Max(1f, publishRateHz);
            if (_lastPubSec >= 0.0 && simNow - _lastPubSec < interval) return;
            _lastPubSec = simNow;

            LivoxMid360Sim.GetSimTime(out int sec, out uint nanosec);
            tf2_msgs.msg.TFMessage toSend;
            lock (_lock)
            {
                if (_cachedMsg == null || _cachedMsg.Transforms == null) return;
                toSend = _cachedMsg;
                for (int i = 0; i < toSend.Transforms.Length; i++)
                {
                    toSend.Transforms[i].Header.Stamp.Sec = sec;
                    toSend.Transforms[i].Header.Stamp.Nanosec = nanosec;
                }
            }
            _tfPub.Publish(toSend);
        }
    }
}
