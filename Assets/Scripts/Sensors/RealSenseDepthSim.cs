using System;
using System.Diagnostics;
using Unity.Collections;
using UnityEngine;
using ROS2;
using Debug = UnityEngine.Debug;

namespace RobotSim.Sensors
{
    [RequireComponent(typeof(Camera))]
    public class RealSenseDepthSim : MonoBehaviour
    {
        [Header("Camera Specs")]
        [SerializeField] private int width = 640;
        [SerializeField] private int height = 480;
        [SerializeField] private float frameRate = 30.0f;
        [SerializeField] private string frameId = "camera_depth_optical_frame";

        private Camera _cam;
        private RenderTexture _rtColor;
        private RenderTexture _rtDepth;
        private Texture2D _texColor;
        private Texture2D _texDepth;

        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private IPublisher<sensor_msgs.msg.Image> _colorPub;
        private IPublisher<sensor_msgs.msg.Image> _depthPub;
        private IPublisher<sensor_msgs.msg.CameraInfo> _infoPub;
        private IPublisher<sensor_msgs.msg.CameraInfo> _colorInfoPub;

        private Material _depthMaterial;
        private SensorDepthRenderer _depthRenderer;
        private byte[] _baseRgb;
        private ushort[] _baseDepthMm;
        private byte[] _outRgb;
        private byte[] _outDepthBytes;
        private readonly object _frameLock = new object();

        private float _fx;
        private float _fy;
        private float _cx;
        private float _cy;

        private Stopwatch _pubWatch;
        private double _lastPubSec = 0.0;
        private bool _executableRegistered = false;

        private void Awake()
        {
            _cam = GetComponent<Camera>();
            _cam.enabled = false;

            _rtColor = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
            _rtDepth = new RenderTexture(width, height, 24, RenderTextureFormat.RFloat);
            _texColor = new Texture2D(width, height, TextureFormat.RGB24, false);
            _texDepth = new Texture2D(width, height, TextureFormat.RFloat, false);

            Shader depthShader = Shader.Find("Hidden/RealSenseLinearDepth");
            if (depthShader != null)
                _depthMaterial = new Material(depthShader) { hideFlags = HideFlags.HideAndDontSave };
            else
                Debug.LogError("[RealSenseDepthSim] Shader Hidden/RealSenseLinearDepth not found; depth images stay empty.");
            _depthRenderer = new SensorDepthRenderer("RealSense D435i depth");
            _baseRgb = new byte[width * height * 3];
            _baseDepthMm = new ushort[width * height];
            _outRgb = new byte[width * height * 3];
            _outDepthBytes = new byte[width * height * 2];

            float vFovRad = _cam.fieldOfView * Mathf.Deg2Rad;
            _fy = (height * 0.5f) / Mathf.Tan(vFovRad * 0.5f);
            _fx = _fy;
            _cx = width * 0.5f;
            _cy = height * 0.5f;

            _pubWatch = Stopwatch.StartNew();
        }

        private void Start()
        {
            CaptureFromUnityCamera();
            InitROS2();
        }

        private void OnDestroy()
        {
            if (_ros2Unity != null && _executableRegistered)
            {
                _ros2Unity.UnregisterExecutable(OnBackgroundTick);
                _executableRegistered = false;
            }
            if (_rtColor != null) _rtColor.Release();
            if (_rtDepth != null) _rtDepth.Release();
            _depthRenderer?.Dispose();
            if (_depthMaterial != null)
            {
                if (Application.isPlaying) Destroy(_depthMaterial);
                else DestroyImmediate(_depthMaterial);
            }
        }

        private void InitROS2()
        {
            _ros2Unity = FindFirstObjectByType<ROS2UnityComponent>();
            if (_ros2Unity != null && _ros2Unity.Ok() && _node == null)
            {
                _node = _ros2Unity.CreateNode("realsense_sim");
                _colorPub = _node.CreatePublisher<sensor_msgs.msg.Image>("/camera/camera/color/image_raw");
                _depthPub = _node.CreatePublisher<sensor_msgs.msg.Image>("/camera/camera/depth/image_rect_raw");
                _infoPub = _node.CreatePublisher<sensor_msgs.msg.CameraInfo>("/camera/camera/depth/camera_info");
                _colorInfoPub = _node.CreatePublisher<sensor_msgs.msg.CameraInfo>("/camera/camera/color/camera_info");
                if (!_executableRegistered)
                {
                    _ros2Unity.RegisterExecutable(OnBackgroundTick);
                    _executableRegistered = true;
                }
                Debug.Log("[RealSenseDepthSim] ROS2 Publishers initialized for RealSense color & depth (16UC1)");
            }
        }

        private void Update()
        {
            if (_ros2Unity != null && _ros2Unity.Ok() && _node == null)
            {
                InitROS2();
            }

            CaptureFromUnityCamera();
        }

        private void CaptureFromUnityCamera()
        {
            _cam.clearFlags = CameraClearFlags.Skybox;
            _cam.targetTexture = _rtColor;
            _cam.Render();
            _cam.targetTexture = null;
            RenderTexture.active = _rtColor;
            _texColor.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);

            // Linear eye depth in meters for the same view and culling mask. It is drawn
            // outside the camera, so it does not depend on the render pipeline; 0 = no return.
            if (_depthMaterial != null)
            {
                _depthRenderer.CollectRenderers(_cam.cullingMask);
                _depthRenderer.Render(_rtDepth, _depthMaterial, _cam.worldToCameraMatrix,
                    Matrix4x4.Perspective(_cam.fieldOfView, (float)width / height, _cam.nearClipPlane, _cam.farClipPlane));
                RenderTexture.active = _rtDepth;
            }
            else
            {
                RenderTexture.active = _rtDepth;
                GL.Clear(true, true, Color.clear);
            }
            _texDepth.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
            RenderTexture.active = null;

            NativeArray<byte> rawRgb = _texColor.GetRawTextureData<byte>();
            NativeArray<float> rawDepthMeters = _texDepth.GetRawTextureData<float>();
            int rowBytes = width * 3;

            lock (_frameLock)
            {
                for (int y = 0; y < height; y++)
                {
                    int srcRow = (height - 1 - y);
                    NativeArray<byte>.Copy(rawRgb, srcRow * rowBytes, _baseRgb, y * rowBytes, rowBytes);

                    int srcDepthOffset = srcRow * width;
                    int dstDepthOffset = y * width;
                    for (int x = 0; x < width; x++)
                    {
                        float dMeters = rawDepthMeters[srcDepthOffset + x];
                        ushort depthMm = 0;
                        if (dMeters > 0.1f && dMeters < 20.0f)
                        {
                            int mm = Mathf.RoundToInt(dMeters * 1000.0f);
                            depthMm = (ushort)Mathf.Clamp(mm, 0, 65535);
                        }
                        _baseDepthMm[dstDepthOffset + x] = depthMm;
                    }
                }
            }
        }

        private void OnBackgroundTick()
        {
            if (_colorPub == null || _depthPub == null || _infoPub == null || _colorInfoPub == null) return;

            double simNow = LivoxMid360Sim.CurrentSimTimeSec;
            if (simNow <= 0.0)
            {
                double wallNow = _pubWatch.Elapsed.TotalSeconds;
                if (wallNow - _lastPubSec < 1.0 / frameRate) return;
                _lastPubSec = wallNow;
            }
            else
            {
                if (simNow - _lastPubSec < 1.0 / frameRate) return;
                _lastPubSec = simNow;
            }

            LivoxMid360Sim.GetSimTime(out int sec, out uint nanosec);

            lock (_frameLock)
            {
                Buffer.BlockCopy(_baseRgb, 0, _outRgb, 0, _baseRgb.Length);
                for (int i = 0; i < _baseDepthMm.Length; i++)
                {
                    ushort mm = _baseDepthMm[i];
                    int bIdx = i * 2;
                    _outDepthBytes[bIdx] = (byte)(mm & 0xFF);
                    _outDepthBytes[bIdx + 1] = (byte)((mm >> 8) & 0xFF);
                }
            }

            sensor_msgs.msg.Image colorMsg = new sensor_msgs.msg.Image();
            colorMsg.Header.Frame_id = frameId;
            colorMsg.Header.Stamp.Sec = sec;
            colorMsg.Header.Stamp.Nanosec = nanosec;
            colorMsg.Width = (uint)width;
            colorMsg.Height = (uint)height;
            colorMsg.Encoding = "rgb8";
            colorMsg.Is_bigendian = 0;
            colorMsg.Step = (uint)(width * 3);
            colorMsg.Data = _outRgb;
            _colorPub.Publish(colorMsg);

            sensor_msgs.msg.Image depthMsg = new sensor_msgs.msg.Image();
            depthMsg.Header.Frame_id = frameId;
            depthMsg.Header.Stamp.Sec = sec;
            depthMsg.Header.Stamp.Nanosec = nanosec;
            depthMsg.Width = (uint)width;
            depthMsg.Height = (uint)height;
            depthMsg.Encoding = "16UC1";
            depthMsg.Is_bigendian = 0;
            depthMsg.Step = (uint)(width * 2);
            depthMsg.Data = _outDepthBytes;
            _depthPub.Publish(depthMsg);

            sensor_msgs.msg.CameraInfo infoMsg = new sensor_msgs.msg.CameraInfo();
            infoMsg.Header.Frame_id = frameId;
            infoMsg.Header.Stamp.Sec = sec;
            infoMsg.Header.Stamp.Nanosec = nanosec;
            infoMsg.Width = (uint)width;
            infoMsg.Height = (uint)height;
            infoMsg.Distortion_model = "plumb_bob";

            double[] kArr = new double[] { _fx, 0, _cx, 0, _fy, _cy, 0, 0, 1 };
            Array.Copy(kArr, infoMsg.K, 9);
            double[] pArr = new double[] { _fx, 0, _cx, 0, 0, _fy, _cy, 0, 0, 0, 1, 0 };
            Array.Copy(pArr, infoMsg.P, 12);
            _infoPub.Publish(infoMsg);
            _colorInfoPub.Publish(infoMsg);
        }
    }
}
