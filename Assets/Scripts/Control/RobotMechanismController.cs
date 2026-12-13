using System.Collections.Generic;
using UnityEngine;
using ROS2;
using RobotSim.Rules;

namespace RobotSim.Control
{
    /// <summary>
    /// Modular lift + forward-reach + bucket/ball handling mechanism.
    /// Supports keyboard testing, ROS 2 topic control (/mechanism_cmd, /mechanism_state),
    /// direct C# commands from match AI / demo directors, animated clamp jaws,
    /// and physically non-overlapping carried balls inside a grabbed bucket.
    /// </summary>
    public class RobotMechanismController : MonoBehaviour
    {
        private struct CarriedBallEntry
        {
            public KouroboPropState Ball;
            public Vector3 LocalOffset;
        }

        // V-cradle pre-seated stack slots for 200mm rubber balls inside a PO-24A bucket (264mm inner dia x 290mm effective rim).
        // Slot 0 & Slot 1 are already seated against opposing inner walls (dist = 0.2006m > 0.200m) with zero inverted-pendulum roll-out.
        public static readonly Vector3[] BucketBallSlotOffsets =
        {
            new Vector3(-0.029f, 0.112f, 0.000f),
            new Vector3( 0.029f, 0.304f, 0.000f),
            new Vector3( 0.000f, 0.505f, 0.000f),
            new Vector3( 0.000f, 0.706f, 0.000f)
        };

        private const float JawOpenOffsetX = 0.165f;
        private const float JawClosedOffsetX = 0.132f;
        private const float JawAnimSpeedMps = 0.65f;

        [Header("Kinematic Links (Optional CAD/URDF Transforms)")]
        [SerializeField] private Transform liftCarriage;
        [SerializeField] private Transform armSlide;
        [SerializeField] private Transform bucketGripPoint;
        [SerializeField] private Transform ballGripPoint;
        [SerializeField] private Transform leftClampJaw;
        [SerializeField] private Transform rightClampJaw;
        [SerializeField] private Transform telescopingMast;

        [Header("Limits & Speeds")]
        [SerializeField] private float minLiftM = 0.02f;
        [SerializeField] private float maxLiftM = 1.62f;
        [SerializeField] private float liftSpeedMps = 0.58f;
        [SerializeField] private float minReachM = 0.0f;
        [SerializeField] private float maxReachM = 1.20f;
        [SerializeField] private float reachSpeedMps = 0.46f;
        [SerializeField] private float grabRadiusM = 0.85f;
        [SerializeField] private float grabMaxYDiffM = 0.45f;
        [SerializeField] private int maxHeldBalls = 4;

        [Header("Control Mode")]
        [SerializeField] private bool enableManualInput = true;
        [SerializeField] private bool enableRosControl = true;
        [SerializeField] private string rosNamespace = string.Empty;

        public float TargetLiftM { get; private set; } = 0.02f;
        public float TargetReachM { get; private set; } = 0.0f;
        public float CurrentLiftM { get; private set; } = 0.02f;
        public float CurrentReachM { get; private set; } = 0.0f;
        public float MinLiftM => minLiftM;
        public float MaxLiftM => maxLiftM;
        public float MinReachM => minReachM;
        public float MaxReachM => maxReachM;

        public KouroboPropState HeldBucket { get; private set; }
        public IReadOnlyList<KouroboPropState> HeldBalls => _heldBalls;
        public int CarriedBallsInBucketCount => _carriedBallsInBucket.Count;
        public int TotalBallsWithRobot => _heldBalls.Count + _carriedBallsInBucket.Count;
        public bool IsCarryingFullSet => HeldBucket != null && _carriedBallsInBucket.Count >= 2;
        public KouroboPropState NearestGrabbableBucket { get; private set; }
        public KouroboPropState NearestGrabbableBall { get; private set; }

        public bool EnableManualInput { get => enableManualInput; set => enableManualInput = value; }
        public bool EnableRosControl { get => enableRosControl; set => enableRosControl = value; }
        public string RosNamespace { get => rosNamespace; set => rosNamespace = value ?? string.Empty; }

        private readonly List<KouroboPropState> _heldBalls = new List<KouroboPropState>();
        private readonly List<CarriedBallEntry> _carriedBallsInBucket = new List<CarriedBallEntry>();
        private Collider[] _robotColliders;
        private KouroboRobotIdentity _identity;
        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private ISubscription<std_msgs.msg.Float64MultiArray> _cmdSub;
        private IPublisher<std_msgs.msg.Float64MultiArray> _statePub;
        private float _lastStatePubTime = -1f;
        private float _currentJawX = JawOpenOffsetX;
        private float _ballInsertProgress;
        private double[] _pendingCmd;
        private readonly object _cmdLock = new object();

        /// <summary>
        /// Visual progress (0..1) for smoothly lowering a held ball from above the bucket into its target slot.
        /// </summary>
        public void SetBallInsertProgress(float progress01)
        {
            _ballInsertProgress = Mathf.Clamp01(progress01);
        }

        public void ConfigureLinks(Transform carriage, Transform slide, Transform bucketMount, Transform ballMount)
        {
            liftCarriage = carriage;
            armSlide = slide;
            bucketGripPoint = bucketMount;
            ballGripPoint = ballMount;
        }

        public void ConfigureClampJaws(Transform leftJaw, Transform rightJaw, Transform mastExtension = null)
        {
            leftClampJaw = leftJaw;
            rightClampJaw = rightJaw;
            telescopingMast = mastExtension;
            ApplyJawTransforms();
            ApplyLinkTransforms();
        }

        private void Awake()
        {
            _identity = GetComponent<KouroboRobotIdentity>();
            ResetMechanismPose();
        }

        private void Start()
        {
            InitROS2();
        }

        private void InitROS2()
        {
            if (!enableRosControl || _node != null) return;
            _ros2Unity = FindFirstObjectByType<ROS2UnityComponent>();
            if (_ros2Unity != null && _ros2Unity.Ok())
            {
                string nsPrefix = string.IsNullOrEmpty(rosNamespace) ? string.Empty : "/" + rosNamespace.Trim('/');
                string suffix = string.IsNullOrEmpty(rosNamespace) ? "mechanism" : rosNamespace.Trim('/').Replace('/', '_');
                _node = _ros2Unity.CreateNode($"unity_mech_{suffix}");
                _cmdSub = _node.CreateSubscription<std_msgs.msg.Float64MultiArray>(nsPrefix + "/mechanism_cmd", msg =>
                {
                    if (msg.Data == null || msg.Data.Length < 2) return;
                    lock (_cmdLock)
                    {
                        _pendingCmd = (double[])msg.Data.Clone();
                    }
                });
                _statePub = _node.CreatePublisher<std_msgs.msg.Float64MultiArray>(nsPrefix + "/mechanism_state");
            }
        }

        public void ResetMechanismPose()
        {
            TargetLiftM = minLiftM;
            CurrentLiftM = minLiftM;
            TargetReachM = minReachM;
            CurrentReachM = minReachM;
            _currentJawX = JawOpenOffsetX;
            ApplyLinkTransforms();
            ApplyJawTransforms();
        }

        public void SetTargetPose(float liftM, float reachM)
        {
            TargetLiftM = Mathf.Clamp(liftM, minLiftM, maxLiftM);
            TargetReachM = Mathf.Clamp(reachM, minReachM, maxReachM);
        }

        public bool IsAtTargetPose(float toleranceM = 0.03f)
        {
            return Mathf.Abs(CurrentLiftM - TargetLiftM) <= toleranceM &&
                   Mathf.Abs(CurrentReachM - TargetReachM) <= toleranceM;
        }

        private void Update()
        {
            InitROS2();
            ProcessPendingRosCmd();
            if (enableManualInput)
            {
                RefreshGrabbableCandidates();
                HandleManualKeys();
            }

            if (_identity != null && _identity.IsEmergencyStopped) return;

            CurrentLiftM = Mathf.MoveTowards(CurrentLiftM, TargetLiftM, liftSpeedMps * Time.deltaTime);
            CurrentReachM = Mathf.MoveTowards(CurrentReachM, TargetReachM, reachSpeedMps * Time.deltaTime);
            float targetJawX = HeldBucket != null ? JawClosedOffsetX : JawOpenOffsetX;
            _currentJawX = Mathf.MoveTowards(_currentJawX, targetJawX, JawAnimSpeedMps * Time.deltaTime);

            ApplyLinkTransforms();
            ApplyJawTransforms();
            UpdateHeldPropsTransforms();

            if (_statePub != null && Time.unscaledTime - _lastStatePubTime >= 0.05f)
            {
                _lastStatePubTime = Time.unscaledTime;
                PublishState();
            }
        }

        private void LateUpdate()
        {
            UpdateHeldPropsTransforms();
        }

        private void RefreshGrabbableCandidates()
        {
            NearestGrabbableBucket = HeldBucket == null ? FindNearestPropPlanar(PropKind.Bucket, grabRadiusM, grabMaxYDiffM) : null;
            NearestGrabbableBall = TotalBallsWithRobot < maxHeldBalls ? FindNearestPropPlanar(PropKind.Ball, grabRadiusM, grabMaxYDiffM) : null;
        }

        private void ProcessPendingRosCmd()
        {
            double[] cmd = null;
            lock (_cmdLock)
            {
                if (_pendingCmd != null)
                {
                    cmd = _pendingCmd;
                    _pendingCmd = null;
                }
            }
            if (cmd == null || cmd.Length < 2) return;

            SetTargetPose((float)cmd[0], (float)cmd[1]);
            if (cmd.Length >= 3 && cmd[2] > 0.5 && HeldBucket == null) TryGrabNearestBucket();
            else if (cmd.Length >= 3 && cmd[2] < -0.5 && HeldBucket != null) ReleaseBucket();

            if (cmd.Length >= 4 && cmd[3] > 0.5) TryGrabNearestBall();
            if (cmd.Length >= 5 && cmd[4] > 0.5) DepositHeldBalls();
        }

        private void HandleManualKeys()
        {
            if (Input.GetKey(KeyCode.U)) TargetLiftM = Mathf.Clamp(TargetLiftM + liftSpeedMps * Time.deltaTime, minLiftM, maxLiftM);
            if (Input.GetKey(KeyCode.J)) TargetLiftM = Mathf.Clamp(TargetLiftM - liftSpeedMps * Time.deltaTime, minLiftM, maxLiftM);
            if (Input.GetKey(KeyCode.I)) TargetReachM = Mathf.Clamp(TargetReachM + reachSpeedMps * Time.deltaTime, minReachM, maxReachM);
            if (Input.GetKey(KeyCode.K)) TargetReachM = Mathf.Clamp(TargetReachM - reachSpeedMps * Time.deltaTime, minReachM, maxReachM);

            // Tier presets (Shift+1..3 or F1..F3? Keep 1..3/0 only when not conflicting with camera keys; Dashboard uses Alpha5..8 or buttons)
            if (Input.GetKeyDown(KeyCode.Alpha1)) SetTargetPose(0.05f, 0.25f);
            if (Input.GetKeyDown(KeyCode.Alpha2)) SetTargetPose(0.64f, 0.35f);
            if (Input.GetKeyDown(KeyCode.Alpha3)) SetTargetPose(1.56f, 0.55f);
            if (Input.GetKeyDown(KeyCode.Alpha0)) SetTargetPose(minLiftM, minReachM);

            if (Input.GetKeyDown(KeyCode.F) || Input.GetKeyDown(KeyCode.Space))
            {
                if (HeldBucket == null) TryGrabNearestBucket();
                else ReleaseBucket();
            }
            if (Input.GetKeyDown(KeyCode.G)) TryGrabNearestBall();
            if (Input.GetKeyDown(KeyCode.V)) DepositHeldBalls();
        }

        private void ApplyLinkTransforms()
        {
            if (liftCarriage != null)
            {
                Vector3 lp = liftCarriage.localPosition;
                lp.y = CurrentLiftM;
                liftCarriage.localPosition = lp;
            }
            if (armSlide != null)
            {
                Vector3 ap = armSlide.localPosition;
                ap.z = CurrentReachM;
                armSlide.localPosition = ap;
            }
            if (telescopingMast != null)
            {
                float topY = Mathf.Max(0.64f, CurrentLiftM + 0.14f);
                float baseY = 0.20f;
                float h = Mathf.Max(0.20f, topY - baseY);
                Vector3 mp = telescopingMast.localPosition;
                mp.y = baseY + h * 0.5f;
                telescopingMast.localPosition = mp;
                Vector3 ms = telescopingMast.localScale;
                ms.y = h;
                telescopingMast.localScale = ms;
            }
        }

        private void ApplyJawTransforms()
        {
            if (leftClampJaw != null)
            {
                Vector3 p = leftClampJaw.localPosition;
                p.x = -_currentJawX;
                leftClampJaw.localPosition = p;
            }
            if (rightClampJaw != null)
            {
                Vector3 p = rightClampJaw.localPosition;
                p.x = _currentJawX;
                rightClampJaw.localPosition = p;
            }
        }

        private Vector3 GetHandWorldPosition()
        {
            if (bucketGripPoint != null) return bucketGripPoint.position;
            return transform.position + transform.forward * (0.45f + CurrentReachM) + Vector3.up * (CurrentLiftM + 0.1f);
        }

        public static Vector3 GetBucketSlotLocalOffset(int slotIndex)
        {
            if (slotIndex >= 0 && slotIndex < BucketBallSlotOffsets.Length)
                return BucketBallSlotOffsets[slotIndex];
            return new Vector3(0f, 0.118f + 0.204f * slotIndex, 0f);
        }

        public bool TryGrabNearestBucket()
        {
            KouroboPropState best = FindNearestPropPlanar(PropKind.Bucket, grabRadiusM, grabMaxYDiffM);
            return best != null && GrabBucket(best);
        }

        private KouroboRobotIdentity EnsureIdentity()
        {
            if (_identity == null) _identity = GetComponent<KouroboRobotIdentity>();
            return _identity;
        }

        private void SetIgnoreRobotCollisions(KouroboPropState prop, bool ignore)
        {
            if (prop == null) return;
            if (_robotColliders == null || _robotColliders.Length == 0)
            {
                _robotColliders = GetComponentsInChildren<Collider>(true);
            }
            var propCols = prop.GetComponentsInChildren<Collider>(true);
            for (int i = 0; i < _robotColliders.Length; i++)
            {
                var rc = _robotColliders[i];
                if (rc == null || !rc.enabled) continue;
                for (int j = 0; j < propCols.Length; j++)
                {
                    var pc = propCols[j];
                    if (pc == null || !pc.enabled) continue;
                    Physics.IgnoreCollision(rc, pc, ignore);
                }
            }
        }

        public bool GrabBucket(KouroboPropState bucket)
        {
            var id = EnsureIdentity();
            if (bucket == null || bucket.kind != PropKind.Bucket || HeldBucket != null) return false;
            if (bucket.IsHeldByRobot && bucket.HolderRobot != gameObject) return false;
            if (id != null && bucket.originTag != id.tagTeam) return false;

            // Detect any balls already resting inside this bucket BEFORE making it kinematic and moving it
            List<KouroboPropState> insideBalls = bucket.FindContainedBalls(ignoreHeldByOther: true);

            HeldBucket = bucket;
            SetIgnoreRobotCollisions(bucket, true);
            SetPropKinematic(bucket, true);
            TagTeam rTag = id != null ? id.tagTeam : bucket.originTag;
            FieldSide rSide = id != null ? id.fieldSide : bucket.originSide;
            bucket.SetHeld(true, gameObject, rTag, rSide);

            _carriedBallsInBucket.Clear();
            // Sort bottom-to-top so lower ball maps to Slot 0 and upper ball maps to Slot 1
            insideBalls.Sort((a, b) => a.transform.position.y.CompareTo(b.transform.position.y));
            for (int i = 0; i < insideBalls.Count; i++)
            {
                var ball = insideBalls[i];
                if (ball == null) continue;
                if (id != null && ball.originTag != id.tagTeam) continue;
                _heldBalls.Remove(ball);

                SetIgnoreRobotCollisions(ball, true);
                SetPropKinematic(ball, true);
                ball.SetHeld(true, gameObject, rTag, rSide);
                _carriedBallsInBucket.Add(new CarriedBallEntry
                {
                    Ball = ball,
                    LocalOffset = GetBucketSlotLocalOffset(_carriedBallsInBucket.Count)
                });
            }

            UpdateHeldPropsTransforms();
            return true;
        }

        public List<KouroboPropState> GetCarriedBallsSnapshot()
        {
            var list = new List<KouroboPropState>(_carriedBallsInBucket.Count);
            for (int i = 0; i < _carriedBallsInBucket.Count; i++)
            {
                if (_carriedBallsInBucket[i].Ball != null) list.Add(_carriedBallsInBucket[i].Ball);
            }
            return list;
        }

        public void MarkBucketAndCarriedBallsExchangeState(bool enteredExchange, bool markExchangedDirect = false)
        {
            if (HeldBucket != null)
            {
                if (markExchangedDirect) HeldBucket.MarkExchangedDirect(true);
                else if (enteredExchange) HeldBucket.MarkEnteredExchangeZone();
            }
            for (int i = 0; i < _carriedBallsInBucket.Count; i++)
            {
                var b = _carriedBallsInBucket[i].Ball;
                if (b == null) continue;
                if (markExchangedDirect) b.MarkExchangedDirect(true);
                else if (enteredExchange) b.MarkEnteredExchangeZone();
            }
        }

        public void ReleaseBucket(Vector3? snapWorldPos = null)
        {
            if (HeldBucket == null) return;
            var bucket = HeldBucket;
            HeldBucket = null;

            if (snapWorldPos.HasValue)
            {
                bucket.transform.SetPositionAndRotation(snapWorldPos.Value, Quaternion.identity);
            }
            else
            {
                // Keep bucket level on release so balls do not tip out
                Vector3 euler = bucket.transform.eulerAngles;
                bucket.transform.rotation = Quaternion.Euler(0f, euler.y, 0f);
            }

            SetPropKinematic(bucket, false);
            SetIgnoreRobotCollisions(bucket, false);
            bucket.SetHeld(false, null, bucket.originTag, bucket.originSide);

            // Release all balls carried inside the bucket at clean non-overlapping slot positions with settled velocities
            for (int i = 0; i < _carriedBallsInBucket.Count; i++)
            {
                var entry = _carriedBallsInBucket[i];
                if (entry.Ball == null) continue;
                Vector3 worldPos = bucket.transform.TransformPoint(entry.LocalOffset);
                entry.Ball.transform.SetPositionAndRotation(worldPos, Quaternion.identity);
                SetPropKinematic(entry.Ball, false);
                SetIgnoreRobotCollisions(entry.Ball, false);
                var rbBall = entry.Ball.GetComponent<Rigidbody>();
                if (rbBall != null)
                {
                    rbBall.linearVelocity = Vector3.zero;
                    rbBall.angularVelocity = Vector3.zero;
                }
                entry.Ball.SetHeld(false, null, entry.Ball.originTag, entry.Ball.originSide);
            }
            _carriedBallsInBucket.Clear();
            _ballInsertProgress = 0f;
        }

        public bool TryGrabNearestBall()
        {
            if (TotalBallsWithRobot >= maxHeldBalls) return false;
            KouroboPropState best = FindNearestPropPlanar(PropKind.Ball, grabRadiusM, grabMaxYDiffM);
            return best != null && GrabBall(best);
        }

        public bool GrabBall(KouroboPropState ball)
        {
            var id = EnsureIdentity();
            if (ball == null || ball.kind != PropKind.Ball || TotalBallsWithRobot >= maxHeldBalls) return false;
            if (_heldBalls.Contains(ball) || IsBallCarriedInBucket(ball)) return false;
            if (ball.IsHeldByRobot && ball.HolderRobot != gameObject) return false;
            if (id != null && ball.originTag != id.tagTeam) return false;

            _heldBalls.Add(ball);
            SetIgnoreRobotCollisions(ball, true);
            SetPropKinematic(ball, true);
            ball.SetHeld(true, gameObject,
                id != null ? id.tagTeam : ball.originTag,
                id != null ? id.fieldSide : ball.originSide);
            UpdateHeldPropsTransforms();
            return true;
        }

        /// <summary>
        /// Deposits all held balls cleanly into the held bucket (so they travel inside it),
        /// nearest friendly bucket, or directly under the ball grip using non-overlapping slots.
        /// </summary>
        public void DepositHeldBalls(KouroboPropState targetBucket = null)
        {
            if (_heldBalls.Count == 0) return;

            if (targetBucket == null) targetBucket = HeldBucket;
            if (targetBucket == null) targetBucket = FindNearestPropPlanar(PropKind.Bucket, 0.95f, 0.55f, allowHeld: false);

            // Case 1: Depositing into our own currently held bucket -> lock cleanly into carried slots
            if (targetBucket != null && targetBucket == HeldBucket)
            {
                for (int i = 0; i < _heldBalls.Count; i++)
                {
                    var ball = _heldBalls[i];
                    if (ball == null) continue;
                    int slotIdx = _carriedBallsInBucket.Count;
                    _carriedBallsInBucket.Add(new CarriedBallEntry
                    {
                        Ball = ball,
                        LocalOffset = GetBucketSlotLocalOffset(slotIdx)
                    });
                }
                _heldBalls.Clear();
                _ballInsertProgress = 0f;
                UpdateHeldPropsTransforms();
                return;
            }

            // Case 2: Depositing into an external resting bucket -> count already-inside balls so slots never overlap
            int baseSlot = targetBucket != null ? targetBucket.FindContainedBalls(ignoreHeldByOther: false).Count : 0;

            for (int i = 0; i < _heldBalls.Count; i++)
            {
                var ball = _heldBalls[i];
                if (ball == null) continue;

                Vector3 dropPos;
                if (targetBucket != null)
                {
                    Vector3 slotLocal = GetBucketSlotLocalOffset(baseSlot + i);
                    dropPos = targetBucket.transform.TransformPoint(slotLocal);
                }
                else
                {
                    dropPos = (ballGripPoint != null ? ballGripPoint.position : GetHandWorldPosition()) + Vector3.up * (0.21f * i);
                }

                ball.transform.SetPositionAndRotation(dropPos, Quaternion.identity);
                SetPropKinematic(ball, false);
                SetIgnoreRobotCollisions(ball, false);
                ball.SetHeld(false, null, ball.originTag, ball.originSide);
            }
            _heldBalls.Clear();
        }

        public List<KouroboPropState> ReleaseAllHeldProps()
        {
            var released = new List<KouroboPropState>();
            if (HeldBucket != null)
            {
                released.Add(HeldBucket);
                for (int i = 0; i < _carriedBallsInBucket.Count; i++)
                {
                    if (_carriedBallsInBucket[i].Ball != null) released.Add(_carriedBallsInBucket[i].Ball);
                }
                ReleaseBucket();
            }
            for (int i = 0; i < _heldBalls.Count; i++)
            {
                var ball = _heldBalls[i];
                if (ball == null) continue;
                released.Add(ball);
                SetPropKinematic(ball, false);
                SetIgnoreRobotCollisions(ball, false);
                ball.SetHeld(false, null, ball.originTag, ball.originSide);
            }
            _heldBalls.Clear();
            return released;
        }

        private bool IsBallCarriedInBucket(KouroboPropState ball)
        {
            for (int i = 0; i < _carriedBallsInBucket.Count; i++)
            {
                if (_carriedBallsInBucket[i].Ball == ball) return true;
            }
            return false;
        }

        private KouroboPropState FindNearestPropPlanar(PropKind kind, float maxXzDist, float maxYDiff, bool allowHeld = false)
        {
            Vector3 hand = GetHandWorldPosition();
            var all = FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None);
            KouroboPropState best = null;
            float bestScore = float.MaxValue;

            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != kind) continue;
                if (!allowHeld && p.IsHeldByRobot) continue;
                if (_identity != null && p.originTag != _identity.tagTeam) continue;

                Vector3 diff = p.transform.position - hand;
                float dy = Mathf.Abs(diff.y);
                if (dy > maxYDiff) continue;
                float xz = Mathf.Sqrt(diff.x * diff.x + diff.z * diff.z);
                if (xz > maxXzDist) continue;

                float score = xz + dy * 0.35f;
                if (score < bestScore)
                {
                    bestScore = score;
                    best = p;
                }
            }
            return best;
        }

        private void UpdateHeldPropsTransforms()
        {
            if (HeldBucket != null)
            {
                Vector3 pos = bucketGripPoint != null ? bucketGripPoint.position : GetHandWorldPosition();
                HeldBucket.transform.SetPositionAndRotation(pos, transform.rotation);

                for (int i = 0; i < _carriedBallsInBucket.Count; i++)
                {
                    var entry = _carriedBallsInBucket[i];
                    if (entry.Ball == null) continue;
                    Vector3 worldPos = HeldBucket.transform.TransformPoint(entry.LocalOffset);
                    entry.Ball.transform.SetPositionAndRotation(worldPos, HeldBucket.transform.rotation);
                }
            }

            for (int i = 0; i < _heldBalls.Count; i++)
            {
                var ball = _heldBalls[i];
                if (ball == null) continue;
                Vector3 basePos = ballGripPoint != null ? ballGripPoint.position : (GetHandWorldPosition() + Vector3.up * 0.24f);
                Vector3 hoverPos = basePos + Vector3.up * 0.22f + transform.right * ((i % 2 == 0 ? -1f : 1f) * 0.08f);
                if (HeldBucket != null && _ballInsertProgress > 0.001f)
                {
                    Vector3 slotWorld = HeldBucket.transform.TransformPoint(GetBucketSlotLocalOffset(_carriedBallsInBucket.Count + i));
                    Vector3 arcPos = Vector3.Lerp(hoverPos, slotWorld, _ballInsertProgress);
                    ball.transform.SetPositionAndRotation(arcPos, HeldBucket.transform.rotation);
                }
                else
                {
                    Vector3 offset = transform.right * ((i % 2 == 0 ? -1f : 1f) * 0.11f) + Vector3.up * (0.21f * (i / 2));
                    ball.transform.SetPositionAndRotation(basePos + offset, transform.rotation);
                }
            }
        }

        private static void SetPropKinematic(KouroboPropState prop, bool isKinematic)
        {
            var rb = prop.GetComponent<Rigidbody>();
            if (rb == null) return;
            if (isKinematic)
            {
                rb.linearVelocity = Vector3.zero;
                rb.angularVelocity = Vector3.zero;
                rb.isKinematic = true;
            }
            else
            {
                rb.isKinematic = false;
                rb.linearVelocity = Vector3.zero;
                rb.angularVelocity = Vector3.zero;
                rb.WakeUp();
            }
        }

        private void PublishState()
        {
            if (_statePub == null) return;
            var msg = new std_msgs.msg.Float64MultiArray
            {
                Data = new double[]
                {
                    CurrentLiftM,
                    CurrentReachM,
                    HeldBucket != null ? 1.0 : 0.0,
                    TotalBallsWithRobot
                }
            };
            _statePub.Publish(msg);
        }
    }
}
