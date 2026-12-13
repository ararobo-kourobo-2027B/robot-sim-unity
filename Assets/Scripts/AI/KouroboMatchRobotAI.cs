using System.Collections.Generic;
using UnityEngine;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.AI
{
    public enum AIDifficulty
    {
        Passive = 0,
        Standard = 1,
        Aggressive = 2
    }

    public enum AIState
    {
        Idle = 0,
        FetchBucket = 1,
        FetchBall = 2,
        MoveToExchange = 3,
        DropForExchange = 4,
        WaitPartnerExchange = 5,
        PickupExchangedBucket = 6,
        PickupExchangedBall = 7,
        ApproachMountain = 8,
        ExtendAndPlace = 9,
        RetractArm = 10,
        LoadBallIntoBucket = 11
    }

    /// <summary>
    /// Autonomous match-playing FSM for tagmate and opponent robots.
    /// Executes storage collection (bucket + 2 balls nested inside) -> exchange zone handoff (x5) ->
    /// mountain placement over no-entry zone while respecting team boundaries and no-entry ground rules.
    /// </summary>
    [RequireComponent(typeof(KinematicOmniDrive))]
    [RequireComponent(typeof(RobotMechanismController))]
    [RequireComponent(typeof(KouroboRobotIdentity))]
    public class KouroboMatchRobotAI : MonoBehaviour
    {
        [Header("AI Behavior")]
        [SerializeField] private bool aiEnabled = true;
        [SerializeField] private AIDifficulty difficulty = AIDifficulty.Standard;
        [SerializeField] private bool useExchangeStrategy = true;
        [SerializeField] private bool demoAllSummitMode = true;

        public bool AiEnabled
        {
            get => aiEnabled;
            set
            {
                aiEnabled = value;
                if (!aiEnabled && _drive != null) _drive.SetExternalCommand(Vector3.zero, 0f);
            }
        }
        public AIDifficulty Difficulty { get => difficulty; set => difficulty = value; }
        public bool UseExchangeStrategy { get => useExchangeStrategy; set => useExchangeStrategy = value; }
        public bool DemoAllSummitMode { get => demoAllSummitMode; set => demoAllSummitMode = value; }

        public AIState CurrentState { get; private set; } = AIState.Idle;
        public int CompletedSets { get; private set; }
        public string StatusSummary { get; private set; } = "待機中";

        /// <summary>
        /// High-level 4-step match flow index for Broadcast UI highlighting (0..3).
        /// </summary>
        public int FlowStepIndex
        {
            get
            {
                switch (CurrentState)
                {
                    case AIState.FetchBucket:
                    case AIState.FetchBall:
                    case AIState.LoadBallIntoBucket:
                        return 0;
                    case AIState.MoveToExchange:
                    case AIState.DropForExchange:
                    case AIState.WaitPartnerExchange:
                    case AIState.PickupExchangedBucket:
                    case AIState.PickupExchangedBall:
                        return 1;
                    case AIState.ApproachMountain:
                        return 2;
                    case AIState.ExtendAndPlace:
                    case AIState.RetractArm:
                        return 3;
                    default:
                        return 0;
                }
            }
        }

        private KinematicOmniDrive _drive;
        private RobotMechanismController _mech;
        private KouroboRobotIdentity _identity;
        private Kourobo2027MatchManager _match;

        private KouroboPropState _targetBucket;
        private KouroboPropState _targetBall;
        private float _stateTimer;
        private MountainTier _plannedTier = MountainTier.Summit;
        private int _placementSlotIndex;

        private void Awake()
        {
            _drive = GetComponent<KinematicOmniDrive>();
            _mech = GetComponent<RobotMechanismController>();
            _identity = GetComponent<KouroboRobotIdentity>();
        }

        private void Start()
        {
            _match = FindFirstObjectByType<Kourobo2027MatchManager>();
            ResetAI();
        }

        public void ResetAI()
        {
            CurrentState = AIState.FetchBucket;
            CompletedSets = 0;
            _placementSlotIndex = 0;
            _targetBucket = null;
            _targetBall = null;
            _stateTimer = 0f;
            StatusSummary = "開始待機";
        }

        private void FixedUpdate()
        {
            if (!aiEnabled)
            {
                StatusSummary = "AI OFF";
                return;
            }
            if (_identity.IsEmergencyStopped)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                StatusSummary = "非常停止中";
                return;
            }
            if (_match == null) _match = FindFirstObjectByType<Kourobo2027MatchManager>();
            if (_match == null || _match.CurrentPhase != MatchPhase.Running)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                StatusSummary = _match != null && _match.CurrentPhase == MatchPhase.Finished ? "競技終了" : "スタート待機";
                return;
            }

            if (difficulty == AIDifficulty.Passive)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                StatusSummary = "Passive (待機)";
                return;
            }

            _stateTimer += Time.fixedDeltaTime;
            StepFSM();
        }

        // Realistic hardware pacing so 3 full sets unfold across ~2:40 of the 3:00 match
        private float SpeedScale => difficulty == AIDifficulty.Aggressive ? 1.00f : 0.85f;

        private void StepFSM()
        {
            switch (CurrentState)
            {
                case AIState.Idle:
                    CurrentState = AIState.FetchBucket;
                    _stateTimer = 0f;
                    break;
                case AIState.FetchBucket:
                    HandleFetchBucket();
                    break;
                case AIState.FetchBall:
                    HandleFetchBall();
                    break;
                case AIState.LoadBallIntoBucket:
                    HandleLoadBallIntoBucket();
                    break;
                case AIState.MoveToExchange:
                    HandleMoveToExchange();
                    break;
                case AIState.DropForExchange:
                    HandleDropForExchange();
                    break;
                case AIState.WaitPartnerExchange:
                    HandleWaitPartnerExchange();
                    break;
                case AIState.PickupExchangedBucket:
                    HandlePickupExchangedBucket();
                    break;
                case AIState.PickupExchangedBall:
                    HandlePickupExchangedBall();
                    break;
                case AIState.ApproachMountain:
                    HandleApproachMountain();
                    break;
                case AIState.ExtendAndPlace:
                    HandleExtendAndPlace();
                    break;
                case AIState.RetractArm:
                    HandleRetractArm();
                    break;
            }
        }

        private void HandleFetchBucket()
        {
            StatusSummary = "① バケツ回収中";
            _mech.SetTargetPose(0.03f, 0.12f);

            if (_mech.HeldBucket != null)
            {
                CurrentState = AIState.FetchBall;
                _stateTimer = 0f;
                return;
            }

            if (_targetBucket == null || _targetBucket.IsHeldByRobot)
            {
                _targetBucket = FindStorageProp(PropKind.Bucket);
                if (_targetBucket == null)
                {
                    if (FindExchangeZoneProp(PropKind.Bucket, partnerColorOnly: true) != null)
                    {
                        CurrentState = AIState.PickupExchangedBucket;
                        _stateTimer = 0f;
                    }
                    else
                    {
                        _drive.SetExternalCommand(Vector3.zero, 0f);
                        StatusSummary = "全セット完了";
                    }
                    return;
                }
            }

            Vector3 propRos = ROSCoordinateConverter.UnityToROSPosition(_targetBucket.transform.position);
            ComputeStorageApproach(propRos, out Vector2 approachRos, out float yawToProp, out float reachM);
            _mech.SetTargetPose(0.03f, reachM);

            if (MoveTowardRos(approachRos, yawToProp, 0.14f, 0.16f))
            {
                _mech.GrabBucket(_targetBucket);
                _targetBucket = null;
                CurrentState = AIState.FetchBall;
                _stateTimer = 0f;
            }
        }

        private void HandleFetchBall()
        {
            int ballCount = _mech.TotalBallsWithRobot;
            StatusSummary = $"① ボール回収 ({ballCount}/2)";

            if (ballCount >= 2)
            {
                if (_mech.HeldBucket != null && _mech.HeldBalls.Count > 0)
                {
                    _mech.DepositHeldBalls(_mech.HeldBucket);
                }
                _targetBall = null;
                _mech.SetTargetPose(0.04f, 0.08f);
                if (useExchangeStrategy)
                {
                    CurrentState = AIState.MoveToExchange;
                }
                else
                {
                    ChoosePlannedTier();
                    CurrentState = AIState.ApproachMountain;
                }
                _stateTimer = 0f;
                return;
            }

            if (_targetBall == null || _targetBall.IsHeldByRobot)
            {
                _targetBall = FindStorageProp(PropKind.Ball);
                if (_targetBall == null)
                {
                    if (_mech.HeldBucket != null && _mech.HeldBalls.Count > 0)
                        _mech.DepositHeldBalls(_mech.HeldBucket);
                    CurrentState = useExchangeStrategy ? AIState.MoveToExchange : AIState.ApproachMountain;
                    _stateTimer = 0f;
                    return;
                }
            }

            Vector3 propRos = ROSCoordinateConverter.UnityToROSPosition(_targetBall.transform.position);
            ComputeStorageApproach(propRos, out Vector2 approachRos, out float yawToProp, out float reachM);
            _mech.SetTargetPose(0.03f, reachM);

            if (MoveTowardRos(approachRos, yawToProp, 0.14f, 0.16f))
            {
                if (_mech.GrabBall(_targetBall))
                {
                    _targetBall = null;
                    _mech.SetBallInsertProgress(0f);
                    CurrentState = AIState.LoadBallIntoBucket;
                    _stateTimer = 0f;
                    return;
                }
                _targetBall = null;
            }
        }

        private void HandleLoadBallIntoBucket()
        {
            // Deliberate multi-stage ball-loading sequence (~4.2s per ball):
            // grasp confirm -> lift above bucket rim -> align & slowly lower into bucket -> settle
            int targetBallNum = Mathf.Min(2, _mech.CarriedBallsInBucketCount + _mech.HeldBalls.Count);
            StatusSummary = $"① バケツへ投入中 ({targetBallNum}/2)";
            _drive.SetExternalCommand(Vector3.zero, 0f);
            _mech.SetTargetPose(0.08f, 0.06f);

            const float hoverDuration = 0.95f;
            const float insertDuration = 2.55f;
            const float settleDuration = 0.70f;

            if (_stateTimer < hoverDuration)
            {
                float t = _stateTimer / hoverDuration;
                _mech.SetBallInsertProgress(Mathf.Lerp(0.02f, 0.14f, t));
            }
            else if (_stateTimer < hoverDuration + insertDuration)
            {
                float t = (_stateTimer - hoverDuration) / insertDuration;
                float smooth = t * t * (3f - 2f * t);
                _mech.SetBallInsertProgress(Mathf.Lerp(0.14f, 1f, smooth));
            }
            else if (_stateTimer >= hoverDuration + insertDuration + settleDuration)
            {
                if (_mech.HeldBucket != null && _mech.HeldBalls.Count > 0)
                {
                    _mech.DepositHeldBalls(_mech.HeldBucket);
                }
                _mech.SetBallInsertProgress(0f);
                CurrentState = AIState.FetchBall;
                _stateTimer = 0f;
            }
        }

        private void ComputeStorageApproach(Vector3 propRos, out Vector2 standRos, out float yawToProp, out float reachM)
        {
            float signX = _identity.fieldSide == FieldSide.Left ? -1f : 1f;
            float signY = _identity.tagTeam == TagTeam.Tag1 ? -1f : 1f;

            // Keep chassis >= 0.85m from outer fence (|x| <= 2.42m), >= 1.38m from center (clear of No-Entry),
            // and >= 0.78m from enemy border (y=0) so rotated corners and arm never foul.
            float standXAbs = Mathf.Clamp(Mathf.Abs(propRos.x) - 0.58f, 1.38f, 2.42f);
            float standYAbs = Mathf.Clamp(Mathf.Abs(propRos.y), 0.78f, 2.65f);
            standRos = new Vector2(signX * standXAbs, signY * standYAbs);

            Vector2 toProp = new Vector2(propRos.x - standRos.x, propRos.y - standRos.y);
            yawToProp = toProp.sqrMagnitude > 1e-4f
                ? Mathf.Atan2(toProp.y, toProp.x)
                : (_identity.fieldSide == FieldSide.Left ? Mathf.PI : 0f);
            reachM = 0.0f;
        }

        private void HandleMoveToExchange()
        {
            if (_mech.HeldBucket == null)
            {
                CurrentState = AIState.FetchBucket;
                _stateTimer = 0f;
                return;
            }
            StatusSummary = "② 交換ゾーンへ移動";
            _mech.SetTargetPose(0.06f, 0.0f);

            Vector2 dropEntry = GetExchangeEntryRos();
            float yaw = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;

            if (MoveTowardRos(dropEntry, yaw, 0.14f, 0.16f))
            {
                CurrentState = AIState.DropForExchange;
                _stateTimer = 0f;
            }
        }

        private void HandleDropForExchange()
        {
            StatusSummary = "② 交換ゾーンへ受渡 (×5)";
            _drive.SetExternalCommand(Vector3.zero, 0f);
            _mech.SetTargetPose(0.03f, 0.24f);

            if ((_mech.IsAtTargetPose(0.04f) && _stateTimer >= 1.40f) || _stateTimer > 2.4f)
            {
                if (_mech.HeldBucket != null)
                {
                    if (_mech.HeldBalls.Count > 0)
                    {
                        _mech.DepositHeldBalls(_mech.HeldBucket);
                    }
                    _mech.MarkBucketAndCarriedBallsExchangeState(enteredExchange: true, markExchangedDirect: false);

                    Vector2 dropRos = GetOwnExchangeDropRos();
                    Vector3 dropWorld = ROSCoordinateConverter.ROSToUnityPosition(dropRos.x, dropRos.y, 0.004f);
                    // Releases bucket and both contained balls simultaneously in non-overlapping slots
                    _mech.ReleaseBucket(dropWorld);
                }
                else
                {
                    _mech.DepositHeldBalls();
                }

                _mech.SetTargetPose(0.03f, 0.0f);
                CurrentState = AIState.WaitPartnerExchange;
                _stateTimer = 0f;
            }
        }

        private void HandleWaitPartnerExchange()
        {
            StatusSummary = "② パートナー交換待ち";
            Vector2 waitRos = GetExchangeWaitRos();
            float yaw = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;
            MoveTowardRos(waitRos, yaw, 0.16f, 0.18f);

            var partnerBucket = FindExchangeZoneProp(PropKind.Bucket, partnerColorOnly: true);
            if (partnerBucket != null && _stateTimer > 0.30f)
            {
                // Turn-taking prevents side-by-side deadlock inside the 900mm exchange zone:
                // Left robot enters first while Right stays clear at |x|=1.45 until Left has taken Right's bucket
                // AND cleared the exchange zone (or fallback timeout).
                bool ownBucketStillWaiting = FindOwnExchangeZoneBucket() != null;
                bool tagmateBusyInExchange = IsTagmateInsideExchangeZone();
                if (_identity.fieldSide == FieldSide.Left || (!ownBucketStillWaiting && !tagmateBusyInExchange) || _stateTimer > 16f)
                {
                    CurrentState = AIState.PickupExchangedBucket;
                    _stateTimer = 0f;
                }
            }
            else if (_stateTimer > 30f)
            {
                CurrentState = AIState.FetchBucket;
                _stateTimer = 0f;
            }
        }

        private void HandlePickupExchangedBucket()
        {
            StatusSummary = "② 交換バケツ回収 (×5)";
            // Keep arm retracted during approach so ArmSlide never bumps the resting bucket
            _mech.SetTargetPose(0.03f, 0.0f);

            var partnerBucket = FindExchangeZoneProp(PropKind.Bucket, partnerColorOnly: true);
            if (partnerBucket == null)
            {
                CurrentState = AIState.FetchBucket;
                _stateTimer = 0f;
                return;
            }

            Vector3 bRos = ROSCoordinateConverter.UnityToROSPosition(partnerBucket.transform.position);
            float yaw = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;
            // Stand at |y| = 2.44m (chassis front reaches |y| = 2.76 inside exchange zone, while staying 0.48m clear of buckets at |y| = 3.06)
            Vector2 standRos = bRos.y < 0f
                ? new Vector2(bRos.x, Mathf.Clamp(bRos.y + 0.62f, -2.50f, -2.42f))
                : new Vector2(bRos.x, Mathf.Clamp(bRos.y - 0.62f, 2.42f, 2.50f));

            if (MoveTowardRos(standRos, yaw, 0.24f, 0.40f))
            {
                // GrabBucket automatically captures all balls resting inside partnerBucket!
                if (_mech.GrabBucket(partnerBucket))
                {
                    _mech.MarkBucketAndCarriedBallsExchangeState(enteredExchange: true, markExchangedDirect: true);
                }

                if (_mech.TotalBallsWithRobot >= 2)
                {
                    ChoosePlannedTier();
                    CurrentState = AIState.ApproachMountain;
                }
                else
                {
                    CurrentState = AIState.PickupExchangedBall;
                }
                _stateTimer = 0f;
            }
        }

        private void HandlePickupExchangedBall()
        {
            if (_mech.TotalBallsWithRobot >= 2)
            {
                if (_mech.HeldBucket != null && _mech.HeldBalls.Count > 0)
                    _mech.DepositHeldBalls(_mech.HeldBucket);
                ChoosePlannedTier();
                CurrentState = AIState.ApproachMountain;
                _stateTimer = 0f;
                return;
            }

            var ball = FindExchangeZoneProp(PropKind.Ball, partnerColorOnly: true);
            if (ball == null)
            {
                if (_mech.HeldBucket != null && _mech.HeldBalls.Count > 0)
                    _mech.DepositHeldBalls(_mech.HeldBucket);
                ChoosePlannedTier();
                CurrentState = AIState.ApproachMountain;
                _stateTimer = 0f;
                return;
            }

            StatusSummary = "② 交換ボール回収";
            Vector3 bRos = ROSCoordinateConverter.UnityToROSPosition(ball.transform.position);
            float yaw = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;
            Vector2 standRos = bRos.y < 0f
                ? new Vector2(bRos.x, Mathf.Clamp(bRos.y + 0.38f, -2.75f, -2.56f))
                : new Vector2(bRos.x, Mathf.Clamp(bRos.y - 0.38f, 2.56f, 2.75f));

            if (MoveTowardRos(standRos, yaw, 0.16f, 0.20f))
            {
                if (_mech.GrabBall(ball))
                {
                    ball.MarkExchangedDirect(true);
                    if (_mech.HeldBucket != null) _mech.DepositHeldBalls(_mech.HeldBucket);
                }
            }
        }

        private void HandleApproachMountain()
        {
            if (_mech.HeldBucket == null)
            {
                CurrentState = AIState.FetchBucket;
                _stateTimer = 0f;
                return;
            }
            string tierName = _plannedTier == MountainTier.Summit ? "山頂(×4)"
                            : _plannedTier == MountainTier.Hut ? "山小屋(×2)" : "登山口(×1)";
            StatusSummary = $"③ {tierName}へ接近・昇降";

            GetPlacementPlan(_plannedTier, _placementSlotIndex, out Vector2 standRos, out float yawRad,
                out float liftM, out _, out _, out _);

            // Pre-raise lift while approaching (arm retracted to avoid obstacles)
            _mech.SetTargetPose(liftM, 0.0f);

            if (MoveTowardRos(standRos, yawRad, 0.10f, 0.12f))
            {
                CurrentState = AIState.ExtendAndPlace;
                _stateTimer = 0f;
            }
        }

        private void HandleExtendAndPlace()
        {
            string tierName = _plannedTier == MountainTier.Summit ? "山頂(×4)"
                            : _plannedTier == MountainTier.Hut ? "山小屋(×2)" : "登山口(×1)";
            StatusSummary = $"④ {tierName}へ上空リーチ設置";
            _drive.SetExternalCommand(Vector3.zero, 0f);

            GetPlacementPlan(_plannedTier, _placementSlotIndex, out _, out _,
                out float liftM, out float reachM, out Vector2 placeRos, out float placeZ);

            _mech.SetTargetPose(liftM, reachM);

            if ((_mech.IsAtTargetPose(0.04f) && _stateTimer >= 1.25f) || _stateTimer > 3.2f)
            {
                if (_mech.HeldBucket != null)
                {
                    if (_mech.HeldBalls.Count > 0)
                        _mech.DepositHeldBalls(_mech.HeldBucket);
                    Vector3 dropWorld = ROSCoordinateConverter.ROSToUnityPosition(placeRos.x, placeRos.y, placeZ);
                    // Releases bucket + both contained balls cleanly onto target tier
                    _mech.ReleaseBucket(dropWorld);
                }
                else
                {
                    _mech.DepositHeldBalls();
                }

                CompletedSets++;
                _placementSlotIndex++;
                CurrentState = AIState.RetractArm;
                _stateTimer = 0f;
            }
        }

        private void HandleRetractArm()
        {
            StatusSummary = "④ 設置完了・安全格納";
            _drive.SetExternalCommand(Vector3.zero, 0f);

            // 2-stage safe retract: keep lift elevated while pulling reach all the way back so ArmSlide
            // NEVER sweeps downward through placed buckets or balls on the Summit/Hut!
            if (_mech.CurrentReachM > 0.05f && _stateTimer < 3.0f)
            {
                float safeClearLift = _plannedTier == MountainTier.Summit ? 1.62f
                    : (_plannedTier == MountainTier.Hut ? 0.96f : 0.35f);
                _mech.SetTargetPose(safeClearLift, 0.0f);
                return;
            }

            _mech.SetTargetPose(0.04f, 0.0f);
            if ((_mech.CurrentReachM <= 0.06f && _mech.CurrentLiftM <= 0.14f) || _stateTimer > 5.5f)
            {
                CurrentState = AIState.FetchBucket;
                _stateTimer = 0f;
            }
        }

        private void ChoosePlannedTier()
        {
            if (demoAllSummitMode)
            {
                _plannedTier = MountainTier.Summit;
                return;
            }

            // 350pt All-Tiers mode or Standard match mode: 0 -> Summit, 1 -> Hut, 2 -> Trailhead
            int idx = CompletedSets % 3;
            _plannedTier = idx == 0 ? MountainTier.Summit : (idx == 1 ? MountainTier.Hut : MountainTier.Trailhead);
        }

        private void GetPlacementPlan(MountainTier tier, int slotIdx, out Vector2 standRos, out float yawRad,
            out float liftM, out float reachM, out Vector2 placeRos, out float placeZ)
        {
            float signX = _identity.fieldSide == FieldSide.Left ? -1f : 1f;
            float signY = _identity.tagTeam == TagTeam.Tag1 ? -1f : 1f;

            if (tier == MountainTier.Summit)
            {
                // Place BACK-TO-FRONT so the arm never reaches over a previously placed bucket:
                // Slot 0 = back center (0.37, 0.06), Slot 1 = front outer (0.56, 0.34), Slot 2 = front inner (0.18, 0.34).
                // Every pair is >= 0.340m apart (bucket dia 0.273m -> >= 6.7cm clearance).
                int s = slotIdx % 3;
                float pxAbs = s == 0 ? 0.37f : (s == 1 ? 0.56f : 0.18f);
                float pyAbs = s == 0 ? 0.06f : 0.34f;
                float sxAbs = s == 1 ? 0.56f : 0.44f;
                placeRos = new Vector2(signX * pxAbs, signY * pyAbs);
                placeZ = 1.524f;

                standRos = new Vector2(signX * sxAbs, signY * 1.44f);
                Vector2 toPlace = placeRos - standRos;
                yawRad = Mathf.Atan2(toPlace.y, toPlace.x);
                liftM = 1.58f;
                reachM = Mathf.Clamp(toPlace.magnitude - 0.38f, 0.20f, 1.15f);
            }
            else if (tier == MountainTier.Hut)
            {
                float pxAbs = 1.15f + 0.28f * (slotIdx % 2);
                placeRos = new Vector2(signX * pxAbs, signY * 0.24f);
                placeZ = 0.605f;
                standRos = new Vector2(placeRos.x, signY * 0.96f);
                yawRad = _identity.tagTeam == TagTeam.Tag1 ? Mathf.PI * 0.5f : -Mathf.PI * 0.5f;
                liftM = 0.64f;
                reachM = Mathf.Clamp(Mathf.Abs(placeRos.y - standRos.y) - 0.36f, 0.15f, 0.85f);
            }
            else
            {
                placeRos = new Vector2(signX * (1.20f + 0.30f * (slotIdx % 2)), signY * 0.72f);
                placeZ = 0.005f;
                standRos = new Vector2(placeRos.x, signY * 1.28f);
                yawRad = _identity.tagTeam == TagTeam.Tag1 ? Mathf.PI * 0.5f : -Mathf.PI * 0.5f;
                liftM = 0.04f;
                reachM = 0.20f;
            }
        }

        private Vector2 GetExchangeEntryRos()
        {
            // Chassis front at |y|=2.76m overlaps ExchangeZone (|y|>=2.50m) while staying 0.48m clear of dropped buckets at |y|=3.06m
            float sx = _identity.fieldSide == FieldSide.Left ? -0.46f : 0.46f;
            float sy = _identity.tagTeam == TagTeam.Tag1 ? -2.44f : 2.44f;
            return new Vector2(sx, sy);
        }

        private Vector2 GetOwnExchangeDropRos()
        {
            float sx = _identity.fieldSide == FieldSide.Left ? -0.24f : 0.24f;
            float sy = _identity.tagTeam == TagTeam.Tag1 ? -3.06f : 3.06f;
            return new Vector2(sx, sy);
        }

        private Vector2 GetExchangeWaitRos()
        {
            float sx = _identity.fieldSide == FieldSide.Left ? -1.45f : 1.45f;
            float sy = _identity.tagTeam == TagTeam.Tag1 ? -2.44f : 2.44f;
            return new Vector2(sx, sy);
        }

        private bool IsTagmateInsideExchangeZone()
        {
            var all = FindObjectsByType<KouroboRobotIdentity>(FindObjectsSortMode.None);
            for (int i = 0; i < all.Length; i++)
            {
                var r = all[i];
                if (r == null || r == _identity || r.tagTeam != _identity.tagTeam) continue;
                Vector3 p = ROSCoordinateConverter.UnityToROSPosition(r.transform.position);
                if (Mathf.Abs(p.x) < 0.85f && Mathf.Abs(p.y) > 2.15f) return true;
            }
            return false;
        }

        private KouroboPropState FindOwnExchangeZoneBucket()
        {
            RosBounds2D exchange = _match.Config.GetExchangeZone(_identity.tagTeam);
            var all = FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None);
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != PropKind.Bucket || p.IsHeldByRobot || p.OutOfFieldInvalid) continue;
                if (p.originTag != _identity.tagTeam || p.originSide != _identity.fieldSide) continue;
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                if (exchange.Contains(r.x, r.y)) return p;
            }
            return null;
        }

        private bool MoveTowardRos(Vector2 targetRos, float targetYawRad, float posTol, float yawTol)
        {
            Vector3 currentRos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            float currentYaw = _drive.InstanceYawRad;
            float signX = _identity.fieldSide == FieldSide.Left ? -1f : 1f;
            float signY = _identity.tagTeam == TagTeam.Tag1 ? -1f : 1f;
            bool detouring = false;

            // Keep inside own tag side (|y| >= 0.48m) so chassis never clips enemy territory
            if (_identity.tagTeam == TagTeam.Tag1) targetRos.y = Mathf.Min(targetRos.y, -0.48f);
            else targetRos.y = Mathf.Max(targetRos.y, 0.48f);

            // Keep inside own half-side unless BOTH robot and target are inside the exchange zone Y-band (|y| >= 2.36m)
            RosBounds2D exchange = _match.Config.GetExchangeZone(_identity.tagTeam);
            bool targetInExchangeBand = Mathf.Abs(targetRos.y) >= 2.36f && Mathf.Abs(targetRos.x) <= 0.60f;
            bool currentInExchangeBand = Mathf.Abs(currentRos.y) >= 2.36f;

            if (targetInExchangeBand && !currentInExchangeBand)
            {
                // Travel along the wide-open corridor (|x| in [1.45, 2.20]) clear of both No-Entry and storage props
                float laneX = Mathf.Clamp(Mathf.Abs(currentRos.x), 1.45f, 2.20f);
                targetRos = new Vector2(signX * laneX, signY * 2.44f);
                detouring = true;
            }
            else if (currentInExchangeBand && !targetInExchangeBand && signX * currentRos.x < 0.46f)
            {
                // Exiting exchange zone from partner's side: slide horizontally back onto own side BEFORE leaving exchange Y-band
                targetRos = new Vector2(signX * 0.54f, signY * 2.46f);
                detouring = true;
            }
            else if (!targetInExchangeBand && !exchange.Contains(targetRos.x, targetRos.y))
            {
                if (_identity.fieldSide == FieldSide.Left) targetRos.x = Mathf.Min(targetRos.x, -0.44f);
                else targetRos.x = Mathf.Max(targetRos.x, 0.44f);
            }

            // Avoid cutting diagonally across inflated No-Entry zone
            // Lateral margin 0.56m clears rotated corners; Y margin 0.44m (|y|<=1.365m) stays strictly inside Summit standRos (|y|=1.44m)
            RosBounds2D noEntry = _match.Config.GetNoEntryZone(_identity.tagTeam);
            float neMinX = noEntry.min_x - 0.56f;
            float neMaxX = noEntry.max_x + 0.56f;
            float neMinY = noEntry.min_y - 0.44f;
            float neMaxY = noEntry.max_y + 0.44f;

            Vector2 cur2 = new Vector2(currentRos.x, currentRos.y);
            bool pathHitsNoEntry = false;
            for (int sIdx = 1; sIdx <= 6; sIdx++)
            {
                Vector2 sample = Vector2.Lerp(cur2, targetRos, sIdx / 7f);
                if (sample.x >= neMinX && sample.x <= neMaxX && sample.y >= neMinY && sample.y <= neMaxY)
                {
                    pathHitsNoEntry = true;
                    break;
                }
            }
            if (pathHitsNoEntry)
            {
                detouring = true;
                // Route cleanly outside the inflated corner of the no-entry rectangle
                float detourX = signX * 1.38f;
                float detourY = signY * 1.56f;
                if (Mathf.Abs(currentRos.x) < 1.24f)
                {
                    targetRos = new Vector2(detourX, currentRos.y);
                }
                else
                {
                    targetRos = new Vector2(detourX, detourY);
                }
            }

            Vector2 delta = targetRos - new Vector2(currentRos.x, currentRos.y);
            float dist = delta.magnitude;
            float yawErr = Mathf.DeltaAngle(currentYaw * Mathf.Rad2Deg, targetYawRad * Mathf.Rad2Deg) * Mathf.Deg2Rad;

            if (!detouring && dist <= posTol && Mathf.Abs(yawErr) <= yawTol)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                return true;
            }

            Vector2 desiredWorldRos = dist > 1e-4f ? delta.normalized * Mathf.Clamp(dist * 1.6f, 0.16f, 0.72f * SpeedScale) : Vector2.zero;

            // Repulsion from other robots to prevent deadlock
            var others = FindObjectsByType<KouroboRobotIdentity>(FindObjectsSortMode.None);
            for (int i = 0; i < others.Length; i++)
            {
                if (others[i] == null || others[i] == _identity) continue;
                Vector3 oRos = ROSCoordinateConverter.UnityToROSPosition(others[i].transform.position);
                Vector2 away = new Vector2(currentRos.x - oRos.x, currentRos.y - oRos.y);
                float d = away.magnitude;
                if (d > 1e-3f && d < 0.74f)
                {
                    desiredWorldRos += away.normalized * ((0.74f - d) * 1.6f);
                }
            }

            // Convert world ROS velocity into robot local ROS frame
            float c = Mathf.Cos(currentYaw);
            float s = Mathf.Sin(currentYaw);
            float vxLocal = c * desiredWorldRos.x + s * desiredWorldRos.y;
            float vyLocal = -s * desiredWorldRos.x + c * desiredWorldRos.y;
            float wz = Mathf.Clamp(yawErr * 2.1f, -1.55f * SpeedScale, 1.55f * SpeedScale);

            _drive.SetExternalCommand(new Vector3(vxLocal, vyLocal, 0f), wz);
            return false;
        }

        private KouroboPropState FindStorageProp(PropKind kind)
        {
            RosBounds2D storage = _match.Config.GetStorageZone(_identity.tagTeam, _identity.fieldSide);
            // Allow a small margin around storage tape so a nudged ball near the edge is still collected
            float minX = storage.min_x - 0.35f;
            float maxX = storage.max_x + 0.35f;
            float minY = storage.min_y - 0.25f;
            float maxY = storage.max_y + 0.25f;
            var all = FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None);
            KouroboPropState best = null;
            float bestDist = float.MaxValue;

            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != kind || p.IsHeldByRobot || p.OutOfFieldInvalid) continue;
                if (p.originTag != _identity.tagTeam || p.originSide != _identity.fieldSide) continue;
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                if (r.z > 0.35f) continue; // Ignore props already placed on Hut or Summit
                if (r.x < minX || r.x > maxX || r.y < minY || r.y > maxY) continue;

                float d = Vector3.Distance(transform.position, p.transform.position);
                if (d < bestDist)
                {
                    bestDist = d;
                    best = p;
                }
            }
            return best;
        }

        private KouroboPropState FindExchangeZoneProp(PropKind kind, bool partnerColorOnly)
        {
            RosBounds2D exchange = _match.Config.GetExchangeZone(_identity.tagTeam);
            var all = FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None);
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != kind || p.IsHeldByRobot || p.OutOfFieldInvalid) continue;
                if (p.originTag != _identity.tagTeam) continue;
                if (partnerColorOnly && p.originSide == _identity.fieldSide) continue;
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                if (exchange.Contains(r.x, r.y)) return p;
            }
            return null;
        }
    }
}
