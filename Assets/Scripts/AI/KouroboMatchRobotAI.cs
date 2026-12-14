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

        // BucketGripPoint is 0.08 (lift carriage) + 0.42 (arm holder) in front of the robot origin at zero reach.
        private const float GripForwardOffsetM = 0.50f;
        // The chassis collider is 0.64 m square.
        private const float ChassisHalfWidthM = 0.32f;
        // Lift that carries a gripped bucket over the buckets and balls resting in the exchange zone.
        private const float ExchangeClearLiftM = 0.50f;
        // A gripped bucket is kinematic and plows through whatever it meets, so it travels above the buckets
        // (0.255 m) and balls still resting in the storage.
        private const float StorageCarryLiftM = 0.32f;
        // Placement stand accuracy and arm aim: the bucket passes a neighbouring placed bucket with ~3 cm to spare.
        private const float PlaceStandPosTolM = 0.04f;
        private const float PlaceAimYawTolRad = 0.015f;
        // The 90 mm timber on the tagmate boundary runs from the no-entry frame to the exchange zone. Standing at
        // |x| >= 0.56 keeps the swept chassis corner (half diagonal 0.4525 m) about 6 cm clear of it while turning.
        private const float SummitStandAbsX = 0.56f;

        // Summit: each team's side is one 648x425 desk, which only fits two 273 mm buckets fully. The front row
        // overhangs the front edge by ~9 cm with the center 4.5 cm inside it (a bucket partly on the tier counts,
        // III-2 *4), and no bucket crosses x = 0 or y = 0. The back slot goes first so the arm and the carried
        // bucket never pass over a bucket that is already placed.
        private static readonly Vector2[] SummitSlotsAbs =
        {
            new Vector2(0.335f, 0.145f),
            new Vector2(0.505f, 0.380f),
            new Vector2(0.165f, 0.380f)
        };
        // In front of the no-entry frame (|y| <= 0.925) with the chassis clear of it.
        private const float SummitStandAbsY = 1.44f;
        // Hut: own side of the 1000 mm box at |x| 0.648..1.648.
        private static readonly float[] HutSlotsAbsX = { 1.18f, 1.48f };
        private const float HutSlotAbsY = 0.22f;
        private const float HutStandAbsY = 0.96f;
        private const float HutStandMinAbsX = 1.20f;
        // Trailhead: own side of the floor from the hut (|x| 1.648) to the storage tape (|x| 2.86).
        private static readonly float[] TrailheadSlotsAbsX = { 2.02f, 2.34f };
        private const float TrailheadSlotAbsY = 0.21f;
        private const float TrailheadStandAbsY = 0.93f;

        private KinematicOmniDrive _drive;
        private RobotMechanismController _mech;
        private KouroboRobotIdentity _identity;
        private Kourobo2027MatchManager _match;

        private KouroboPropState _targetBucket;
        private KouroboPropState _targetBall;
        private bool _placeAimed;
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
            _match = FindAnyObjectByType<Kourobo2027MatchManager>();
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
            if (_match == null) _match = FindAnyObjectByType<Kourobo2027MatchManager>();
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

        private float SignX => _identity.fieldSide == FieldSide.Left ? -1f : 1f;
        private float SignY => _identity.tagTeam == TagTeam.Tag1 ? -1f : 1f;
        private RosBounds2D ExchangeZone => _match.Config.GetExchangeZone(_identity.tagTeam);
        // |y| of the exchange-zone edges facing the field (2.10) and the fence (3.30)
        private float ExchangeNearAbsY => Mathf.Min(Mathf.Abs(ExchangeZone.min_y), Mathf.Abs(ExchangeZone.max_y));
        private float ExchangeFarAbsY => Mathf.Max(Mathf.Abs(ExchangeZone.min_y), Mathf.Abs(ExchangeZone.max_y));
        // Robots cross x = 0 only with the whole chassis inside the 1.2 m deep zone (III-6-1 h).
        private float ExchangeBandAbsY => ExchangeNearAbsY + ChassisHalfWidthM + 0.06f;
        private float ExchangeLaneAbsY => ExchangeNearAbsY + 0.50f;
        // Farthest a robot goes past x = 0 to grip the partner's prop with the chassis still inside the 900 mm zone.
        private float ExchangeMaxCrossAbsX => ExchangeZone.max_x - ChassisHalfWidthM - 0.04f;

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
                if (useExchangeStrategy && !HoldsTagmateColoredBucket())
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
                    if (useExchangeStrategy && !HoldsTagmateColoredBucket())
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
            }

            Vector3 propRos = ROSCoordinateConverter.UnityToROSPosition(_targetBall.transform.position);
            ComputeStorageApproach(propRos, out Vector2 approachRos, out float yawToProp, out float reachM);
            if (_mech.HeldBucket != null)
            {
                // Raise the gripped bucket before moving so it passes over the props still in the storage;
                // the ball-loading sequence keeps it there.
                _mech.SetTargetPose(StorageCarryLiftM, reachM);
                if (_mech.CurrentLiftM < StorageCarryLiftM - 0.03f)
                {
                    _drive.SetExternalCommand(Vector3.zero, 0f);
                    return;
                }
            }
            else
            {
                _mech.SetTargetPose(0.03f, reachM);
            }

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
            // The stand can stop up to 0.14 m short of the ball, so the gripped bucket may sit over the next stored
            // bucket: keep it above the stored buckets (collider rim 0.29 m) while the ball goes in.
            _mech.SetTargetPose(StorageCarryLiftM, 0.06f);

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
            // Leave the storage with the filled bucket above the props still resting there
            _mech.SetTargetPose(StorageCarryLiftM, 0.0f);
            if (_mech.CurrentLiftM < StorageCarryLiftM - 0.03f)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                return;
            }
            float yaw = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;

            // The previous bucket still waits on the drop spot for the partner: wait clear of the zone,
            // and place this set without the exchange if the partner never takes it.
            if (FindOwnExchangeZoneBucket() != null)
            {
                StatusSummary = "② 交換ゾーンの空き待ち";
                MoveTowardRos(GetExchangeWaitRos(), yaw, 0.16f, 0.18f);
                if (_stateTimer > 25f)
                {
                    ChoosePlannedTier();
                    CurrentState = AIState.ApproachMountain;
                    _stateTimer = 0f;
                }
                return;
            }

            if (MoveTowardRos(GetExchangeEntryRos(), yaw, 0.06f, 0.08f))
            {
                CurrentState = AIState.DropForExchange;
                _stateTimer = 0f;
            }
        }

        private void HandleDropForExchange()
        {
            StatusSummary = "② 交換ゾーンへ受渡 (×5)";
            _drive.SetExternalCommand(Vector3.zero, 0f);
            _mech.SetTargetPose(0.03f, 0.0f);

            if ((_mech.IsAtTargetPose(0.04f) && _stateTimer >= 1.40f) || _stateTimer > 2.4f)
            {
                if (_mech.HeldBucket != null)
                {
                    if (_mech.HeldBalls.Count > 0)
                    {
                        _mech.DepositHeldBalls(_mech.HeldBucket);
                    }
                    _mech.MarkBucketAndCarriedBallsEnteredExchangeZone();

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
            Vector2 standRos = GetExchangePickupStandRos(bRos, GripForwardOffsetM);

            // Tight tolerances: the gripped bucket must not land on the own bucket next to it.
            if (MoveTowardRos(standRos, yaw, 0.04f, 0.06f))
            {
                // GrabBucket captures the balls resting inside partnerBucket; scoring judges the exchange by color.
                if (_mech.GrabBucket(partnerBucket))
                {
                    _mech.MarkBucketAndCarriedBallsEnteredExchangeZone();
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
            Vector2 standRos = GetExchangePickupStandRos(bRos, 0.46f);

            if (MoveTowardRos(standRos, yaw, 0.06f, 0.08f))
            {
                if (_mech.GrabBall(ball))
                {
                    ball.MarkEnteredExchangeZone();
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

            // Near the exchange zone the carried bucket must clear the buckets resting there before the robot moves.
            Vector3 currentRos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            bool nearExchange = Mathf.Abs(currentRos.y) >= ExchangeNearAbsY &&
                                Mathf.Abs(currentRos.x) < ExchangeZone.max_x + ChassisHalfWidthM;
            if (nearExchange)
            {
                _mech.SetTargetPose(Mathf.Max(liftM, ExchangeClearLiftM), 0.0f);
                if (_mech.CurrentLiftM < ExchangeClearLiftM - 0.02f)
                {
                    _drive.SetExternalCommand(Vector3.zero, 0f);
                    return;
                }
            }
            else
            {
                // Pre-raise lift while approaching (arm retracted to avoid obstacles)
                _mech.SetTargetPose(liftM, 0.0f);
            }

            if (MoveTowardRos(standRos, yawRad, PlaceStandPosTolM, 0.12f))
            {
                CurrentState = AIState.ExtendAndPlace;
                _placeAimed = false;
                _stateTimer = 0f;
            }
        }

        private void HandleExtendAndPlace()
        {
            string tierName = _plannedTier == MountainTier.Summit ? "山頂(×4)"
                            : _plannedTier == MountainTier.Hut ? "山小屋(×2)" : "登山口(×1)";
            StatusSummary = $"④ {tierName}へ上空リーチ設置";

            GetPlacementPlan(_plannedTier, _placementSlotIndex, out _, out _,
                out float liftM, out _, out Vector2 placeRos, out float placeZ);

            // The carried bucket hangs below the rims of the buckets already placed (the lift cannot clear them), and
            // the next slot passes them with only a few centimetres to spare. Aim the arm straight at the slot from
            // where the robot actually stopped, and hold that heading while it extends.
            Vector3 currentRos = ROSCoordinateConverter.UnityToROSPosition(transform.position);
            Vector2 toSlot = placeRos - new Vector2(currentRos.x, currentRos.y);
            float aimYaw = Mathf.Atan2(toSlot.y, toSlot.x);
            float aimErr = Mathf.DeltaAngle(_drive.InstanceYawRad * Mathf.Rad2Deg, aimYaw * Mathf.Rad2Deg) * Mathf.Deg2Rad;
            _drive.SetExternalCommand(Vector3.zero, Mathf.Clamp(aimErr * 2.1f, -0.8f, 0.8f));
            if (!_placeAimed)
            {
                _mech.SetTargetPose(liftM, 0.0f);
                if (Mathf.Abs(aimErr) > PlaceAimYawTolRad && _stateTimer < 4.0f) return;
                _placeAimed = true;
                _stateTimer = 0f;
            }

            _mech.SetTargetPose(liftM, Mathf.Max(0f, toSlot.magnitude - GripForwardOffsetM));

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

        /// <summary>
        /// Where the AI puts its n-th set on a tier, in the ROS map frame, for team (tag, side).
        /// All slots lie on the team's own side of Mt. Fuji (II-6).
        /// </summary>
        public static Vector2 GetPlacementRos(TagTeam tag, FieldSide side, MountainTier tier, int slotIdx, out float placeZ)
        {
            float signX = side == FieldSide.Left ? -1f : 1f;
            float signY = tag == TagTeam.Tag1 ? -1f : 1f;
            if (tier == MountainTier.Summit)
            {
                Vector2 abs = SummitSlotsAbs[slotIdx % SummitSlotsAbs.Length];
                placeZ = 1.524f;
                return new Vector2(signX * abs.x, signY * abs.y);
            }
            if (tier == MountainTier.Hut)
            {
                placeZ = 0.605f;
                return new Vector2(signX * HutSlotsAbsX[slotIdx % HutSlotsAbsX.Length], signY * HutSlotAbsY);
            }
            placeZ = 0.005f;
            return new Vector2(signX * TrailheadSlotsAbsX[slotIdx % TrailheadSlotsAbsX.Length], signY * TrailheadSlotAbsY);
        }

        public static int GetPlacementSlotCount(MountainTier tier)
        {
            return tier == MountainTier.Summit ? SummitSlotsAbs.Length
                : tier == MountainTier.Hut ? HutSlotsAbsX.Length : TrailheadSlotsAbsX.Length;
        }

        private void GetPlacementPlan(MountainTier tier, int slotIdx, out Vector2 standRos, out float yawRad,
            out float liftM, out float reachM, out Vector2 placeRos, out float placeZ)
        {
            placeRos = GetPlacementRos(_identity.tagTeam, _identity.fieldSide, tier, slotIdx, out placeZ);

            if (tier == MountainTier.Summit)
            {
                // Reach over the no-entry zone from in front of its frame
                standRos = new Vector2(SignX * SummitStandAbsX, SignY * SummitStandAbsY);
                liftM = 1.58f;
            }
            else if (tier == MountainTier.Hut)
            {
                standRos = new Vector2(SignX * Mathf.Max(Mathf.Abs(placeRos.x), HutStandMinAbsX), SignY * HutStandAbsY);
                liftM = 0.64f;
            }
            else
            {
                standRos = new Vector2(placeRos.x, SignY * TrailheadStandAbsY);
                liftM = 0.04f;
            }

            // Reach so the gripped bucket ends right above the slot: the release only lowers it.
            Vector2 toPlace = placeRos - standRos;
            yawRad = Mathf.Atan2(toPlace.y, toPlace.x);
            reachM = Mathf.Clamp(toPlace.magnitude - GripForwardOffsetM, 0f, _mech != null ? _mech.MaxReachM : 1.2f);
        }

        private Vector2 GetExchangeEntryRos()
        {
            // Stand on the own side of x = 0 with the drop spot right in front of the gripper
            return new Vector2(SignX * 0.30f, SignY * ExchangeLaneAbsY);
        }

        private Vector2 GetOwnExchangeDropRos()
        {
            // Own half of the zone near the fence, 0.42 m from the partner's spot so a gripped bucket clears the other one
            return new Vector2(SignX * 0.21f, SignY * (ExchangeFarAbsY - 0.20f));
        }

        private Vector2 GetExchangeWaitRos()
        {
            return new Vector2(SignX * 1.45f, SignY * ExchangeLaneAbsY);
        }

        /// <summary>
        /// Stands straight behind a prop in the exchange zone, but never farther past x = 0 than keeps the chassis
        /// inside the 900 mm wide zone (III-6-1 h).
        /// </summary>
        private Vector2 GetExchangePickupStandRos(Vector3 propRos, float gripForwardM)
        {
            float maxCross = ExchangeMaxCrossAbsX;
            float x = _identity.fieldSide == FieldSide.Left
                ? Mathf.Min(propRos.x, maxCross)
                : Mathf.Max(propRos.x, -maxCross);
            float yAbs = Mathf.Clamp(Mathf.Abs(propRos.y) - gripForwardM, ExchangeBandAbsY, ExchangeFarAbsY - ChassisHalfWidthM - 0.04f);
            return new Vector2(x, SignY * yAbs);
        }

        private bool IsTagmateInsideExchangeZone()
        {
            var all = FindObjectsByType<KouroboRobotIdentity>();
            for (int i = 0; i < all.Length; i++)
            {
                var r = all[i];
                if (r == null || r == _identity || r.tagTeam != _identity.tagTeam) continue;
                Vector3 p = ROSCoordinateConverter.UnityToROSPosition(r.transform.position);
                if (Mathf.Abs(p.x) < ExchangeZone.max_x + 0.40f && Mathf.Abs(p.y) > ExchangeNearAbsY) return true;
            }
            return false;
        }

        private KouroboPropState FindOwnExchangeZoneBucket()
        {
            RosBounds2D exchange = _match.Config.GetExchangeZone(_identity.tagTeam);
            var all = FindObjectsByType<KouroboPropState>();
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != PropKind.Bucket || p.IsHeldByRobot || p.IsUnusable) continue;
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

            // Keep inside own half-side unless BOTH robot and target are deep enough in the exchange zone that the
            // whole chassis is inside it (|y| >= 2.48m) when it crosses x = 0
            RosBounds2D exchange = ExchangeZone;
            float bandAbsY = ExchangeBandAbsY;
            bool targetInExchangeBand = Mathf.Abs(targetRos.y) >= bandAbsY && Mathf.Abs(targetRos.x) <= exchange.max_x + 0.15f;
            bool currentInExchangeBand = Mathf.Abs(currentRos.y) >= bandAbsY;

            if (targetInExchangeBand && !currentInExchangeBand)
            {
                // Travel along the wide-open corridor (|x| in [1.45, 2.20]) clear of both No-Entry and storage props
                float laneX = Mathf.Clamp(Mathf.Abs(currentRos.x), 1.45f, 2.20f);
                targetRos = new Vector2(signX * laneX, signY * ExchangeLaneAbsY);
                detouring = true;
            }
            else if (currentInExchangeBand && !targetInExchangeBand && signX * currentRos.x < exchange.max_x + 0.01f)
            {
                // Exiting exchange zone from partner's side: slide horizontally back onto own side BEFORE leaving exchange Y-band.
                // Keep facing the fence: a turning chassis corner would stick out of the 900 mm zone past x = 0.
                targetRos = new Vector2(signX * 0.54f, signY * ExchangeLaneAbsY);
                targetYawRad = _identity.tagTeam == TagTeam.Tag1 ? -Mathf.PI * 0.5f : Mathf.PI * 0.5f;
                detouring = true;
            }
            else if (!targetInExchangeBand && !exchange.Contains(targetRos.x, targetRos.y))
            {
                if (_identity.fieldSide == FieldSide.Left) targetRos.x = Mathf.Min(targetRos.x, -0.44f);
                else targetRos.x = Mathf.Max(targetRos.x, 0.44f);
            }

            // Avoid cutting diagonally across the no-entry zone and its 90 mm timber frame.
            // Lateral margin 0.48m clears rotated chassis corners and keeps the hut stand (|x| >= 1.20m) outside;
            // Y margin 0.44m (|y| <= 1.365m) stays strictly inside the summit stand (|y| = 1.44m)
            RosBounds2D frame = _match.Config.GetNoEntryFrame(_identity.tagTeam);
            float neMinX = frame.min_x - 0.48f;
            float neMaxX = frame.max_x + 0.48f;
            float neMinY = frame.min_y - 0.44f;
            float neMaxY = frame.max_y + 0.44f;
            float frameHalfX = Mathf.Max(Mathf.Abs(frame.min_x), Mathf.Abs(frame.max_x));
            float frameFarAbsY = Mathf.Max(Mathf.Abs(frame.min_y), Mathf.Abs(frame.max_y));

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
                float detourX = signX * (frameHalfX + 0.73f);
                float detourY = signY * (frameFarAbsY + 0.635f);
                if (Mathf.Abs(currentRos.x) < frameHalfX + 0.59f)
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
            if (Mathf.Abs(yawErr) > 2.4f)
            {
                // Near-reversal: turn through the heading that points away from the tagmate boundary so the arm and
                // a carried bucket swing over the own side, not across x = 0.
                float outwardYaw = signX > 0f ? 0f : Mathf.PI;
                float toOutward = Mathf.DeltaAngle(currentYaw * Mathf.Rad2Deg, outwardYaw * Mathf.Rad2Deg) * Mathf.Deg2Rad;
                bool passesOutward = Mathf.Sign(toOutward) == Mathf.Sign(yawErr) && Mathf.Abs(toOutward) < Mathf.Abs(yawErr);
                if (!passesOutward) yawErr -= Mathf.Sign(yawErr) * 2f * Mathf.PI;
            }

            if (!detouring && dist <= posTol && Mathf.Abs(yawErr) <= yawTol)
            {
                _drive.SetExternalCommand(Vector3.zero, 0f);
                return true;
            }

            Vector2 desiredWorldRos = dist > 1e-4f ? delta.normalized * Mathf.Clamp(dist * 1.6f, 0.16f, 0.72f * SpeedScale) : Vector2.zero;

            // Repulsion from other robots to prevent deadlock
            var others = FindObjectsByType<KouroboRobotIdentity>();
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

        /// <summary>
        /// A tagmate-colored bucket already counts x5 on the own side (III-2 c), e.g. one the referees returned to the
        /// own storage after a retry (III-5-2), so it goes straight to Mt. Fuji.
        /// </summary>
        private bool HoldsTagmateColoredBucket()
        {
            return _mech.HeldBucket != null && _mech.HeldBucket.originSide != _identity.fieldSide;
        }

        /// <summary>
        /// Nearest usable prop of the own tag in the own storage. Tagmate-colored props come first: after a retry the
        /// referees put everything the robot held back in its own storage (III-5-2).
        /// </summary>
        private KouroboPropState FindStorageProp(PropKind kind)
        {
            RosBounds2D storage = _match.Config.GetStorageZone(_identity.tagTeam, _identity.fieldSide);
            // Allow a small margin around storage tape so a nudged ball near the edge is still collected
            float minX = storage.min_x - 0.35f;
            float maxX = storage.max_x + 0.35f;
            float minY = storage.min_y - 0.25f;
            float maxY = storage.max_y + 0.25f;
            var all = FindObjectsByType<KouroboPropState>();
            KouroboPropState best = null;
            float bestDist = float.MaxValue;
            bool bestIsTagmateColor = false;

            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != kind || p.IsHeldByRobot || p.IsUnusable) continue;
                if (p.originTag != _identity.tagTeam) continue;
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                if (r.z > 0.35f) continue; // Ignore props already placed on Hut or Summit
                if (r.x < minX || r.x > maxX || r.y < minY || r.y > maxY) continue;
                // A ball the referees returned inside a bucket rides along with that bucket
                if (kind == PropKind.Ball && IsInsideStandingBucket(p, all)) continue;

                bool tagmateColor = p.originSide != _identity.fieldSide;
                float d = Vector3.Distance(transform.position, p.transform.position);
                if ((tagmateColor && !bestIsTagmateColor) || (tagmateColor == bestIsTagmateColor && d < bestDist))
                {
                    bestDist = d;
                    best = p;
                    bestIsTagmateColor = tagmateColor;
                }
            }
            return best;
        }

        private static bool IsInsideStandingBucket(KouroboPropState ball, KouroboPropState[] all)
        {
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p != null && p.kind == PropKind.Bucket && !p.IsHeldByRobot && !p.IsRemovedFromPlay &&
                    p.ContainsBallCenter(ball.transform.position))
                    return true;
            }
            return false;
        }

        private KouroboPropState FindExchangeZoneProp(PropKind kind, bool partnerColorOnly)
        {
            RosBounds2D exchange = _match.Config.GetExchangeZone(_identity.tagTeam);
            var all = FindObjectsByType<KouroboPropState>();
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != kind || p.IsHeldByRobot || p.IsUnusable) continue;
                if (p.originTag != _identity.tagTeam) continue;
                if (partnerColorOnly && p.originSide == _identity.fieldSide) continue;
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                if (exchange.Contains(r.x, r.y)) return p;
            }
            return null;
        }
    }
}
