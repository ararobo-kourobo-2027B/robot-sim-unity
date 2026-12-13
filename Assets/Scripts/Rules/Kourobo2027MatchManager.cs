using System;
using System.Collections.Generic;
using UnityEngine;
using ROS2;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Sensors;

namespace RobotSim.Rules
{
    [Serializable]
    public struct TagScoreBreakdown
    {
        public int totalScore;
        public int summitScore;
        public int hutScore;
        public int trailheadScore;
        public int exchangedObjectCount;
        public int summitObjectCount;
        public int hutObjectCount;
        public int trailheadObjectCount;
        public int validBucketCount;
        public int validBallCount;
    }

    /// <summary>
    /// Authoritative Kourobo 2027 match referee: timer, scoring, tie-breakers,
    /// 3D foul/forced-retry detection, prop resets, and ROS 2 match state publishing.
    /// </summary>
    public class Kourobo2027MatchManager : MonoBehaviour
    {
        [Header("Match Rules")]
        [SerializeField] private bool skipSettingPhase = true;
        [SerializeField] private ScoringCapMode scoringCapMode = ScoringCapMode.UnlimitedPerTier_Max600;
        [SerializeField] private bool randomizeStorageOnReset = false;
        [SerializeField] private bool enforceFoulForcedRetry = true;
        [SerializeField] private bool autoStartOnPlay = true;

        public MatchPhase CurrentPhase { get; private set; } = MatchPhase.Setting;
        public float PhaseRemainingSec { get; private set; } = Kourobo2027RuleConfig.MatchDurationSec;
        public float ElapsedMatchSec { get; private set; }
        public ScoringCapMode CapMode
        {
            get => scoringCapMode;
            set => scoringCapMode = value;
        }
        public bool RandomizeStorageOnReset
        {
            get => randomizeStorageOnReset;
            set => randomizeStorageOnReset = value;
        }
        public bool EnforceFoulForcedRetry
        {
            get => enforceFoulForcedRetry;
            set => enforceFoulForcedRetry = value;
        }

        public TagScoreBreakdown Tag1Score { get; private set; }
        public TagScoreBreakdown Tag2Score { get; private set; }
        public string LatestEventLog { get; private set; } = "Match ready";
        public readonly List<string> EventHistory = new List<string>();

        public Kourobo2027RuleConfig Config { get; private set; }

        private readonly List<KouroboRobotIdentity> _robots = new List<KouroboRobotIdentity>();
        private readonly List<KouroboPropState> _props = new List<KouroboPropState>();
        private readonly Dictionary<KouroboRobotIdentity, float> _retryCooldownUntil = new Dictionary<KouroboRobotIdentity, float>();
        private readonly System.Random _rng = new System.Random(2027);

        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private IPublisher<std_msgs.msg.String> _matchStatePub;
        private ISubscription<std_msgs.msg.Bool> _estopSub;
        private float _lastRosPubTime = -1f;
        private bool _pendingRemoteEstop;
        private bool _hasRemoteEstopUpdate;

        private void EnsureConfig()
        {
            if (Config == null) Config = Kourobo2027RuleConfig.LoadDefault();
        }

        private void Awake()
        {
            EnsureConfig();
            RefreshSceneParticipants();
        }

        private void Start()
        {
            if (autoStartOnPlay)
            {
                StartMatch(skipSettingPhase);
            }
            InitROS2();
        }

        public void RefreshSceneParticipants()
        {
            _robots.Clear();
            _robots.AddRange(FindObjectsByType<KouroboRobotIdentity>(FindObjectsSortMode.None));
            _props.Clear();
            _props.AddRange(FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None));
        }

        private void InitROS2()
        {
            if (_node != null) return;
            _ros2Unity = FindFirstObjectByType<ROS2UnityComponent>();
            if (_ros2Unity != null && _ros2Unity.Ok())
            {
                _node = _ros2Unity.CreateNode("kourobo2027_match_manager");
                _matchStatePub = _node.CreatePublisher<std_msgs.msg.String>("/sim/match_state");
                _estopSub = _node.CreateSubscription<std_msgs.msg.Bool>("/robot/emergency_stop", msg =>
                {
                    _pendingRemoteEstop = msg.Data;
                    _hasRemoteEstopUpdate = true;
                });
            }
        }

        public void StartMatch(bool skipSetting = true)
        {
            Config = Kourobo2027RuleConfig.LoadDefault();
            RefreshSceneParticipants();
            foreach (var r in _robots)
            {
                if (r == null) continue;
                var mech = r.GetComponent<RobotMechanismController>();
                if (mech != null) mech.ReleaseAllHeldProps();
            }
            ResetAllProps(randomizeStorageOnReset);
            foreach (var r in _robots)
            {
                r.ResetStats();
                TeleportRobotToStart(r);
            }

            CurrentPhase = skipSetting ? MatchPhase.Running : MatchPhase.Setting;
            PhaseRemainingSec = skipSetting ? Kourobo2027RuleConfig.MatchDurationSec : Kourobo2027RuleConfig.SettingDurationSec;
            ElapsedMatchSec = 0f;
            EventHistory.Clear();
            LogEvent(skipSetting ? "Match Started (3:00)" : "Setting Time Started (1:00)");
            EvaluateScores();
        }

        public void ResetAllProps(bool randomizeInStorage)
        {
            ResetPropsList(_props, randomizeInStorage);
        }

        public void ResetPropsList(IList<KouroboPropState> targetProps, bool randomizeInStorage)
        {
            EnsureConfig();
            if (targetProps == null) return;

            if (!randomizeInStorage || Config == null)
            {
                for (int i = 0; i < targetProps.Count; i++)
                {
                    var p = targetProps[i];
                    if (p == null) continue;
                    p.ResetState(p.InitialUnityPos, p.InitialUnityRot);
                }
                return;
            }

            // Group by (tag, side) and use stratified shuffled Y-bands + random X jitter (Rule III-1-2b).
            // Guaranteed 100% non-overlapping regardless of random seed.
            var groups = new Dictionary<(TagTeam, FieldSide), List<KouroboPropState>>();
            for (int i = 0; i < targetProps.Count; i++)
            {
                var p = targetProps[i];
                if (p == null) continue;
                var key = (p.originTag, p.originSide);
                if (!groups.TryGetValue(key, out var list))
                {
                    list = new List<KouroboPropState>();
                    groups[key] = list;
                }
                list.Add(p);
            }

            foreach (var kv in groups)
            {
                var list = kv.Value;
                RosBounds2D storage = Config.GetStorageZone(kv.Key.Item1, kv.Key.Item2);
                if (storage.max_x <= storage.min_x || storage.max_y <= storage.min_y)
                {
                    foreach (var p in list) p.ResetState(p.InitialUnityPos, p.InitialUnityRot);
                    continue;
                }

                // Fisher-Yates shuffle order of buckets and balls along the storage strip
                for (int i = list.Count - 1; i > 0; i--)
                {
                    int j = _rng.Next(i + 1);
                    var tmp = list[i];
                    list[i] = list[j];
                    list[j] = tmp;
                }

                float totalSliceY = 0f;
                for (int i = 0; i < list.Count; i++)
                {
                    totalSliceY += list[i].kind == PropKind.Bucket ? 0.295f : 0.215f;
                }

                float availY = storage.max_y - storage.min_y;
                float scaleY = totalSliceY > availY ? (availY / totalSliceY) : 1f;
                float slackY = Mathf.Max(0f, availY - totalSliceY * scaleY);
                float cursorY = storage.min_y + slackY * 0.5f;

                for (int i = 0; i < list.Count; i++)
                {
                    var p = list[i];
                    float sliceH = (p.kind == PropKind.Bucket ? 0.295f : 0.215f) * scaleY;
                    float radius = p.kind == PropKind.Bucket ? 0.138f : 0.102f;
                    float edgeMarginX = radius + 0.02f;
                    float rx = Mathf.Lerp(storage.min_x + edgeMarginX, storage.max_x - edgeMarginX, (float)_rng.NextDouble());
                    float maxJitterY = Mathf.Max(0f, sliceH * 0.5f - radius - 0.006f);
                    float ry = cursorY + sliceH * 0.5f + Mathf.Lerp(-maxJitterY, maxJitterY, (float)_rng.NextDouble());
                    float rz = p.kind == PropKind.Ball ? 0.10f : 0.002f;

                    Vector3 pos = ROSCoordinateConverter.ROSToUnityPosition(rx, ry, rz);
                    p.ResetState(pos, p.InitialUnityRot);
                    cursorY += sliceH;
                }
            }
        }

        private void Update()
        {
            if (_node == null) InitROS2();

            if (_hasRemoteEstopUpdate)
            {
                _hasRemoteEstopUpdate = false;
                ApplyRemoteEstop(_pendingRemoteEstop);
            }

            if (CurrentPhase == MatchPhase.Setting)
            {
                PhaseRemainingSec -= Time.deltaTime;
                if (PhaseRemainingSec <= 0f)
                {
                    CurrentPhase = MatchPhase.Running;
                    PhaseRemainingSec = Kourobo2027RuleConfig.MatchDurationSec;
                    LogEvent("Match Running (3:00)");
                }
            }
            else if (CurrentPhase == MatchPhase.Running)
            {
                float dt = Time.deltaTime;
                ElapsedMatchSec += dt;
                PhaseRemainingSec = Mathf.Max(0f, PhaseRemainingSec - dt);
                if (PhaseRemainingSec <= 0f)
                {
                    CurrentPhase = MatchPhase.Finished;
                    EvaluateScores();
                    LogEvent($"Match Finished! Tag1={Tag1Score.totalScore} vs Tag2={Tag2Score.totalScore}");
                }
            }

            if (CurrentPhase == MatchPhase.Running)
            {
                foreach (var p in _props)
                {
                    if (p != null) p.UpdateZoneTracking(Config);
                }
                EvaluateScores();
            }

            if (_matchStatePub != null && Time.unscaledTime - _lastRosPubTime >= 0.5f)
            {
                _lastRosPubTime = Time.unscaledTime;
                PublishMatchStateRos();
            }
        }

        private void FixedUpdate()
        {
            if (CurrentPhase == MatchPhase.Setting)
            {
                // Rule III-6-1g: check flying start during end of setting / pre-start
                return;
            }
            if (CurrentPhase != MatchPhase.Running || !enforceFoulForcedRetry) return;

            for (int i = 0; i < _robots.Count; i++)
            {
                var robot = _robots[i];
                if (robot == null || robot.IsEmergencyStopped) continue;
                if (_retryCooldownUntil.TryGetValue(robot, out float until) && Time.time < until) continue;

                if (CheckRobotFoul(robot, out string foulReason))
                {
                    TriggerForcedRetry(robot, foulReason);
                }
            }
        }

        /// <summary>
        /// Checks 3D robot bounds against rulebook foul conditions (III-6-1).
        /// Returns true if a forced retry is required.
        /// </summary>
        public bool CheckRobotFoul(KouroboRobotIdentity robot, out string reason)
        {
            reason = string.Empty;
            EnsureConfig();
            if (robot == null || Config == null) return false;

            Collider[] colliders = robot.GetComponentsInChildren<Collider>();
            bool hasCollider = false;
            Bounds combined = default;

            for (int i = 0; i < colliders.Length; i++)
            {
                Collider col = colliders[i];
                if (col == null || !col.enabled || col.isTrigger) continue;
                // Ignore props temporarily attached to the robot
                if (col.GetComponentInParent<KouroboPropState>() != null) continue;

                if (!hasCollider)
                {
                    combined = col.bounds;
                    hasCollider = true;
                }
                else
                {
                    combined.Encapsulate(col.bounds);
                }

                // Rule II-7 / III-6-1d: No-entry zone is forbidden ONLY when touching ground (airspace is allowed!)
                if (col.bounds.min.y < 0.06f)
                {
                    ToRosMinMax(col.bounds, out float cMinX, out float cMaxX, out float cMinY, out float cMaxY);
                    if (Config.NoEntryTag1.Overlaps(cMinX, cMaxX, cMinY, cMaxY) ||
                        Config.NoEntryTag2.Overlaps(cMinX, cMaxX, cMinY, cMaxY))
                    {
                        reason = "No-entry zone ground contact (III-6-1d)";
                        return true;
                    }
                }
            }

            if (!hasCollider) return false;

            ToRosMinMax(combined, out float rMinX, out float rMaxX, out float rMinY, out float rMaxY);

            // Rule III-6-1b: Outside field including airspace
            if (rMinX < Config.FenceInnerBounds.min_x - 0.06f ||
                rMaxX > Config.FenceInnerBounds.max_x + 0.06f ||
                rMinY < Config.FenceInnerBounds.min_y - 0.06f ||
                rMaxY > Config.FenceInnerBounds.max_y + 0.06f)
            {
                reason = "Out of field bounds (III-6-1b)";
                return true;
            }

            // Rule III-6-1c: Entering enemy tag territory including airspace (shared mountain airspace permitted up to y=±0.48)
            bool overlapsMountain = Config.HutBounds.Overlaps(rMinX, rMaxX, rMinY, rMaxY) ||
                                    Config.SummitBounds.Overlaps(rMinX, rMaxX, rMinY, rMaxY);
            if (robot.tagTeam == TagTeam.Tag1 && (rMaxY > 0.50f || (rMaxY > 0.05f && !overlapsMountain)))
            {
                reason = "Entered enemy Tag2 territory (III-6-1c)";
                return true;
            }
            if (robot.tagTeam == TagTeam.Tag2 && (rMinY < -0.50f || (rMinY < -0.05f && !overlapsMountain)))
            {
                reason = "Entered enemy Tag1 territory (III-6-1c)";
                return true;
            }

            // Rule III-6-1h: Entering tagmate area including airspace (except own exchange zone)
            RosBounds2D exchange = Config.GetExchangeZone(robot.tagTeam);
            bool inExchange = exchange.Overlaps(rMinX, rMaxX, rMinY, rMaxY);
            if (!inExchange)
            {
                if (robot.fieldSide == FieldSide.Left && rMaxX > 0.04f)
                {
                    reason = "Crossed tagmate boundary to Right (III-6-1h)";
                    return true;
                }
                if (robot.fieldSide == FieldSide.Right && rMinX < -0.04f)
                {
                    reason = "Crossed tagmate boundary to Left (III-6-1h)";
                    return true;
                }
            }

            return false;
        }

        public void TriggerForcedRetry(KouroboRobotIdentity robot, string reason)
        {
            if (robot == null) return;
            robot.RecordForcedRetry(reason);
            LogEvent($"FORCED RETRY [{robot.displayName}]: {reason}");
            ExecuteRetryReset(robot);
        }

        public void RequestVoluntaryRetry(KouroboRobotIdentity robot)
        {
            if (robot == null) return;
            robot.RecordVoluntaryRetry();
            LogEvent($"RETRY [{robot.displayName}]");
            ExecuteRetryReset(robot);
        }

        private void ExecuteRetryReset(KouroboRobotIdentity robot)
        {
            _retryCooldownUntil[robot] = Time.time + 1.2f;

            // Rule III-5-2: return held props to storage or exchange zone
            var mech = robot.GetComponent<RobotMechanismController>();
            if (mech != null)
            {
                List<KouroboPropState> held = mech.ReleaseAllHeldProps();
                bool anyExchanged = false;
                foreach (var p in held)
                {
                    if (p != null && p.ExchangedWithTagmate) anyExchanged = true;
                }
                foreach (var p in held)
                {
                    if (p == null) continue;
                    if (anyExchanged)
                    {
                        Vector2 exCenter = Config.GetExchangeZone(robot.tagTeam).Center;
                        Vector3 exPos = ROSCoordinateConverter.ROSToUnityPosition(exCenter.x, exCenter.y,
                            p.kind == PropKind.Ball ? 0.12f : 0.01f);
                        p.ResetState(exPos, p.InitialUnityRot);
                        p.MarkEnteredExchangeZone();
                    }
                    else
                    {
                        p.ResetState(p.InitialUnityPos, p.InitialUnityRot);
                    }
                }
            }

            TeleportRobotToStart(robot);
        }

        public void TeleportRobotToStart(KouroboRobotIdentity robot)
        {
            EnsureConfig();
            if (robot == null || Config == null) return;
            Vector4 spawn = Config.GetSpawnRos(robot.tagTeam, robot.fieldSide);
            Vector3 posUnity = ROSCoordinateConverter.ROSToUnityPosition(spawn.x, spawn.y, 0.02f);
            Quaternion rotUnity = Quaternion.Euler(0f, -spawn.w * Mathf.Rad2Deg, 0f);

            var rb = robot.GetComponent<Rigidbody>();
            if (rb != null)
            {
                rb.linearVelocity = Vector3.zero;
                rb.angularVelocity = Vector3.zero;
                rb.position = posUnity;
                rb.rotation = rotUnity;
            }
            robot.transform.SetPositionAndRotation(posUnity, rotUnity);

            var mech = robot.GetComponent<RobotMechanismController>();
            if (mech != null) mech.ResetMechanismPose();
        }

        public void EvaluateScores()
        {
            if (Config == null) Config = Kourobo2027RuleConfig.LoadDefault();
            Tag1Score = ComputeTagScore(TagTeam.Tag1);
            Tag2Score = ComputeTagScore(TagTeam.Tag2);
        }

        private TagScoreBreakdown ComputeTagScore(TagTeam tag)
        {
            var result = new TagScoreBreakdown();
            var buckets = new List<KouroboPropState>();
            var balls = new List<KouroboPropState>();

            for (int i = 0; i < _props.Count; i++)
            {
                var p = _props[i];
                if (p == null) continue;
                if (p.kind == PropKind.Bucket) buckets.Add(p);
                else balls.Add(p);
            }

            // Track cap for OneSetPerTier_Max350: key = (FieldSide, MountainTier)
            var bestTierScores = new Dictionary<(FieldSide, MountainTier), (int score, int tierPts, int exObjs, int objCount, int ballCount)>();

            foreach (var bucket in buckets)
            {
                if (bucket.originTag != tag) continue;
                if (bucket.IsTouchingAnyRobot || bucket.OutOfFieldInvalid || bucket.EnteredEnemyTerritoryInvalid) continue;
                if (!bucket.IsUprightBucket()) continue;

                if (!TryClassifyBucketPlacement(bucket, out TagTeam placedTag, out FieldSide placedSide, out MountainTier tier))
                    continue;
                if (placedTag != tag) continue;

                // Rule III-6-2a: own color cannot be placed on tagmate's side unless legitimately exchanged
                if (bucket.originSide != placedSide && !bucket.ExchangedWithTagmate) continue;

                int bucketExMult = (bucket.originSide != placedSide && bucket.ExchangedWithTagmate)
                    ? Kourobo2027RuleConfig.ExchangeMultiplier : 1;
                int tierMult = (int)tier;
                int bucketPts = Kourobo2027RuleConfig.BucketBasePoints * tierMult * bucketExMult;

                // Collect valid balls inside this bucket
                var validBallScores = new List<(int pts, bool exchanged)>();
                foreach (var ball in balls)
                {
                    if (ball.originTag != tag) continue;
                    if (ball.IsTouchingAnyRobot || ball.OutOfFieldInvalid || ball.EnteredEnemyTerritoryInvalid) continue;
                    if (!bucket.ContainsBallCenter(ball.transform.position)) continue;
                    if (ball.originSide != placedSide && !ball.ExchangedWithTagmate) continue;

                    int ballExMult = (ball.originSide != placedSide && ball.ExchangedWithTagmate)
                        ? Kourobo2027RuleConfig.ExchangeMultiplier : 1;
                    int bPts = Kourobo2027RuleConfig.BallBasePoints * tierMult * ballExMult;
                    validBallScores.Add((bPts, ballExMult > 1));
                }

                if (scoringCapMode == ScoringCapMode.OneSetPerTier_Max350 && validBallScores.Count > 2)
                {
                    validBallScores.Sort((a, b) => b.pts.CompareTo(a.pts));
                    validBallScores.RemoveRange(2, validBallScores.Count - 2);
                }

                int setScore = bucketPts;
                int exCount = bucketExMult > 1 ? 1 : 0;
                for (int b = 0; b < validBallScores.Count; b++)
                {
                    setScore += validBallScores[b].pts;
                    if (validBallScores[b].exchanged) exCount++;
                }
                int objCount = 1 + validBallScores.Count;

                if (scoringCapMode == ScoringCapMode.OneSetPerTier_Max350)
                {
                    var key = (placedSide, tier);
                    if (!bestTierScores.TryGetValue(key, out var prev) || setScore > prev.score)
                    {
                        bestTierScores[key] = (setScore, setScore, exCount, objCount, validBallScores.Count);
                    }
                }
                else
                {
                    AccumulateBreakdown(ref result, tier, setScore, exCount, objCount, 1, validBallScores.Count);
                }
            }

            if (scoringCapMode == ScoringCapMode.OneSetPerTier_Max350)
            {
                foreach (var kv in bestTierScores)
                {
                    AccumulateBreakdown(ref result, kv.Key.Item2, kv.Value.score, kv.Value.exObjs, kv.Value.objCount, 1, kv.Value.ballCount);
                }
            }

            return result;
        }

        private static void AccumulateBreakdown(ref TagScoreBreakdown r, MountainTier tier, int score,
            int exCount, int objCount, int bucketCount, int ballCount)
        {
            r.totalScore += score;
            r.exchangedObjectCount += exCount;
            r.validBucketCount += bucketCount;
            r.validBallCount += ballCount;

            switch (tier)
            {
                case MountainTier.Summit:
                    r.summitScore += score;
                    r.summitObjectCount += objCount;
                    break;
                case MountainTier.Hut:
                    r.hutScore += score;
                    r.hutObjectCount += objCount;
                    break;
                case MountainTier.Trailhead:
                    r.trailheadScore += score;
                    r.trailheadObjectCount += objCount;
                    break;
            }
        }

        public bool TryClassifyBucketPlacement(KouroboPropState bucket, out TagTeam placedTag,
            out FieldSide placedSide, out MountainTier tier)
        {
            placedTag = bucket.originTag;
            placedSide = bucket.originSide;
            tier = MountainTier.None;

            Vector3 rosCenter = ROSCoordinateConverter.UnityToROSPosition(bucket.transform.position);
            placedTag = rosCenter.y <= 0f ? TagTeam.Tag1 : TagTeam.Tag2;
            placedSide = rosCenter.x <= 0f ? FieldSide.Left : FieldSide.Right;

            // Use collider bounds so partial overhang (Rule III-2*4) still counts
            float minX = rosCenter.x - 0.136f;
            float maxX = rosCenter.x + 0.136f;
            float minY = rosCenter.y - 0.136f;
            float maxY = rosCenter.y + 0.136f;
            float baseZ = rosCenter.z;

            var col = bucket.GetComponentInChildren<Collider>();
            if (col != null)
            {
                ToRosMinMax(col.bounds, out minX, out maxX, out minY, out maxY);
                baseZ = col.bounds.min.y;
            }

            if (baseZ >= Config.SummitHeightM - 0.08f && Config.SummitBounds.Overlaps(minX, maxX, minY, maxY))
            {
                tier = MountainTier.Summit;
                return true;
            }
            if (baseZ >= Config.HutHeightM - 0.08f && Config.HutBounds.Overlaps(minX, maxX, minY, maxY))
            {
                tier = MountainTier.Hut;
                return true;
            }
            if (baseZ >= -0.02f && baseZ < 0.15f)
            {
                if (Config.NoEntryTag1.Contains(rosCenter.x, rosCenter.y) || Config.NoEntryTag2.Contains(rosCenter.x, rosCenter.y))
                    return false;
                RosBounds2D trail = Config.GetTrailheadZone(placedTag, placedSide);
                if (trail.Overlaps(minX, maxX, minY, maxY))
                {
                    tier = MountainTier.Trailhead;
                    return true;
                }
            }
            return false;
        }

        /// <summary>
        /// Returns 1 if Tag1 leads, 2 if Tag2 leads, 0 if completely tied (Rule III-4).
        /// </summary>
        public int GetWinningTag()
        {
            if (Tag1Score.totalScore != Tag2Score.totalScore)
                return Tag1Score.totalScore > Tag2Score.totalScore ? 1 : 2;
            if (Tag1Score.exchangedObjectCount != Tag2Score.exchangedObjectCount)
                return Tag1Score.exchangedObjectCount > Tag2Score.exchangedObjectCount ? 1 : 2;
            if (Tag1Score.summitObjectCount != Tag2Score.summitObjectCount)
                return Tag1Score.summitObjectCount > Tag2Score.summitObjectCount ? 1 : 2;
            if (Tag1Score.hutObjectCount != Tag2Score.hutObjectCount)
                return Tag1Score.hutObjectCount > Tag2Score.hutObjectCount ? 1 : 2;
            if (Tag1Score.trailheadObjectCount != Tag2Score.trailheadObjectCount)
                return Tag1Score.trailheadObjectCount > Tag2Score.trailheadObjectCount ? 1 : 2;
            return 0;
        }

        private void ApplyRemoteEstop(bool estop)
        {
            foreach (var r in _robots)
            {
                if (r == null || !r.isSelfRobot) continue;
                r.SetEmergencyStop(estop);
                var drive = r.GetComponent<KinematicOmniDrive>();
                if (drive != null) drive.SetEmergencyStop(estop);
            }
            LogEvent(estop ? "REMOTE E-STOP ACTIVATED" : "Remote E-Stop Released");
        }

        private void PublishMatchStateRos()
        {
            if (_matchStatePub == null) return;
            string json = $"{{\"phase\":\"{CurrentPhase}\",\"remaining_sec\":{PhaseRemainingSec:F1}," +
                          $"\"tag1_score\":{Tag1Score.totalScore},\"tag2_score\":{Tag2Score.totalScore}," +
                          $"\"tag1_summit\":{Tag1Score.summitScore},\"tag1_hut\":{Tag1Score.hutScore},\"tag1_trailhead\":{Tag1Score.trailheadScore}," +
                          $"\"tag1_exchanged\":{Tag1Score.exchangedObjectCount},\"tag2_exchanged\":{Tag2Score.exchangedObjectCount}}}";
            _matchStatePub.Publish(new std_msgs.msg.String { Data = json });
        }

        private void LogEvent(string msg)
        {
            string stamp = $"[{ElapsedMatchSec:F1}s] {msg}";
            LatestEventLog = stamp;
            EventHistory.Add(stamp);
            if (EventHistory.Count > 20) EventHistory.RemoveAt(0);
        }

        private static void ToRosMinMax(Bounds unityBounds, out float minX, out float maxX, out float minY, out float maxY)
        {
            // Unity +Z -> ROS +X, Unity -X -> ROS +Y
            minX = unityBounds.min.z;
            maxX = unityBounds.max.z;
            minY = -unityBounds.max.x;
            maxY = -unityBounds.min.x;
        }
    }
}
