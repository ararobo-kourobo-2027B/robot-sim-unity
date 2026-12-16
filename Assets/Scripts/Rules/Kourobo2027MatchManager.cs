using System;
using System.Collections.Generic;
using System.Threading;
using UnityEngine;
using ROS2;
using RobotSim.AI;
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
        /// <summary>
        /// How many of the 6 places (summit, hut and trailhead on both teams' sides) hold an exchanged bucket with
        /// 2 exchanged balls; 6 is the "V goal" (III-4).
        /// </summary>
        public int vGoalSetCount;
    }

    /// <summary>
    /// Authoritative Kourobo 2027 match referee (rulebook ver2, 2026-12-13): timer, scoring, V goal, tie-breakers,
    /// 3D foul/forced-retry detection, unusable objects, prop resets, and ROS 2 match state publishing.
    /// </summary>
    public class Kourobo2027MatchManager : MonoBehaviour
    {
        // A collider whose bottom is below this height touches the floor (III-6-1 d).
        private const float GroundContactHeightM = 0.06f;
        private const float OutOfFieldToleranceM = 0.06f;
        // Slack for the line tape on the boundary between the tags (y = 0).
        private const float TagBoundaryToleranceM = 0.05f;
        // Zones include their own tape (II-10), and the tagmate boundary (x = 0) is the desk seam or a timber, so
        // their edges only need numerical slack.
        private const float ZoneEdgeToleranceM = 0.01f;
        // A robot part this close above a top surface (timber, upper summit desk, hut box) touches it (III-6-1 d, h, o).
        private const float TopContactToleranceM = 0.006f;
        // How far a part must reach over a face onto a footprint to be on it rather than against the face.
        private const float FootprintPenetrationM = 0.01f;
        // Desk top boards and the hut lid: a part lower than this under a top surface is beside the furniture.
        private const float TopBoardDepthM = 0.04f;
        // A bucket bottom this close to a tier surface stands on it (III-2 *4).
        private const float SurfaceContactToleranceM = 0.03f;
        // A bucket sticking out over the center line by more than this does not count (III-2 *6).
        private const float CenterLineToleranceM = 0.002f;

        [Header("Match Rules")]
        [SerializeField] private bool skipSettingPhase = true;
        [SerializeField] private ScoringCapMode scoringCapMode = ScoringCapMode.UnlimitedPerTier_Max600;
        [SerializeField] private bool randomizeStorageOnReset = false;
        [SerializeField] private bool enforceFoulForcedRetry = true;
        [Tooltip("III-3: end the match when a tag reaches the V goal (final tournament). Off: play on for judging (qualifying rounds).")]
        [SerializeField] private bool endMatchOnVGoal = false;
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
        public bool EndMatchOnVGoal
        {
            get => endMatchOnVGoal;
            set => endMatchOnVGoal = value;
        }

        /// <summary>The tag (1 or 2) that reached the V goal first, which wins whatever the score (III-4); 0 if none.</summary>
        public int VGoalTag { get; private set; }
        public float VGoalTimeSec { get; private set; }
        private bool _vGoalByBothTags;

        public TagScoreBreakdown Tag1Score { get; private set; }
        public TagScoreBreakdown Tag2Score { get; private set; }
        public string LatestEventLog { get; private set; } = "Match ready";
        public readonly List<string> EventHistory = new List<string>();

        public Kourobo2027RuleConfig Config { get; private set; }

        private readonly List<KouroboRobotIdentity> _robots = new List<KouroboRobotIdentity>();
        private readonly List<KouroboPropState> _props = new List<KouroboPropState>();
        private readonly Dictionary<KouroboRobotIdentity, float> _retryCooldownUntil = new Dictionary<KouroboRobotIdentity, float>();
        private readonly System.Random _rng = new System.Random(2027);

        private sealed class PendingServiceOp
        {
            public bool ResetMatch;
            public bool RandomizeStorage;
            public ManualResetEventSlim Done;
            public bool Abandoned;
            public bool Succeeded;
            public string Message;
        }

        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private IPublisher<std_msgs.msg.String> _matchStatePub;
        private ISubscription<std_msgs.msg.Bool> _estopSub;
        private IService<std_srvs.srv.SetBool_Request, std_srvs.srv.SetBool_Response> _resetMatchSrv;
        private IService<std_srvs.srv.Trigger_Request, std_srvs.srv.Trigger_Response> _randomizeStorageSrv;
        private readonly object _serviceLock = new object();
        private readonly Queue<PendingServiceOp> _pendingServiceOps = new Queue<PendingServiceOp>();
        private volatile bool _isDestroyed;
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
            _robots.AddRange(FindObjectsByType<KouroboRobotIdentity>());
            _props.Clear();
            _props.AddRange(FindObjectsByType<KouroboPropState>());
        }

        /// <summary>
        /// Referees only these robots and props instead of everything in the scene (Edit Mode checks and scripted
        /// scenarios, so they never touch the scene's own props).
        /// </summary>
        public void UseParticipants(IEnumerable<KouroboRobotIdentity> robots, IEnumerable<KouroboPropState> props)
        {
            _robots.Clear();
            if (robots != null) _robots.AddRange(robots);
            _props.Clear();
            if (props != null) _props.AddRange(props);
        }

        private void InitROS2()
        {
            if (_node != null) return;
            _ros2Unity = FindAnyObjectByType<ROS2UnityComponent>();
            if (_ros2Unity != null && _ros2Unity.Ok())
            {
                _node = _ros2Unity.CreateNode("kourobo2027_match_manager");
                _matchStatePub = _node.CreatePublisher<std_msgs.msg.String>("/sim/match_state");
                _estopSub = _node.CreateSubscription<std_msgs.msg.Bool>("/robot/emergency_stop", msg =>
                {
                    _pendingRemoteEstop = msg.Data;
                    _hasRemoteEstopUpdate = true;
                });
                _resetMatchSrv = _node.CreateService<std_srvs.srv.SetBool_Request, std_srvs.srv.SetBool_Response>(
                    "/sim/reset_match", HandleResetMatchService);
                _randomizeStorageSrv = _node.CreateService<std_srvs.srv.Trigger_Request, std_srvs.srv.Trigger_Response>(
                    "/sim/randomize_storage", HandleRandomizeStorageService);
            }
        }

        private std_srvs.srv.SetBool_Response HandleResetMatchService(std_srvs.srv.SetBool_Request req)
        {
            (bool ok, string msg) = DispatchServiceOnMainThread(resetMatch: true, randomizeStorage: req != null && req.Data);
            return new std_srvs.srv.SetBool_Response { Success = ok, Message = msg };
        }

        private std_srvs.srv.Trigger_Response HandleRandomizeStorageService(std_srvs.srv.Trigger_Request req)
        {
            (bool ok, string msg) = DispatchServiceOnMainThread(resetMatch: false, randomizeStorage: true);
            return new std_srvs.srv.Trigger_Response { Success = ok, Message = msg };
        }

        private (bool ok, string msg) DispatchServiceOnMainThread(bool resetMatch, bool randomizeStorage)
        {
            if (_isDestroyed) return (false, "MatchManager is destroyed");
            var op = new PendingServiceOp
            {
                ResetMatch = resetMatch,
                RandomizeStorage = randomizeStorage,
                Done = new ManualResetEventSlim(false)
            };
            lock (_serviceLock)
            {
                if (_isDestroyed)
                {
                    op.Done.Dispose();
                    return (false, "MatchManager is destroyed");
                }
                _pendingServiceOps.Enqueue(op);
            }

            if (!op.Done.Wait(2000))
            {
                lock (_serviceLock)
                {
                    op.Abandoned = true;
                    if (op.Done.IsSet) op.Done.Dispose();
                }
                return (false, "Timed out waiting for Unity main thread");
            }

            bool ok = op.Succeeded;
            string msg = op.Message ?? string.Empty;
            op.Done.Dispose();
            return (ok, msg);
        }

        private void ProcessPendingServiceOps()
        {
            while (true)
            {
                PendingServiceOp op;
                lock (_serviceLock)
                {
                    if (_pendingServiceOps.Count == 0) break;
                    op = _pendingServiceOps.Dequeue();
                }

                try
                {
                    if (op.ResetMatch)
                    {
                        ResetMatchWithStorageMode(op.RandomizeStorage);
                        op.Message = $"Match reset (randomize_storage={op.RandomizeStorage})";
                    }
                    else
                    {
                        RandomizeStoragePropsNow();
                        op.Message = "Storage props randomized";
                    }
                    op.Succeeded = true;
                }
                catch (Exception ex)
                {
                    op.Succeeded = false;
                    op.Message = ex.Message;
                }
                finally
                {
                    lock (_serviceLock)
                    {
                        op.Done.Set();
                        if (op.Abandoned) op.Done.Dispose();
                    }
                }
            }
        }

        private void OnDestroy()
        {
            _isDestroyed = true;
            lock (_serviceLock)
            {
                while (_pendingServiceOps.Count > 0)
                {
                    var op = _pendingServiceOps.Dequeue();
                    op.Succeeded = false;
                    op.Message = "Shutting down";
                    op.Done.Set();
                    if (op.Abandoned) op.Done.Dispose();
                }
            }
        }

        public void ResetMatchWithStorageMode(bool randomizeStorage)
        {
            randomizeStorageOnReset = randomizeStorage;
            StartMatch(skipSettingPhase);
            foreach (var ai in FindObjectsByType<KouroboMatchRobotAI>())
            {
                if (ai != null) ai.ResetAI();
            }
        }

        public void RandomizeStoragePropsNow()
        {
            EnsureConfig();
            RefreshSceneParticipants();
            foreach (var r in _robots)
            {
                if (r == null) continue;
                var mech = r.GetComponent<RobotMechanismController>();
                if (mech != null) mech.ReleaseAllHeldProps();
            }
            ResetAllProps(randomizeInStorage: true);
            LogEvent("Storage Props Randomized");
            EvaluateScores();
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
            VGoalTag = 0;
            VGoalTimeSec = 0f;
            _vGoalByBothTags = false;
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
                    p.ResetState(pos, p.InitialUnityRot, updateInitialPose: false);
                    cursorY += sliceH;
                }
            }
        }

        private void Update()
        {
            if (_node == null) InitROS2();

            ProcessPendingServiceOps();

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
                UpdatePropRules();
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
        /// Checks each robot collider against the rulebook ver2 foul conditions (III-6-1).
        /// Returns true if a forced retry is required.
        /// </summary>
        public bool CheckRobotFoul(KouroboRobotIdentity robot, out string reason)
        {
            reason = string.Empty;
            EnsureConfig();
            if (robot == null || Config == null) return false;

            RosBounds2D mountain = Config.MountainSharedBounds;
            RosBounds2D exchange = Config.GetExchangeZone(robot.tagTeam);
            RosBounds2D divider = Config.GetDivider(robot.tagTeam);
            RosBounds2D fence = Config.FenceInnerBounds;
            RosBounds2D summit = Config.SummitBounds;
            IReadOnlyList<RosBounds2D> timbers = Config.TimberFootprints;
            float timberTop = Config.TimberHeightM;
            bool left = robot.fieldSide == FieldSide.Left;
            Collider[] colliders = robot.GetComponentsInChildren<Collider>();

            for (int i = 0; i < colliders.Length; i++)
            {
                Collider col = colliders[i];
                if (col == null || !col.enabled || col.isTrigger) continue;
                // Ignore props temporarily attached to the robot
                if (col.GetComponentInParent<KouroboPropState>() != null) continue;

                ToRosMinMax(col.bounds, out float minX, out float maxX, out float minY, out float maxY);
                float minZ = col.bounds.min.y;

                // III-6-1 b: outside the field including its airspace
                if (minX < fence.min_x - OutOfFieldToleranceM || maxX > fence.max_x + OutOfFieldToleranceM ||
                    minY < fence.min_y - OutOfFieldToleranceM || maxY > fence.max_y + OutOfFieldToleranceM)
                {
                    reason = "Out of field bounds (III-6-1b)";
                    return true;
                }

                // II-7 / III-6-1 d: touching the floor of a no-entry zone
                if (minZ < GroundContactHeightM &&
                    (Config.NoEntryTag1.Overlaps(minX, maxX, minY, maxY) || Config.NoEntryTag2.Overlaps(minX, maxX, minY, maxY)))
                {
                    reason = "No-entry zone ground contact (III-6-1d)";
                    return true;
                }

                // II-1 / II-7 / III-6-1 d, h: the 90 mm timbers (tagmate boundary, no-entry frames) may be touched only
                // on the own-side or outer face. A part that reaches onto a timber's footprint below its top is on it.
                if (minZ < timberTop + TopContactToleranceM)
                {
                    for (int t = 0; t < timbers.Count; t++)
                    {
                        if (PenetratesFootprint(timbers[t], minX, maxX, minY, maxY, FootprintPenetrationM))
                        {
                            reason = "Touched the top of a 90mm timber (III-6-1d/h)";
                            return true;
                        }
                    }

                    if (TouchesNoEntryInnerFace(Config.NoEntryTag1, true, minX, maxX, minY, maxY) ||
                        TouchesNoEntryInnerFace(Config.NoEntryTag2, false, minX, maxX, minY, maxY))
                    {
                        reason = "Touched the inner face of the no-entry frame (III-6-1d)";
                        return true;
                    }
                }

                // II-6 / III-6-1 o: the top of the upper summit desks and of the hut boxes must not be touched
                if (minZ < Config.SummitHeightM + TopContactToleranceM && minZ > Config.SummitHeightM - TopBoardDepthM &&
                    PenetratesFootprint(summit, minX, maxX, minY, maxY, FootprintPenetrationM))
                {
                    reason = "Touched the top of the summit desk (III-6-1o)";
                    return true;
                }
                if (minZ < Config.HutHeightM + TopContactToleranceM && minZ > Config.HutHeightM - TopBoardDepthM &&
                    (PenetratesFootprint(Config.GetHutBox(FieldSide.Left), minX, maxX, minY, maxY, FootprintPenetrationM) ||
                     PenetratesFootprint(Config.GetHutBox(FieldSide.Right), minX, maxX, minY, maxY, FootprintPenetrationM)))
                {
                    reason = "Touched the top of the hut (III-6-1o)";
                    return true;
                }

                // II-6 / III-6-1 k: nothing may go under the lower summit desk
                if (minZ < Config.LowerDeskTopM - TopBoardDepthM &&
                    PenetratesFootprint(summit, minX, maxX, minY, maxY, 2f * FootprintPenetrationM))
                {
                    reason = "Went under the lower summit desk (III-6-1k)";
                    return true;
                }

                // III-6-1 c / II-1: Mt. Fuji has no front-back boundary between the tags, but nothing may go past it
                // into the enemy territory or its airspace.
                bool crossesTagBoundary = robot.tagTeam == TagTeam.Tag1
                    ? maxY > TagBoundaryToleranceM
                    : minY < -TagBoundaryToleranceM;
                if (crossesTagBoundary)
                {
                    bool beyondMountain = robot.tagTeam == TagTeam.Tag1
                        ? maxY > mountain.max_y + ZoneEdgeToleranceM
                        : minY < mountain.min_y - ZoneEdgeToleranceM;
                    if (beyondMountain || minX < mountain.min_x - ZoneEdgeToleranceM || maxX > mountain.max_x + ZoneEdgeToleranceM)
                    {
                        reason = robot.tagTeam == TagTeam.Tag1
                            ? "Entered enemy Tag2 territory (III-6-1c)"
                            : "Entered enemy Tag1 territory (III-6-1c)";
                        return true;
                    }
                }

                // II-1 / II-6 / II-7 / III-6-1 h, k: nothing may cross x = 0 into the tagmate's area or its airspace,
                // on Mt. Fuji (the desk seam) and over the no-entry zones too. Exceptions: the exchange zone, and the
                // airspace above the tagmate-boundary timber up to its far face.
                bool crossesTagmateBoundary = left ? maxX > ZoneEdgeToleranceM : minX < -ZoneEdgeToleranceM;
                if (crossesTagmateBoundary)
                {
                    bool insideExchange = minY >= exchange.min_y - ZoneEdgeToleranceM && maxY <= exchange.max_y + ZoneEdgeToleranceM &&
                        (left ? maxX <= exchange.max_x + ZoneEdgeToleranceM : minX >= exchange.min_x - ZoneEdgeToleranceM);
                    RosBounds2D exchangeAndDivider = exchange.Union(divider);
                    bool overDivider = minZ >= timberTop &&
                        minY >= exchangeAndDivider.min_y - ZoneEdgeToleranceM && maxY <= exchangeAndDivider.max_y + ZoneEdgeToleranceM &&
                        (left ? maxX <= divider.max_x + ZoneEdgeToleranceM : minX >= divider.min_x - ZoneEdgeToleranceM);
                    if (!insideExchange && !overDivider)
                    {
                        reason = left
                            ? "Crossed tagmate boundary to Right (III-6-1h/k)"
                            : "Crossed tagmate boundary to Left (III-6-1h/k)";
                        return true;
                    }
                }
            }

            return false;
        }

        /// <summary>True if the box reaches more than <paramref name="depth"/> onto the footprint along both axes.</summary>
        private static bool PenetratesFootprint(RosBounds2D f, float minX, float maxX, float minY, float maxY, float depth)
        {
            return Mathf.Min(maxX, f.max_x) - Mathf.Max(minX, f.min_x) > depth &&
                   Mathf.Min(maxY, f.max_y) - Mathf.Max(minY, f.min_y) > depth;
        }

        private static bool TouchesNoEntryInnerFace(RosBounds2D noEntry, bool isTag1, float minX, float maxX, float minY, float maxY)
        {
            if (!noEntry.Overlaps(minX, maxX, minY, maxY)) return false;
            bool touchesSide = minX <= noEntry.min_x + TopContactToleranceM || maxX >= noEntry.max_x - TopContactToleranceM;
            bool touchesFar = isTag1
                ? minY <= noEntry.min_y + TopContactToleranceM
                : maxY >= noEntry.max_y - TopContactToleranceM;
            return touchesSide || touchesFar;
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
            EnsureConfig();
            _retryCooldownUntil[robot] = Time.time + 1.2f;

            // III-5-2: everything the robot held goes back to its own team's storage, tagmate-colored props too, and a
            // bucket with its balls still inside. Unusable props are taken off the field instead.
            var mech = robot.GetComponent<RobotMechanismController>();
            if (mech != null)
            {
                List<KouroboPropState> held = mech.ReleaseAllHeldProps();
                var usable = new List<KouroboPropState>();
                foreach (var p in held)
                {
                    if (p == null) continue;
                    if (p.IsUnusable) RemovePropFromPlay(p);
                    else usable.Add(p);
                }
                ReturnPropsToStorage(usable, robot.tagTeam, robot.fieldSide);
            }

            TeleportRobotToStart(robot);
        }

        /// <summary>
        /// Puts released props down inside the team's storage, the bucket with the balls that were riding in it,
        /// on free spots away from the props already there, starting at the start-zone end.
        /// </summary>
        private void ReturnPropsToStorage(List<KouroboPropState> props, TagTeam tag, FieldSide side)
        {
            if (props.Count == 0) return;
            RosBounds2D zone = Config.GetStorageZone(tag, side);
            if (!zone.IsValid)
            {
                foreach (var p in props) p.ReturnTo(p.InitialUnityPos, p.InitialUnityRot);
                return;
            }
            bool fromMinY = tag == TagTeam.Tag1;
            KouroboPropState bucket = props.Find(p => p != null && p.kind == PropKind.Bucket);
            var riding = new List<KouroboPropState>();
            var loose = new List<KouroboPropState>();
            foreach (var p in props)
            {
                if (p == null || p == bucket) continue;
                if (p.kind == PropKind.Bucket) loose.Add(p);
                else if (bucket != null && bucket.ContainsBallCenter(p.transform.position)) riding.Add(p);
                else loose.Add(p);
            }
            riding.Sort((a, b) => a.transform.position.y.CompareTo(b.transform.position.y));

            var reserved = new List<Vector3>();
            if (bucket != null)
            {
                Vector2 spot = FindFreeSpot(zone, fromMinY, BucketFootprintRadiusM, props, reserved);
                bucket.ReturnTo(ROSCoordinateConverter.ROSToUnityPosition(spot.x, spot.y, 0.002f), Quaternion.identity);
                for (int i = 0; i < riding.Count; i++)
                {
                    Vector3 slot = bucket.transform.TransformPoint(RobotMechanismController.GetBucketSlotLocalOffset(i));
                    riding[i].ReturnTo(slot, Quaternion.identity);
                }
            }
            foreach (var p in loose)
            {
                bool isBucket = p.kind == PropKind.Bucket;
                float radius = isBucket ? BucketFootprintRadiusM : BallFootprintRadiusM;
                Vector2 spot = FindFreeSpot(zone, fromMinY, radius, props, reserved);
                p.ReturnTo(ROSCoordinateConverter.ROSToUnityPosition(spot.x, spot.y, isBucket ? 0.002f : BallFootprintRadiusM + 0.002f),
                    Quaternion.identity);
            }
        }

        private const float BucketFootprintRadiusM = 0.137f;
        private const float BallFootprintRadiusM = 0.100f;

        /// <summary>
        /// First free spot in the zone, scanning from one end along y and outward from the zone's center line in x.
        /// </summary>
        private Vector2 FindFreeSpot(RosBounds2D zone, bool fromMinY, float radius, List<KouroboPropState> ignore,
            List<Vector3> reserved)
        {
            const float step = 0.05f;
            const float gap = 0.02f;
            float inset = radius + gap;
            float minX = zone.min_x + inset, maxX = zone.max_x - inset;
            float minY = zone.min_y + inset, maxY = zone.max_y - inset;
            float centerX = zone.Center.x;
            float halfWidth = 0.5f * (zone.max_x - zone.min_x);
            for (float dy = 0f; dy <= maxY - minY + 1e-4f; dy += step)
            {
                float y = fromMinY ? minY + dy : maxY - dy;
                for (int k = 0; ; k++)
                {
                    int n = (k + 1) / 2; // 0, +1, -1, +2, -2, ...
                    if (n * step > halfWidth + 1e-4f) break;
                    float x = centerX + (k % 2 == 1 ? n : -n) * step;
                    if (x < minX - 1e-4f || x > maxX + 1e-4f) continue;
                    if (IsSpotFree(x, y, radius, gap, ignore, reserved))
                    {
                        reserved.Add(new Vector3(x, y, radius));
                        return new Vector2(x, y);
                    }
                }
            }
            return zone.Center;
        }

        private bool IsSpotFree(float x, float y, float radius, float gap, List<KouroboPropState> ignore,
            List<Vector3> reserved)
        {
            foreach (var r in reserved)
            {
                if (new Vector2(x - r.x, y - r.y).magnitude < radius + r.z + gap) return false;
            }
            foreach (var p in _props)
            {
                if (p == null || p.IsRemovedFromPlay || ignore.Contains(p)) continue;
                Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                float other = p.kind == PropKind.Bucket ? BucketFootprintRadiusM : BallFootprintRadiusM;
                if (new Vector2(x - ros.x, y - ros.y).magnitude < radius + other + gap) return false;
            }
            return true;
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

        /// <summary>
        /// Per-frame object rules: zone tracking, objects put on enemy objects (III-1-5), forced retries for objects
        /// that touch a timber top (II-1, II-7), and the referees taking unusable objects off the field (III-1-4).
        /// Public so Edit Mode checks can run one step.
        /// </summary>
        public void UpdatePropRules()
        {
            EnsureConfig();
            foreach (var p in _props)
            {
                if (p != null) p.UpdateZoneTracking(Config);
            }

            BuildPlacementSnapshot();
            MarkObjectsOnEnemyObjects();

            for (int i = 0; i < _props.Count; i++)
            {
                var p = _props[i];
                if (p == null || p.IsRemovedFromPlay || !p.IsUnusable) continue;

                if (p.TouchedTimberTopInvalid && !p.TimberFoulHandled)
                {
                    p.MarkTimberFoulHandled();
                    if (enforceFoulForcedRetry && p.TryGetResponsibleRobot(out GameObject robotObj) && robotObj != null)
                    {
                        var id = robotObj.GetComponent<KouroboRobotIdentity>();
                        if (id != null) TriggerForcedRetry(id, $"Object touched the top of a 90mm timber (III-6-1d/h): {DescribeProp(p)}");
                    }
                }

                // Held objects are dealt with when the robot lets go of them (or at its retry)
                if (!p.IsHeldByRobot && !p.IsRemovedFromPlay) RemovePropFromPlay(p);
            }
        }

        /// <summary>The referees take an unusable object off the field, a bucket together with the balls inside it.</summary>
        private void RemovePropFromPlay(KouroboPropState p)
        {
            if (p == null || p.IsRemovedFromPlay) return;
            string reason = string.IsNullOrEmpty(p.InvalidReason) ? "unusable" : p.InvalidReason;
            List<KouroboPropState> inside = p.kind == PropKind.Bucket && !p.IsHeldByRobot
                ? p.FindContainedBalls(ignoreHeldByOther: true)
                : null;
            p.RemoveFromPlay(reason);
            LogEvent($"REMOVED {DescribeProp(p)}: {reason}");
            if (inside == null) return;
            foreach (var ball in inside)
            {
                if (ball == null || ball.IsRemovedFromPlay || ball.IsHeldByRobot) continue;
                ball.RemoveFromPlay($"was in a bucket that {reason}");
            }
        }

        private static string DescribeProp(KouroboPropState p)
        {
            string color = Kourobo2027RuleConfig.GetTeamColor(p.originTag, p.originSide) == TeamColor.Red ? "red" : "blue";
            string tag = p.originTag == TagTeam.Tag1 ? "Tag1" : "Tag2";
            return $"{tag} {color} {(p.kind == PropKind.Bucket ? "bucket" : "ball")}";
        }

        // ---- Placement snapshot: standing buckets, stacks and which bucket each ball is in ----

        private sealed class StandingBucket
        {
            public KouroboPropState Prop;
            public Vector2 Axis;
            public float BaseZ;
            // The bucket this one is stacked on or in (III-2 *5), null for the bottom bucket.
            public StandingBucket StackedOn;
        }

        private readonly List<StandingBucket> _standing = new List<StandingBucket>();
        private readonly Dictionary<KouroboPropState, StandingBucket> _ballOwner = new Dictionary<KouroboPropState, StandingBucket>();

        private void BuildPlacementSnapshot()
        {
            _standing.Clear();
            _ballOwner.Clear();
            for (int i = 0; i < _props.Count; i++)
            {
                var p = _props[i];
                if (p == null || p.kind != PropKind.Bucket || p.IsRemovedFromPlay || p.IsHeldByRobot || !p.IsUprightBucket()) continue;
                Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                _standing.Add(new StandingBucket { Prop = p, Axis = new Vector2(ros.x, ros.y), BaseZ = p.GetWorldBounds().min.y });
            }

            // III-2 *5: a bucket whose bottom is inside or on top of another bucket is stacked on it
            foreach (var upper in _standing)
            {
                foreach (var lower in _standing)
                {
                    if (lower == upper) continue;
                    if (Vector2.Distance(upper.Axis, lower.Axis) > KouroboPropState.BucketRimRadiusM) continue;
                    float rise = upper.BaseZ - lower.BaseZ;
                    if (rise <= 0.01f || rise > KouroboPropState.BucketHeightM + 2f * KouroboPropState.BallRadiusM) continue;
                    if (upper.StackedOn == null || lower.BaseZ < upper.StackedOn.BaseZ) upper.StackedOn = lower;
                }
            }

            // A ball belongs to the uppermost bucket it is in ...
            var balls = new List<KouroboPropState>();
            for (int i = 0; i < _props.Count; i++)
            {
                var b = _props[i];
                if (b == null || b.kind != PropKind.Ball || b.IsRemovedFromPlay) continue;
                balls.Add(b);
                StandingBucket owner = null;
                foreach (var sb in _standing)
                {
                    if (!sb.Prop.ContainsBallCenter(b.transform.position)) continue;
                    if (owner == null || sb.BaseZ > owner.BaseZ) owner = sb;
                }
                if (owner != null) _ballOwner[b] = owner;
            }

            // ... or, stacked above the rim, to the bucket of the ball it rests on (III-2 a)
            for (int pass = 0; pass < 3; pass++)
            {
                bool added = false;
                foreach (var b in balls)
                {
                    if (_ballOwner.ContainsKey(b) || b.IsHeldByRobot) continue;
                    Vector3 pb = b.transform.position;
                    foreach (var other in balls)
                    {
                        if (other == b || !_ballOwner.TryGetValue(other, out StandingBucket owner)) continue;
                        Vector3 po = other.transform.position;
                        Vector2 flat = new Vector2(pb.x - po.x, pb.z - po.z);
                        if (pb.y - po.y >= 0.12f && flat.magnitude <= KouroboPropState.BucketBottomRadiusM &&
                            Vector3.Distance(pb, po) <= 2f * KouroboPropState.BallRadiusM + 0.015f)
                        {
                            _ballOwner[b] = owner;
                            added = true;
                            break;
                        }
                    }
                }
                if (!added) break;
            }
        }

        /// <summary>
        /// III-1-5 / III-6-2 b: an object put on an enemy object (a ball in an enemy bucket, a bucket on an enemy
        /// bucket) is removed by the referees and cannot be used again.
        /// </summary>
        private void MarkObjectsOnEnemyObjects()
        {
            foreach (var sb in _standing)
            {
                var p = sb.Prop;
                if (sb.StackedOn == null || p.IsUnusable || !p.IsAtRest) continue;
                if (sb.StackedOn.Prop.originTag != p.originTag) p.MarkPlacedOnEnemyObject();
            }
            foreach (var kv in _ballOwner)
            {
                var ball = kv.Key;
                if (ball.IsHeldByRobot || ball.IsUnusable || !ball.IsAtRest) continue;
                if (kv.Value.Prop.originTag != ball.originTag) ball.MarkPlacedOnEnemyObject();
            }
        }

        public void EvaluateScores()
        {
            EnsureConfig();
            BuildPlacementSnapshot();
            Tag1Score = ComputeTagScore(TagTeam.Tag1);
            Tag2Score = ComputeTagScore(TagTeam.Tag2);
            UpdateVGoal();
        }

        private TagScoreBreakdown ComputeTagScore(TagTeam tag)
        {
            var result = new TagScoreBreakdown();

            // Track cap for OneSetPerTier_Max350: key = (FieldSide, MountainTier)
            var bestTierScores = new Dictionary<(FieldSide, MountainTier), (int score, int tierPts, int exObjs, int objCount, int ballCount)>();
            var vGoalPlaces = new HashSet<(FieldSide, MountainTier)>();

            foreach (var sb in _standing)
            {
                var bucket = sb.Prop;
                if (bucket.originTag != tag) continue;
                // III-2 *2, III-6-2 d, f: unusable, or touched by a robot of the own tag
                if (bucket.IsUnusable || bucket.IsTouchingRobotOfTag(tag)) continue;
                // III-2 *5: only the bottom bucket of a stack counts
                if (sb.StackedOn != null) continue;
                // III-2 *4, *6
                if (!TryClassifyBucketPlacement(bucket, out FieldSide placedSide, out MountainTier tier)) continue;
                // III-2 c, *7, III-1-6
                if (!bucket.TryGetScoreMultiplier(placedSide, out int bucketExMult)) continue;
                int tierMult = (int)tier;
                int bucketPts = Kourobo2027RuleConfig.BucketBasePoints * tierMult * bucketExMult;

                // Balls in this bucket (III-2 a: only balls in a bucket score)
                var validBallScores = new List<(int pts, bool exchanged)>();
                foreach (var kv in _ballOwner)
                {
                    var ball = kv.Key;
                    if (kv.Value != sb || ball.originTag != tag) continue;
                    if (ball.IsUnusable || ball.IsTouchingRobotOfTag(tag)) continue;
                    if (!ball.TryGetScoreMultiplier(placedSide, out int ballExMult)) continue;
                    int bPts = Kourobo2027RuleConfig.BallBasePoints * tierMult * ballExMult;
                    validBallScores.Add((bPts, ballExMult > 1));
                }

                int exchangedBalls = validBallScores.FindAll(v => v.exchanged).Count;
                if (bucketExMult > 1 && exchangedBalls >= 2) vGoalPlaces.Add((placedSide, tier));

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

            result.vGoalSetCount = vGoalPlaces.Count;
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

        /// <summary>
        /// Where a standing bucket counts (rulebook ver2 III-2 *4, *6): its bottom must touch the upper summit desk
        /// top, a hut top or the trailhead floor, at least in part, and it must not stick out over the left-right
        /// center line. The side is the half of Mt. Fuji it stands on; there is no front-back boundary (II-6).
        /// </summary>
        public bool TryClassifyBucketPlacement(KouroboPropState bucket, out FieldSide placedSide, out MountainTier tier)
        {
            EnsureConfig();
            placedSide = bucket.originSide;
            tier = MountainTier.None;

            Bounds b = bucket.GetWorldBounds();
            ToRosMinMax(b, out float minX, out float maxX, out float minY, out float maxY);
            if (minX < -CenterLineToleranceM && maxX > CenterLineToleranceM) return false;

            Vector3 axis = ROSCoordinateConverter.UnityToROSPosition(bucket.transform.position);
            placedSide = Kourobo2027RuleConfig.SideOfX(0.5f * (minX + maxX));
            float r = KouroboPropState.BucketBottomRadiusM;
            float bx0 = axis.x - r, bx1 = axis.x + r, by0 = axis.y - r, by1 = axis.y + r;
            float baseZ = b.min.y;

            if (Mathf.Abs(baseZ - Config.SummitHeightM) <= SurfaceContactToleranceM && Config.SummitBounds.Overlaps(bx0, bx1, by0, by1))
            {
                tier = MountainTier.Summit;
                return true;
            }
            if (Mathf.Abs(baseZ - Config.HutHeightM) <= SurfaceContactToleranceM && Config.GetHutBox(placedSide).Overlaps(bx0, bx1, by0, by1))
            {
                tier = MountainTier.Hut;
                return true;
            }
            if (Mathf.Abs(baseZ) <= SurfaceContactToleranceM && Config.GetTrailheadFloor(placedSide).Overlaps(bx0, bx1, by0, by1))
            {
                tier = MountainTier.Trailhead;
                return true;
            }
            return false;
        }

        /// <summary>
        /// III-4 "V goal": the first tag to place, on both teams' sides, an exchanged bucket holding 2 exchanged balls
        /// on the summit, the hut and the trailhead (all 6 buckets and 12 balls exchanged) wins whatever the score.
        /// The final tournament ends the match there (III-3); qualifying rounds play on for judging.
        /// </summary>
        private void UpdateVGoal()
        {
            if (VGoalTag != 0 || _vGoalByBothTags || CurrentPhase == MatchPhase.Finished) return;
            bool t1 = Tag1Score.vGoalSetCount >= 6;
            bool t2 = Tag2Score.vGoalSetCount >= 6;
            if (!t1 && !t2) return;

            VGoalTimeSec = ElapsedMatchSec;
            if (t1 && t2)
            {
                // Neither was first: both hold the same 350 pt, so the tie-breakers cannot decide either
                _vGoalByBothTags = true;
                LogEvent("V GOAL by both tags at once: the referee decides (III-4 c)");
                return;
            }
            VGoalTag = t1 ? 1 : 2;
            LogEvent($"V GOAL! Tag{VGoalTag} wins (III-4)");
            if (endMatchOnVGoal && CurrentPhase == MatchPhase.Running)
            {
                CurrentPhase = MatchPhase.Finished;
                LogEvent($"Match Finished by V goal! Tag1={Tag1Score.totalScore} vs Tag2={Tag2Score.totalScore}");
            }
        }

        /// <summary>
        /// Returns 1 if Tag1 wins, 2 if Tag2 wins, 0 if the referee must decide (Rule III-4): the V goal first, then the
        /// total score and the tie-breakers.
        /// </summary>
        public int GetWinningTag()
        {
            if (VGoalTag != 0) return VGoalTag;
            return GetScoreWinner();
        }

        private int GetScoreWinner()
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
                          $"\"tag1_exchanged\":{Tag1Score.exchangedObjectCount},\"tag2_exchanged\":{Tag2Score.exchangedObjectCount}," +
                          $"\"vgoal_tag\":{VGoalTag},\"winner\":{GetWinningTag()}}}";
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
