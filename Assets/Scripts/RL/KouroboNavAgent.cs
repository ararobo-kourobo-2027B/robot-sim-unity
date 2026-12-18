using System;
using System.Collections.Generic;
using RobotSim.Control;
using RobotSim.Core;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace RobotSim.RL
{
    /// <summary>
    /// Go-to-pose agent for the Kourobo 2027 field: drives the omni base to a goal (x, y, yaw) fast and stops on it
    /// without entering the fence, Mt. Fuji, the no-entry zone or the tagmate / enemy sides.
    ///
    /// The policy observes only self-localization samples (here the gn10 error model), the goal, its previous action and
    /// the static forbidden regions; see <see cref="NavObservationBuilder"/>. Rewards and termination use the true pose.
    /// Every episode randomizes the team, the drive, the command path and the localization error.
    /// Actions: (vx, vy, wz) in the robot frame, each in [-1, 1] times the spec's maximum speeds, sent at the spec's
    /// control period, exactly what the ROS 2 node (ros2/kourobo2027_rl_nav) publishes on /cmd_vel.
    /// </summary>
    [RequireComponent(typeof(KinematicOmniDrive))]
    public class KouroboNavAgent : Agent
    {
        [Header("Field")]
        [Tooltip("ROS map origin (floor center) of this agent's field. Must not be rotated.")]
        [SerializeField] private Transform fieldOrigin;
        [SerializeField] private bool randomizeTeam = true;
        [SerializeField] private NavTeam team = NavTeam.Tag1Left;
        [Tooltip("0 = derive from the instance.")]
        [SerializeField] private int randomSeed;

        [Header("Episode")]
        [SerializeField] private float startMargin = 0.05f;
        [Tooltip("Share of episodes that begin inside the official start zone (environment parameter " +
                 "start_zone_probability). Every match starts there, between the fence and the object storage, where " +
                 "the robot cannot turn in place; other starts keep a turning circle free.")]
        [SerializeField] private float startZoneProbability = 0.2f;
        [Tooltip("Write each violation (region, true and estimated pose, goal, velocity) to the player log.")]
        [SerializeField] private bool logViolations = true;
        [Tooltip("Clearance of the goal footprint from forbidden regions, in m (environment parameter goal_margin). " +
                 "Keep it above the localization error, or reaching the estimated goal crosses a boundary.")]
        [SerializeField] private float goalMargin = 0.08f;
        [SerializeField, Range(0f, 1f)] private float shortGoalProbability = 0.3f;
        [SerializeField] private Vector2 shortGoalDistance = new Vector2(0.03f, 0.6f);
        [SerializeField] private float minLongGoalDistance = 0.6f;
        [SerializeField, Range(0f, 1f)] private float axisAlignedYawProbability = 0.5f;
        [Tooltip("Chance per second that the goal changes before it is reached (replanning).")]
        [SerializeField] private float goalSwitchPerSecond = 0.03f;
        [Tooltip("Footprint penetration into a forbidden region that ends the episode, in m.")]
        [SerializeField] private float violationTolerance = 0.01f;

        [Header("Reward")]
        [SerializeField] private float progressWeight = 1.5f;
        [SerializeField] private float yawProgressWeight = 0.3f;
        [SerializeField] private float timePenalty = 0.01f;
        [SerializeField] private float precisionBonus = 0.015f;
        [SerializeField] private float precisionScaleXy = 0.05f;
        [SerializeField] private float precisionScaleYaw = 0.05f;
        [Tooltip("Weight of the squared action change per decision (environment parameter action_rate_penalty).")]
        [SerializeField] private float actionRatePenalty = 0.02f;
        [Tooltip("Penalty on true speed near the goal: w * exp(-(d/0.08)^2) * min(3, v/0.1 + |w|/0.2) per decision " +
                 "(environment parameter near_goal_speed_penalty). Teaches the policy to come to rest on the goal.")]
        [SerializeField] private float nearGoalSpeedPenalty = 0.004f;
        [SerializeField] private float contactPenalty = 0.05f;
        [Tooltip("Touching the fence or a field structure ends the episode like entering a forbidden region " +
                 "(environment parameter contact_ends_episode). Otherwise the policy learns to brake against the fence " +
                 "and carries that habit to taped regions, which do not stop it.")]
        [SerializeField] private bool contactEndsEpisode = true;
        [Tooltip("Penalty when the true footprint comes within clearance_margin of a forbidden region: " +
                 "w * ((margin - clearance) / margin)^2 per decision (environment parameter clearance_penalty). Taped " +
                 "regions such as the object storage do not stop the robot physically, so the episode-ending violation " +
                 "alone teaches too late that a swinging corner or an overshoot crosses them.")]
        [SerializeField] private float clearancePenalty = 0.05f;
        [Tooltip("Clearance below which clearance_penalty applies, in m (environment parameter clearance_margin). " +
                 "Smaller than goal_margin so that holding a goal next to a region costs nothing.")]
        [SerializeField] private float clearanceMargin = 0.03f;
        [Tooltip("Penalty for heading into a forbidden region faster than the robot can stop: when the footprint's free " +
                 "travel along the true velocity is below clearance_margin + approach_time * speed, " +
                 "w * ((needed - free) / needed)^2 per decision (environment parameter approach_penalty).")]
        [SerializeField] private float approachPenalty = 0.05f;
        [Tooltip("Look-ahead time for approach_penalty, in s (environment parameter approach_time): about the pose " +
                 "latency plus the braking time the policy should leave.")]
        [SerializeField] private float approachTime = 0.2f;
        [SerializeField] private float successReward = 1.0f;
        [SerializeField] private float violationPenalty = 1.0f;
        [Tooltip("True speed below which the robot counts as stopped on the goal, in m/s (environment parameter " +
                 "settle_speed; settle_yaw_rate for the yaw rate). Exploration noise early in training needs a looser value.")]
        [SerializeField] private float settleSpeed = 0.25f;
        [SerializeField] private float settleYawRate = 0.5f;

        [Header("Domain randomization")]
        [SerializeField] private DriveRandomization drive = new DriveRandomization();
        [SerializeField] private LocalizationRandomization localization = new LocalizationRandomization();

        private struct TimedCommand
        {
            public double ApplyAt;
            public Vector3 Command; // ROS vx, vy, wz
        }

        private static int s_seedCounter;
        private NavSpec _spec;
        private readonly NavGeometry[] _geometries = new NavGeometry[4];
        private NavGeometry _geometry;
        private int _geometryIndex;
        private NavObservationBuilder _observation;
        private readonly LocalizationErrorModel _localization = new LocalizationErrorModel();
        private float[] _observationBuffer;
        private KinematicOmniDrive _drive;
        private Rigidbody _rb;
        private System.Random _rng;
        private KinematicOmniDrive.DriveDynamics _nominalDynamics;
        private float _nominalMass;
        private Vector3 _nominalInertia;

        // Episode state.
        private double _episodeStartTime;
        private double _lastSyncTime = double.NegativeInfinity;
        private double _goalX, _goalY, _goalYaw;
        private double _goalStartTime;
        private double _goalDistanceAtStart;
        private double _prevDistance, _prevYawError;
        private double _holdTime;
        private bool _wallContact;
        private string _touching;   // collider touched in the last physics step, null if none
        private bool _contactEndsEpisode;
        private int _goalsReached;
        private int _episodes;
        private bool _violated;
        private float _scale = 1f;
        private float _toleranceXy, _toleranceYaw, _actionRatePenalty, _settleSpeed, _settleYawRate, _nearGoalSpeedPenalty, _goalMargin;
        private float _clearancePenalty, _clearanceMargin, _approachPenalty, _approachTime, _startZoneProbability;
        private readonly float[] _prevAction = new float[3];
        private readonly Queue<TimedCommand> _commands = new Queue<TimedCommand>();
        private Vector3 _appliedCommand;
        private double _commandLatency;
        private Vector3 _commandGain, _commandBias;
        private float _commandNoise, _pushRate, _pushSpeed;

        public NavSpec Spec => _spec;
        public double GoalX => _goalX;
        public double GoalY => _goalY;
        public double GoalYaw => _goalYaw;
        public NavTeam CurrentTeam => _geometry?.Team ?? team;
        public int GoalsReached => _goalsReached;

        public override void Initialize()
        {
            _drive = GetComponent<KinematicOmniDrive>();
            _rb = GetComponent<Rigidbody>();
            _drive.EnableManualInput = false;
            _drive.EnableRosControl = false;
            _drive.PublishAsPrimarySharedState = false;
            _spec = NavSpec.Load();
            for (int i = 0; i < 4; i++) _geometries[i] = new NavGeometry(_spec, (NavTeam)i);
            _observation = new NavObservationBuilder(_spec);
            _observationBuffer = new float[_spec.observation_size];
            _rng = new System.Random(randomSeed != 0 ? randomSeed : unchecked(Environment.TickCount + 7919 * ++s_seedCounter));
            _nominalDynamics = _drive.Dynamics;
            _nominalMass = _rb.mass;
            var constraints = _rb.constraints;
            _rb.constraints = RigidbodyConstraints.None;
            _nominalInertia = _rb.inertiaTensor;
            _rb.constraints = constraints;

            var requester = GetComponent<DecisionRequester>();
            double period = requester != null ? requester.DecisionPeriod * Time.fixedDeltaTime : double.NaN;
            if (requester == null || requester.TakeActionsBetweenDecisions || Math.Abs(period - _spec.control_period_s) > 1e-4)
                Debug.LogError($"[KouroboNavAgent] DecisionRequester must decide every {_spec.control_period_s} s " +
                               $"without actions between decisions (now {period} s).", this);
        }

        public override void OnEpisodeBegin()
        {
            if (_episodes++ > 0)
            {
                var stats = Academy.Instance.StatsRecorder;
                stats.Add("Nav/Violation", _violated ? 1f : 0f);
                stats.Add("Nav/GoalsPerEpisode", _goalsReached);
            }
            _violated = false;
            var env = Academy.Instance.EnvironmentParameters;
            _scale = env.GetWithDefault("dr_scale", 1f);
            _toleranceXy = env.GetWithDefault("tolerance_xy", (float)_spec.arrival_tolerance_xy);
            _toleranceYaw = env.GetWithDefault("tolerance_yaw", (float)_spec.arrival_tolerance_yaw);
            _actionRatePenalty = env.GetWithDefault("action_rate_penalty", actionRatePenalty);
            _settleSpeed = env.GetWithDefault("settle_speed", settleSpeed);
            _settleYawRate = env.GetWithDefault("settle_yaw_rate", settleYawRate);
            _nearGoalSpeedPenalty = env.GetWithDefault("near_goal_speed_penalty", nearGoalSpeedPenalty);
            _goalMargin = env.GetWithDefault("goal_margin", goalMargin);
            _clearancePenalty = env.GetWithDefault("clearance_penalty", clearancePenalty);
            _clearanceMargin = Mathf.Max(1e-3f, env.GetWithDefault("clearance_margin", clearanceMargin));
            _approachPenalty = env.GetWithDefault("approach_penalty", approachPenalty);
            _startZoneProbability = env.GetWithDefault("start_zone_probability", startZoneProbability);
            _approachTime = env.GetWithDefault("approach_time", approachTime);
            _contactEndsEpisode = env.GetWithDefault("contact_ends_episode", contactEndsEpisode ? 1f : 0f) > 0.5f;

            _geometryIndex = (int)(randomizeTeam ? (NavTeam)_rng.Next(4) : team);
            _geometry = _geometries[_geometryIndex];
            RandomizeDrive();
            _localization.Randomize(_rng, localization, _scale);

            double x, y, yaw;
            if (_rng.NextDouble() >= _startZoneProbability || !SampleStartZonePose(out x, out y, out yaw))
            {
                SampleFreePose(startMargin, out x, out y);
                yaw = UniformAngle();
            }
            Vector3 origin = Origin;
            Vector3 position = origin + ROSCoordinateConverter.ROSToUnityPosition((float)x, (float)y, 0.02f);
            _drive.ResetBody(position, UnityRotation(yaw), Vector3.zero, 0f);

            _episodeStartTime = Time.fixedTimeAsDouble;
            _lastSyncTime = 0.0;
            _observation.Reset();
            _observation.AddPose(_localization.Reset(0.0, x, y, yaw));
            _commands.Clear();
            _appliedCommand = Vector3.zero;
            Array.Clear(_prevAction, 0, _prevAction.Length);
            _holdTime = 0.0;
            _wallContact = false;
            _touching = null;
            _goalsReached = 0;
            NewGoal(0.0, x, y, yaw);
        }

        private Vector3 Origin => fieldOrigin != null ? fieldOrigin.position : Vector3.zero;
        private double Now => Time.fixedTimeAsDouble - _episodeStartTime;

        private void RandomizeDrive()
        {
            var d = _nominalDynamics;
            d.maxLinearSpeed = drive.maxLinearSpeed.Sample(_rng, _scale);
            d.maxAngularSpeed = drive.maxAngularSpeed.Sample(_rng, _scale);
            d.linearAcceleration = drive.linearAcceleration.Sample(_rng, _scale);
            d.brakingAcceleration = drive.brakingAcceleration.Sample(_rng, _scale);
            d.angularAcceleration = drive.angularAcceleration.Sample(_rng, _scale);
            d.angularBrakingAcceleration = drive.angularBrakingAcceleration.Sample(_rng, _scale);
            d.maxDriveAcceleration = drive.maxDriveAcceleration.Sample(_rng, _scale);
            d.maxYawDriveAcceleration = drive.maxYawDriveAcceleration.Sample(_rng, _scale);
            d.rollingFriction = drive.rollingFriction.Sample(_rng, _scale);
            _drive.Dynamics = d;
            float massRatio = Mathf.Max(0.2f, drive.mass.Sample(_rng, _scale) / Mathf.Max(1e-3f, drive.mass.nominal));
            _rb.mass = _nominalMass * massRatio;
            // The yaw moment grows with the mass; unlock the axes so the getter/setter see the whole tensor.
            var constraints = _rb.constraints;
            _rb.constraints = RigidbodyConstraints.None;
            _rb.inertiaTensor = _nominalInertia * massRatio;
            _rb.constraints = constraints;
            _commandLatency = drive.commandLatency.Sample(_rng, _scale);
            _commandGain = new Vector3(drive.commandGain.Sample(_rng, _scale), drive.commandGain.Sample(_rng, _scale),
                drive.commandGain.Sample(_rng, _scale));
            _commandBias = new Vector3(drive.linearBias.Sample(_rng, _scale), drive.linearBias.Sample(_rng, _scale),
                drive.yawBias.Sample(_rng, _scale));
            _commandNoise = drive.commandNoise.Sample(_rng, _scale);
            _pushRate = drive.pushRate.Sample(_rng, _scale);
            _pushSpeed = drive.pushSpeed.Sample(_rng, _scale);
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            Sync();
            double now = Now;
            TruePose(out double x, out double y, out double yaw);
            double distance = Distance(x, y);
            double yawError = Math.Abs(NavObservationBuilder.WrapAngle(_goalYaw - yaw));

            // Reward for the interval since the previous decision, credited to the previous action.
            float reward = (float)(progressWeight * (_prevDistance - distance) + yawProgressWeight * (_prevYawError - yawError));
            reward -= timePenalty;
            reward += precisionBonus * Mathf.Exp(-(float)(Sq(distance / precisionScaleXy) + Sq(yawError / precisionScaleYaw)));
            if (_nearGoalSpeedPenalty > 0f)
            {
                Vector3 v = _rb.linearVelocity;
                float motion = Mathf.Min(3f, new Vector2(v.x, v.z).magnitude / 0.1f + Mathf.Abs(_rb.angularVelocity.y) / 0.2f);
                reward -= _nearGoalSpeedPenalty * Mathf.Exp(-(float)Sq(distance / 0.08)) * motion;
            }
            if (_clearancePenalty > 0f)
            {
                double clearance = -_geometry.FootprintPenetration(x, y, yaw, _spec.footprint_half_x, _spec.footprint_half_y);
                double closeness = Math.Min(1.5, Math.Max(0.0, (_clearanceMargin - clearance) / _clearanceMargin));
                reward -= (float)(_clearancePenalty * closeness * closeness);
            }
            if (_approachPenalty > 0f)
            {
                Vector3 vu = _rb.linearVelocity;
                double vx = vu.z, vy = -vu.x;   // ROS map frame
                double speed = Math.Sqrt(vx * vx + vy * vy);
                if (speed > 0.05)
                {
                    double needed = _clearanceMargin + _approachTime * speed;
                    double free = _geometry.FootprintSweep(x, y, yaw, _spec.footprint_half_x, _spec.footprint_half_y,
                        Math.Atan2(vy, vx), needed);
                    double closeness = (needed - free) / needed;
                    reward -= (float)(_approachPenalty * closeness * closeness);
                }
            }
            if (_wallContact) reward -= contactPenalty;
            _wallContact = false;
            _prevDistance = distance;
            _prevYawError = yawError;

            if (_holdTime >= _spec.arrival_hold_s)
            {
                reward += successReward;
                _goalsReached++;
                var stats = Academy.Instance.StatsRecorder;
                stats.Add("Nav/TimeToGoal", (float)(now - _goalStartTime - _spec.arrival_hold_s));
                stats.Add("Nav/TimePerMeter", (float)((now - _goalStartTime - _spec.arrival_hold_s) / Math.Max(0.3, _goalDistanceAtStart)));
                stats.Add("Nav/ArrivalErrorXY", (float)distance);
                stats.Add("Nav/ArrivalErrorYawDeg", (float)(yawError * Mathf.Rad2Deg));
                NewGoal(now, x, y, yaw);
            }
            else if (_rng.NextDouble() < goalSwitchPerSecond * _spec.control_period_s)
            {
                NewGoal(now, x, y, yaw);
            }
            AddReward(reward);

            PoseSample estimate = _observation.HasPose ? _observation.Latest : default;
            _observation.Build(now, _goalX, _goalY, _goalYaw, _prevAction[0], _prevAction[1], _prevAction[2],
                _geometry, _observationBuffer);
            sensor.AddObservation(_observationBuffer);
            if (_observation.HasPose)
                Academy.Instance.StatsRecorder.Add("Nav/LocalizationErrorXY",
                    (float)Math.Sqrt(Sq(estimate.X - x) + Sq(estimate.Y - y)));
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            var a = actions.ContinuousActions;
            float ax = Mathf.Clamp(a[0], -1f, 1f);
            float ay = Mathf.Clamp(a[1], -1f, 1f);
            float aw = Mathf.Clamp(a[2], -1f, 1f);
            AddReward(-_actionRatePenalty * (Sq(ax - _prevAction[0]) + Sq(ay - _prevAction[1]) + Sq(aw - _prevAction[2])));
            _prevAction[0] = ax;
            _prevAction[1] = ay;
            _prevAction[2] = aw;
            var command = new Vector3((float)(ax * _spec.max_linear_speed), (float)(ay * _spec.max_linear_speed),
                (float)(aw * _spec.max_angular_speed));
            _commands.Enqueue(new TimedCommand { ApplyAt = Now + _commandLatency, Command = command });
        }

        public override void Heuristic(in ActionBuffers actionsOut)
        {
            // Proportional controller on the observation (estimated pose only), for checking the environment.
            var a = actionsOut.ContinuousActions;
            double dx = _observationBuffer[0] * _spec.goal_coarse_scale;
            double dy = _observationBuffer[1] * _spec.goal_coarse_scale;
            double yawError = Math.Atan2(_observationBuffer[5], _observationBuffer[6]);
            a[0] = Mathf.Clamp((float)(1.5 * dx / _spec.max_linear_speed), -1f, 1f);
            a[1] = Mathf.Clamp((float)(1.5 * dy / _spec.max_linear_speed), -1f, 1f);
            a[2] = Mathf.Clamp((float)(2.5 * yawError / _spec.max_angular_speed), -1f, 1f);
        }

        private void FixedUpdate()
        {
            if (_geometry == null) return;
            Sync();
            double now = Now;

            while (_commands.Count > 0 && _commands.Peek().ApplyAt <= now) _appliedCommand = _commands.Dequeue().Command;
            Vector3 c = Vector3.Scale(_appliedCommand, _commandGain);
            if (_appliedCommand != Vector3.zero) c += _commandBias;
            if (_commandNoise > 0f)
            {
                c.x += (float)(Gaussian() * _commandNoise * _spec.max_linear_speed);
                c.y += (float)(Gaussian() * _commandNoise * _spec.max_linear_speed);
                c.z += (float)(Gaussian() * _commandNoise * _spec.max_angular_speed);
            }
            _drive.SetExternalCommand(new Vector3(c.x, c.y, 0f), c.z);

            if (_pushRate > 0f && _rng.NextDouble() < _pushRate * Time.fixedDeltaTime)
            {
                double angle = UniformAngle();
                _rb.AddForce(new Vector3((float)Math.Cos(angle), 0f, (float)Math.Sin(angle)) * _pushSpeed, ForceMode.VelocityChange);
            }

            TruePose(out double x, out double y, out double yaw);
            Vector3 v = _rb.linearVelocity;
            bool settled = Distance(x, y) < _toleranceXy
                           && Math.Abs(NavObservationBuilder.WrapAngle(_goalYaw - yaw)) < _toleranceYaw
                           && new Vector2(v.x, v.z).magnitude < _settleSpeed
                           && Mathf.Abs(_rb.angularVelocity.y) < _settleYawRate;
            _holdTime = settled ? _holdTime + Time.fixedDeltaTime : 0.0;

            bool fell = _rb.position.y < Origin.y - 0.3f;
            double penetration = _geometry.FootprintPenetration(x, y, yaw, _spec.footprint_half_x, _spec.footprint_half_y,
                0.0, out int region);
            string touched = _contactEndsEpisode ? _touching : null;
            _touching = null;
            if (fell || penetration > violationTolerance || touched != null)
            {
                _violated = true;
                // Physical obstacles (fence, Mt. Fuji, frame, divider) or rule boundaries (enemy / tagmate side).
                bool boundary = region >= 0 && _geometry[region].Id.Contains("side");
                var stats = Academy.Instance.StatsRecorder;
                stats.Add("Nav/ViolationBoundary", boundary ? 1f : 0f);
                stats.Add("Nav/ViolationContact", touched != null ? 1f : 0f);
                // Share of violations per region (all zero: fell off without touching a region).
                for (int i = 0; i < _geometry.Count; i++)
                    stats.Add("Nav/ViolationIn/" + _geometry[i].Id, penetration > violationTolerance && i == region ? 1f : 0f);
                stats.Add("Nav/ViolationGoalClearance", (float)-_geometry.FootprintPenetration(_goalX, _goalY, _goalYaw,
                    _spec.footprint_half_x, _spec.footprint_half_y));
                stats.Add("Nav/ViolationSpeed", new Vector2(_rb.linearVelocity.x, _rb.linearVelocity.z).magnitude);
                if (logViolations)
                {
                    PoseSample est = _observation.Latest;
                    Debug.Log(FormattableString.Invariant(
                        $"[NavViolation] region={(region >= 0 ? _geometry[region].Id : "-")} pen={penetration:F3} fell={fell} contact={touched ?? "-"} team={_geometryIndex} t={Now:F2} goals={_goalsReached} true=({x:F3},{y:F3},{yaw:F3}) est=({est.X:F3},{est.Y:F3},{est.Yaw:F3}) goal=({_goalX:F3},{_goalY:F3},{_goalYaw:F3}) v=({_rb.linearVelocity.z:F2},{-_rb.linearVelocity.x:F2}) wz={-_rb.angularVelocity.y:F2} cmd=({_prevAction[0]:F2},{_prevAction[1]:F2},{_prevAction[2]:F2})"));
                }
                AddReward(-violationPenalty);
                EndEpisode();
            }
        }

        private void OnCollisionStay(Collision collision)
        {
            for (int i = 0; i < collision.contactCount; i++)
            {
                if (Mathf.Abs(collision.GetContact(i).normal.y) < 0.5f)
                {
                    _wallContact = true;
                    _touching = collision.collider.name;
                    return;
                }
            }
        }

        /// <summary>Records the true pose for the localization emulator and takes the samples it delivers.</summary>
        private void Sync()
        {
            double now = Now;
            if (now <= _lastSyncTime) return;
            _lastSyncTime = now;
            TruePose(out double x, out double y, out double yaw);
            _localization.Step(now, x, y, yaw, _observation.AddPose);
        }

        private void NewGoal(double now, double x, double y, double yaw)
        {
            float maxDistance = Academy.Instance.EnvironmentParameters.GetWithDefault("goal_max_distance", 5f);
            bool shortGoal = _rng.NextDouble() < shortGoalProbability;
            double gx = x, gy = y, gyaw = yaw;
            bool found = false;
            for (int attempt = 0; attempt < 200 && !found; attempt++)
            {
                double distance = shortGoal
                    ? Lerp(shortGoalDistance.x, shortGoalDistance.y, _rng.NextDouble())
                    : Lerp(minLongGoalDistance, Math.Max(minLongGoalDistance, maxDistance), _rng.NextDouble());
                double heading = UniformAngle();
                gx = x + distance * Math.Cos(heading);
                gy = y + distance * Math.Sin(heading);
                gyaw = SampleGoalYaw(yaw);
                found = _geometry.FootprintFree(gx, gy, gyaw, _spec.footprint_half_x, _spec.footprint_half_y, _goalMargin);
            }
            if (!found)
            {
                SampleFreePose(_goalMargin, out gx, out gy);
                gyaw = SampleGoalYaw(yaw);
                while (!_geometry.FootprintFree(gx, gy, gyaw, _spec.footprint_half_x, _spec.footprint_half_y, _goalMargin))
                {
                    SampleFreePose(_goalMargin, out gx, out gy);
                    gyaw = SampleGoalYaw(yaw);
                }
            }
            _goalX = gx;
            _goalY = gy;
            _goalYaw = NavObservationBuilder.WrapAngle(gyaw);
            _goalStartTime = now;
            _goalDistanceAtStart = Distance(x, y);
            _prevDistance = _goalDistanceAtStart;
            _prevYawError = Math.Abs(NavObservationBuilder.WrapAngle(_goalYaw - yaw));
            _holdTime = 0.0;
        }

        private double SampleGoalYaw(double currentYaw)
        {
            double r = _rng.NextDouble();
            if (r < axisAlignedYawProbability)
                return _rng.Next(4) * 0.5 * Math.PI + (2.0 * _rng.NextDouble() - 1.0) * 0.1;
            if (r < axisAlignedYawProbability + 0.15)
                return currentYaw + (2.0 * _rng.NextDouble() - 1.0) * 0.3;
            return UniformAngle();
        }

        /// <summary>A position (with some heading) where the footprint clears every forbidden region by the margin.</summary>
        /// <summary>A pose with the footprint inside the team's start zone: the official spawn yaw half of the time,
        /// otherwise a multiple of 90 degrees, either with up to 0.15 rad of error.</summary>
        private bool SampleStartZonePose(out double x, out double y, out double yaw)
        {
            x = y = yaw = 0.0;
            NavRect z = _spec.start_zone;
            if (z == null || z.max_x <= z.min_x || z.max_y <= z.min_y) return false;
            double ax = _geometry.SignX * z.min_x, bx = _geometry.SignX * z.max_x;
            double ay = _geometry.SignY * z.min_y, by = _geometry.SignY * z.max_y;
            double minX = Math.Min(ax, bx), maxX = Math.Max(ax, bx), minY = Math.Min(ay, by), maxY = Math.Max(ay, by);
            // The spawn yaw mirrors with the field: x mirror -> pi - yaw, y mirror -> -yaw.
            double spawn = _spec.start_yaw;
            if (_geometry.SignX < 0) spawn = Math.PI - spawn;
            if (_geometry.SignY < 0) spawn = -spawn;
            for (int attempt = 0; attempt < 20; attempt++)
            {
                double baseYaw = _rng.NextDouble() < 0.5 ? spawn : 0.5 * Math.PI * _rng.Next(4);
                yaw = NavObservationBuilder.WrapAngle(baseYaw + Lerp(-0.15, 0.15, _rng.NextDouble()));
                double c = Math.Abs(Math.Cos(yaw)), s = Math.Abs(Math.Sin(yaw));
                double ex = c * _spec.footprint_half_x + s * _spec.footprint_half_y;
                double ey = s * _spec.footprint_half_x + c * _spec.footprint_half_y;
                if (maxX - minX < 2.0 * ex || maxY - minY < 2.0 * ey) continue;
                x = Lerp(minX + ex, maxX - ex, _rng.NextDouble());
                y = Lerp(minY + ey, maxY - ey, _rng.NextDouble());
                if (_geometry.FootprintFree(x, y, yaw, _spec.footprint_half_x, _spec.footprint_half_y, 0.01)) return true;
            }
            return false;
        }

        private void SampleFreePose(double margin, out double x, out double y)
        {
            NavRect b = _spec.sample_bounds;
            double ax = _geometry.SignX * b.min_x, bx = _geometry.SignX * b.max_x;
            double ay = _geometry.SignY * b.min_y, by = _geometry.SignY * b.max_y;
            for (int attempt = 0; ; attempt++)
            {
                x = Lerp(Math.Min(ax, bx), Math.Max(ax, bx), _rng.NextDouble());
                y = Lerp(Math.Min(ay, by), Math.Max(ay, by), _rng.NextDouble());
                // Any heading: the circumscribed footprint must be free.
                double half = Math.Sqrt(Sq(_spec.footprint_half_x) + Sq(_spec.footprint_half_y));
                if (_geometry.FootprintFree(x, y, 0.0, half, half, margin) || attempt > 1000) return;
            }
        }

        private void TruePose(out double x, out double y, out double yaw)
        {
            Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(_rb.position - Origin);
            x = ros.x;
            y = ros.y;
            yaw = -Mathf.DeltaAngle(0f, _rb.rotation.eulerAngles.y) * Mathf.Deg2Rad;
        }

        private double Distance(double x, double y) => Math.Sqrt(Sq(_goalX - x) + Sq(_goalY - y));
        private static Quaternion UnityRotation(double rosYaw) => Quaternion.Euler(0f, (float)(-rosYaw * Mathf.Rad2Deg), 0f);
        private double UniformAngle() => (2.0 * _rng.NextDouble() - 1.0) * Math.PI;
        private static double Lerp(double a, double b, double t) => a + (b - a) * t;
        private static double Sq(double v) => v * v;
        private static float Sq(float v) => v * v;

        private double Gaussian()
        {
            double u1 = 1.0 - _rng.NextDouble();
            double u2 = _rng.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }
    }
}
