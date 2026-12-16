using System.Collections.Generic;
using UnityEngine;
using RobotSim.Core;

namespace RobotSim.Rules
{
    public enum PropKind
    {
        Bucket = 0,
        Ball = 1
    }

    /// <summary>
    /// Tracks a prop's color (origin team), who held and touched it, whether it can still be used, and bucket
    /// containment. Exchange scoring is judged by color (rulebook ver2 III-2 c); the robot that placed it decides
    /// whether it scores at all (III-2 *7).
    /// </summary>
    public class KouroboPropState : MonoBehaviour
    {
        public const float BallRadiusM = 0.100f;
        // PO-24A: 273 mm rim, about 230 mm across the bottom, 255 mm high.
        public const float BucketRimRadiusM = 0.1365f;
        public const float BucketBottomRadiusM = 0.115f;
        public const float BucketHeightM = 0.255f;

        // An object resting this low inside a no-entry zone has gone into it (III-1-4).
        private const float NoEntryFloorContactM = 0.05f;
        // An object this close above the top of a 90 mm timber touches it (II-1, II-7).
        private const float TimberContactToleranceM = 0.006f;
        // A dropped object is blamed on the robot that let go of it for this long (II-1, II-7).
        private const float DropAttributionSec = 3f;
        // Objects the referees take off the field wait below the floor (the solid floor is 0.2 m thick).
        private const float RemovedParkingHeightM = -1.0f;

        [Header("Origin Identity")]
        public PropKind kind = PropKind.Ball;
        public TagTeam originTag = TagTeam.Tag1;
        public FieldSide originSide = FieldSide.Left;

        [Header("Initial Spawn")]
        [Tooltip("Taken from the prop's pose in the scene when Play Mode starts: move the prop itself to change it.")]
        [SerializeField] private Vector3 initialUnityPos;
        [Tooltip("Taken from the prop's pose in the scene when Play Mode starts: rotate the prop itself to change it.")]
        [SerializeField] private Quaternion initialUnityRot = Quaternion.identity;

        public bool EnteredOwnExchangeZone { get; private set; }
        public bool OutOfFieldInvalid { get; private set; }
        public bool EnteredEnemyTerritoryInvalid { get; private set; }
        /// <summary>Went into a no-entry zone (III-1-4).</summary>
        public bool EnteredNoEntryInvalid { get; private set; }
        /// <summary>Touched the top of a 90 mm timber, carried or dropped (II-1, II-7).</summary>
        public bool TouchedTimberTopInvalid { get; private set; }
        /// <summary>Was put on or into an enemy object (III-1-5, III-6-2 b).</summary>
        public bool PlacedOnEnemyInvalid { get; private set; }
        /// <summary>Was handed over from the tagmate on or above Mt. Fuji or a no-entry zone, so it never scores (III-1-6).</summary>
        public bool IllegalHandover { get; private set; }
        /// <summary>Taken off the field by the referees; it waits below the floor until the next reset.</summary>
        public bool IsRemovedFromPlay { get; private set; }
        /// <summary>Why the prop became unusable, for the event log.</summary>
        public string InvalidReason { get; private set; } = string.Empty;
        /// <summary>The robot whose carried or dropped object touched a timber top has been sent to a retry.</summary>
        public bool TimberFoulHandled { get; private set; }

        /// <summary>
        /// Objects that went out of the field, into the enemy territory or a no-entry zone, touched a timber top or
        /// were put on an enemy object cannot be used for the rest of the match (III-1-4, III-6-2 d).
        /// </summary>
        public bool IsUnusable => OutOfFieldInvalid || EnteredEnemyTerritoryInvalid || EnteredNoEntryInvalid ||
                                  TouchedTimberTopInvalid || PlacedOnEnemyInvalid || IsRemovedFromPlay;

        public bool IsHeldByRobot { get; private set; }
        public TagTeam LastTouchTag { get; private set; }
        public FieldSide LastTouchSide { get; private set; }
        public GameObject HolderRobot { get; private set; }
        /// <summary>True once a robot has held (carried) this prop since the last reset.</summary>
        public bool HasBeenHeld { get; private set; }
        /// <summary>Team of the robot that held this prop last, i.e. the one that placed it.</summary>
        public TagTeam LastHolderTag { get; private set; }
        public FieldSide LastHolderSide { get; private set; }
        public GameObject LastHolderRobot { get; private set; }

        private readonly Dictionary<GameObject, TagTeam> _touchingRobots = new Dictionary<GameObject, TagTeam>();
        private Rigidbody _rb;
        private Collider[] _colliders;
        private float _lastReleaseTime = float.NegativeInfinity;
        private bool _handoverCheckPending;
        private Vector3 _handoverPosUnity;

        public Vector3 InitialUnityPos => initialUnityPos;
        public Quaternion InitialUnityRot => initialUnityRot;

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
            // The pose in the scene is where the prop starts, and where match resets put it back: a prop moved or
            // lifted in the Editor falls from there, instead of jumping back to where the scene builder left it.
            initialUnityPos = transform.position;
            initialUnityRot = transform.rotation;
            ResetState(initialUnityPos, initialUnityRot);
        }

        public void ConfigureOrigin(PropKind propKind, TagTeam tag, FieldSide side, Vector3 spawnPosUnity, Quaternion spawnRotUnity)
        {
            kind = propKind;
            originTag = tag;
            originSide = side;
            initialUnityPos = spawnPosUnity;
            initialUnityRot = spawnRotUnity;
            ResetState(spawnPosUnity, spawnRotUnity);
        }

        public void ResetState(Vector3 spawnPosUnity, Quaternion spawnRotUnity, bool updateInitialPose = true)
        {
            if (updateInitialPose)
            {
                initialUnityPos = spawnPosUnity;
                initialUnityRot = spawnRotUnity;
            }
            EnteredOwnExchangeZone = false;
            OutOfFieldInvalid = false;
            EnteredEnemyTerritoryInvalid = false;
            EnteredNoEntryInvalid = false;
            TouchedTimberTopInvalid = false;
            PlacedOnEnemyInvalid = false;
            IllegalHandover = false;
            IsRemovedFromPlay = false;
            InvalidReason = string.Empty;
            TimberFoulHandled = false;
            LastTouchTag = originTag;
            LastTouchSide = originSide;
            HasBeenHeld = false;
            LastHolderTag = originTag;
            LastHolderSide = originSide;
            LastHolderRobot = null;
            _lastReleaseTime = float.NegativeInfinity;
            _handoverCheckPending = false;
            Teleport(spawnPosUnity, spawnRotUnity);
        }

        /// <summary>
        /// Puts the prop down at a new place, as the referees do after a retry (III-5-2), keeping its
        /// initial storage pose, holder history and validity.
        /// </summary>
        public void ReturnTo(Vector3 posUnity, Quaternion rotUnity)
        {
            Teleport(posUnity, rotUnity);
        }

        /// <summary>
        /// The referees take the prop off the field (III-1-4, III-1-5): it is parked below the floor, out of reach and
        /// out of sight of the sensors, until the next match reset.
        /// </summary>
        public void RemoveFromPlay(string reason)
        {
            if (IsRemovedFromPlay) return;
            IsRemovedFromPlay = true;
            if (string.IsNullOrEmpty(InvalidReason)) InvalidReason = reason;
            Vector3 p = transform.position;
            Teleport(new Vector3(p.x, RemovedParkingHeightM, p.z), Quaternion.identity);
            if (_rb != null) _rb.isKinematic = true;
        }

        private void Teleport(Vector3 posUnity, Quaternion rotUnity)
        {
            IsHeldByRobot = false;
            HolderRobot = null;
            _touchingRobots.Clear();

            if (_rb != null)
            {
                _rb.isKinematic = false;
                _rb.linearVelocity = Vector3.zero;
                _rb.angularVelocity = Vector3.zero;
                _rb.position = posUnity;
                _rb.rotation = rotUnity;
            }
            transform.SetPositionAndRotation(posUnity, rotUnity);
        }

        public void SetHeld(bool held, GameObject robot, TagTeam robotTag, FieldSide robotSide)
        {
            bool wasHeld = IsHeldByRobot;
            IsHeldByRobot = held;
            HolderRobot = held ? robot : null;
            if (held)
            {
                // III-1-6: taking an object the tagmate let go of is a handover; it must not happen on or above
                // Mt. Fuji or a no-entry zone (judged in UpdateZoneTracking, which has the zones).
                if (!wasHeld && HasBeenHeld && LastHolderTag == robotTag && LastHolderSide != robotSide)
                {
                    _handoverCheckPending = true;
                    _handoverPosUnity = transform.position;
                }
                HasBeenHeld = true;
                LastHolderTag = robotTag;
                LastHolderSide = robotSide;
                LastHolderRobot = robot;
                RegisterRobotTouch(robotTag, robotSide);
                // The holder ignores collisions with a held object, so a touch from before the grab never gets its
                // OnCollisionExit. Forget it: after the release, physics reports a touch that still exists anew.
                if (robot != null) _touchingRobots.Remove(robot);
            }
            else if (wasHeld)
            {
                _lastReleaseTime = Time.time;
            }
        }

        public void RegisterRobotTouch(TagTeam robotTag, FieldSide robotSide)
        {
            LastTouchTag = robotTag;
            LastTouchSide = robotSide;
        }

        public void MarkEnteredExchangeZone()
        {
            EnteredOwnExchangeZone = true;
        }

        /// <summary>
        /// Multiplier for this prop when it sits on <paramref name="placedSide"/> of Mt. Fuji, or false if it does not
        /// score there. III-2 c: the exchange is judged by color, so a tagmate-colored prop is x5 and a prop back on
        /// its own color's side is x1 even after a round trip. III-2 *7 / III-6-2 a: a prop on the tagmate's side of
        /// the robot that placed it scores nothing, whatever its color. III-1-6: neither does one handed over on or
        /// above Mt. Fuji or a no-entry zone.
        /// </summary>
        public bool TryGetScoreMultiplier(FieldSide placedSide, out int multiplier)
        {
            multiplier = 1;
            if (IllegalHandover) return false;
            if (HasBeenHeld && (LastHolderTag != originTag || LastHolderSide != placedSide)) return false;
            multiplier = placedSide == originSide ? 1 : Kourobo2027RuleConfig.ExchangeMultiplier;
            return true;
        }

        public void MarkOutOfField()
        {
            NoteInvalidReason("went out of the field");
            OutOfFieldInvalid = true;
        }

        public void MarkEnteredEnemyTerritory()
        {
            NoteInvalidReason("entered the enemy territory");
            EnteredEnemyTerritoryInvalid = true;
        }

        /// <summary>III-1-5 / III-6-2 b: the prop was put on or into an enemy object; the referees remove it.</summary>
        public void MarkPlacedOnEnemyObject()
        {
            NoteInvalidReason("was put on an enemy object");
            PlacedOnEnemyInvalid = true;
        }

        public void MarkTimberFoulHandled()
        {
            TimberFoulHandled = true;
        }

        private void NoteInvalidReason(string reason)
        {
            if (string.IsNullOrEmpty(InvalidReason)) InvalidReason = reason;
        }

        public bool IsTouchingAnyRobot => IsHeldByRobot || _touchingRobots.Count > 0;

        /// <summary>
        /// III-2 *2 / III-6-2 f: an object touched by a robot of its own tag is not placed. A held object is never
        /// placed. Touches by the enemy do not cancel the score (III-2 *3).
        /// </summary>
        public bool IsTouchingRobotOfTag(TagTeam tag)
        {
            if (IsHeldByRobot) return true;
            foreach (var kv in _touchingRobots)
            {
                if (kv.Key != null && kv.Value == tag) return true;
            }
            return false;
        }

        /// <summary>
        /// The robot to send to a forced retry when this object touches a timber top: the one carrying it, or the
        /// one that just dropped it (II-1, II-7).
        /// </summary>
        public bool TryGetResponsibleRobot(out GameObject robot)
        {
            robot = null;
            if (IsHeldByRobot && HolderRobot != null)
            {
                robot = HolderRobot;
                return true;
            }
            if (HasBeenHeld && LastHolderRobot != null && Time.time - _lastReleaseTime <= DropAttributionSec)
            {
                robot = LastHolderRobot;
                return true;
            }
            return false;
        }

        /// <summary>Not moving: a kinematic or settled body, or one without a Rigidbody (Edit Mode checks).</summary>
        public bool IsAtRest => _rb == null || _rb.isKinematic || _rb.linearVelocity.sqrMagnitude < 0.01f;

        public bool IsUprightBucket()
        {
            if (kind != PropKind.Bucket) return false;
            return Vector3.Dot(transform.up, Vector3.up) > 0.65f;
        }

        /// <summary>World bounds of the prop's own colliders (a sphere or a bucket shape when it has none).</summary>
        public Bounds GetWorldBounds()
        {
            if (_colliders == null || _colliders.Length == 0) _colliders = GetComponentsInChildren<Collider>(true);
            bool any = false;
            Bounds b = default;
            for (int i = 0; i < _colliders.Length; i++)
            {
                Collider c = _colliders[i];
                if (c == null || !c.enabled || c.isTrigger || !c.gameObject.activeInHierarchy) continue;
                if (!any)
                {
                    b = c.bounds;
                    any = true;
                }
                else
                {
                    b.Encapsulate(c.bounds);
                }
            }
            if (any) return b;
            if (kind == PropKind.Ball) return new Bounds(transform.position, Vector3.one * (2f * BallRadiusM));
            return new Bounds(transform.position + Vector3.up * (0.5f * BucketHeightM),
                new Vector3(2f * BucketRimRadiusM, BucketHeightM, 2f * BucketRimRadiusM));
        }

        /// <summary>Height of the prop's lowest point (a ball from its center, a bucket from its colliders).</summary>
        public float GetBottomHeight()
        {
            return kind == PropKind.Ball ? transform.position.y - BallRadiusM : GetWorldBounds().min.y;
        }

        /// <summary>
        /// Checks whether a ball (200mm dia) rests inside this upright bucket (PO-24A: 273mm dia x 255mm H).
        /// A second stacked ball has its center around y=0.31m with its lower half inside the 0.255m rim.
        /// </summary>
        public bool ContainsBallCenter(Vector3 ballWorldPos)
        {
            if (kind != PropKind.Bucket || !IsUprightBucket()) return false;
            Vector3 local = transform.InverseTransformPoint(ballWorldPos);
            float radial = Mathf.Sqrt(local.x * local.x + local.z * local.z);
            return local.y >= -0.01f && local.y <= 0.36f && radial <= 0.138f;
        }

        public List<KouroboPropState> FindContainedBalls(bool ignoreHeldByOther = true)
        {
            var result = new List<KouroboPropState>();
            if (kind != PropKind.Bucket || !IsUprightBucket()) return result;
            var all = FindObjectsByType<KouroboPropState>();
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != PropKind.Ball || p.IsRemovedFromPlay) continue;
                if (ignoreHeldByOther && p.IsHeldByRobot && p.HolderRobot != HolderRobot) continue;
                if (ContainsBallCenter(p.transform.position)) result.Add(p);
            }
            return result;
        }

        public void UpdateZoneTracking(Kourobo2027RuleConfig cfg)
        {
            if (cfg == null || IsRemovedFromPlay) return;
            Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(transform.position);

            if (!cfg.FenceInnerBounds.Contains(ros.x, ros.y) && ros.z < 0.25f)
            {
                // Outside fence at low height -> out of field
                if (Mathf.Abs(ros.x) > cfg.FenceInnerBounds.max_x + 0.05f ||
                    Mathf.Abs(ros.y) > cfg.FenceInnerBounds.max_y + 0.05f)
                {
                    MarkOutOfField();
                }
            }

            if (cfg.GetExchangeZone(originTag).Contains(ros.x, ros.y))
            {
                EnteredOwnExchangeZone = true;
            }

            // Check if prop crossed into enemy tag territory. Mt. Fuji has no front-back boundary (II-1, II-6).
            bool onMountain = cfg.MountainSharedBounds.Contains(ros.x, ros.y);
            if (!onMountain)
            {
                if ((originTag == TagTeam.Tag1 && ros.y > 0.15f) || (originTag == TagTeam.Tag2 && ros.y < -0.15f))
                {
                    MarkEnteredEnemyTerritory();
                }
            }

            // III-1-4: an object that went into a no-entry zone (resting on its floor) cannot be used
            if (!IsHeldByRobot && (cfg.NoEntryTag1.Contains(ros.x, ros.y) || cfg.NoEntryTag2.Contains(ros.x, ros.y)) &&
                GetBottomHeight() < NoEntryFloorContactM)
            {
                NoteInvalidReason("went into a no-entry zone");
                EnteredNoEntryInvalid = true;
            }

            // II-1 / II-7: objects must not touch the top of the 90 mm timbers, whether carried or dropped
            if (!TouchedTimberTopInvalid && TouchesTimberTop(cfg))
            {
                NoteInvalidReason("touched the top of a 90mm timber");
                TouchedTimberTopInvalid = true;
            }

            if (_handoverCheckPending)
            {
                _handoverCheckPending = false;
                Vector3 h = ROSCoordinateConverter.UnityToROSPosition(_handoverPosUnity);
                if (cfg.MountainSharedBounds.Contains(h.x, h.y) ||
                    cfg.NoEntryTag1.Contains(h.x, h.y) || cfg.NoEntryTag2.Contains(h.x, h.y))
                {
                    IllegalHandover = true;
                }
            }
        }

        /// <summary>
        /// A ball touches a timber top when its contact point is on the top face (the contact normal is within 45°
        /// of vertical): a ball rolling against the side of a 90 mm timber touches only its edge and does not count.
        /// A bucket touches it when its lowest point rests at the top height over the timber.
        /// </summary>
        private bool TouchesTimberTop(Kourobo2027RuleConfig cfg)
        {
            float top = cfg.TimberHeightM;
            IReadOnlyList<RosBounds2D> timbers = cfg.TimberFootprints;
            if (kind == PropKind.Ball)
            {
                Vector3 c = ROSCoordinateConverter.UnityToROSPosition(transform.position);
                float dz = c.z - top;
                if (dz <= 0f || dz > BallRadiusM + TimberContactToleranceM) return false;
                for (int i = 0; i < timbers.Count; i++)
                {
                    RosBounds2D t = timbers[i];
                    float dx = Mathf.Max(t.min_x - c.x, 0f, c.x - t.max_x);
                    float dy = Mathf.Max(t.min_y - c.y, 0f, c.y - t.max_y);
                    float d = Mathf.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (d <= BallRadiusM + TimberContactToleranceM && dz >= 0.7f * d) return true;
                }
                return false;
            }

            Bounds b = GetWorldBounds();
            if (b.min.y < top - 0.03f || b.min.y > top + TimberContactToleranceM) return false;
            float minX = b.min.z, maxX = b.max.z, minY = -b.max.x, maxY = -b.min.x;
            for (int i = 0; i < timbers.Count; i++)
            {
                RosBounds2D t = timbers[i];
                if (Mathf.Min(maxX, t.max_x) - Mathf.Max(minX, t.min_x) > 0.02f &&
                    Mathf.Min(maxY, t.max_y) - Mathf.Max(minY, t.min_y) > 0.02f)
                    return true;
            }
            return false;
        }

        private void OnCollisionEnter(Collision collision)
        {
            TrackRobotCollision(collision.collider, true);
        }

        private void OnCollisionExit(Collision collision)
        {
            TrackRobotCollision(collision.collider, false);
        }

        private void TrackRobotCollision(Collider other, bool entering)
        {
            if (other == null) return;
            var identity = other.GetComponentInParent<KouroboRobotIdentity>();
            if (identity == null) return;
            if (entering)
            {
                _touchingRobots[identity.gameObject] = identity.tagTeam;
                RegisterRobotTouch(identity.tagTeam, identity.fieldSide);
            }
            else
            {
                _touchingRobots.Remove(identity.gameObject);
            }
        }
    }
}
