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
    /// Tracks a prop's color (origin team), who last held it, field validity, and bucket containment.
    /// Exchange scoring is judged by color (rulebook III-2 c); the last holder decides III-6-2 a.
    /// </summary>
    public class KouroboPropState : MonoBehaviour
    {
        [Header("Origin Identity")]
        public PropKind kind = PropKind.Ball;
        public TagTeam originTag = TagTeam.Tag1;
        public FieldSide originSide = FieldSide.Left;

        [Header("Initial Spawn")]
        [SerializeField] private Vector3 initialUnityPos;
        [SerializeField] private Quaternion initialUnityRot = Quaternion.identity;

        public bool EnteredOwnExchangeZone { get; private set; }
        public bool OutOfFieldInvalid { get; private set; }
        public bool EnteredEnemyTerritoryInvalid { get; private set; }
        public bool IsHeldByRobot { get; private set; }
        public TagTeam LastTouchTag { get; private set; }
        public FieldSide LastTouchSide { get; private set; }
        public GameObject HolderRobot { get; private set; }
        /// <summary>True once a robot has held (carried) this prop since the last reset.</summary>
        public bool HasBeenHeld { get; private set; }
        /// <summary>Team of the robot that held this prop last, i.e. the one that placed it.</summary>
        public TagTeam LastHolderTag { get; private set; }
        public FieldSide LastHolderSide { get; private set; }

        private readonly HashSet<GameObject> _touchingRobots = new HashSet<GameObject>();
        private Rigidbody _rb;

        public Vector3 InitialUnityPos => initialUnityPos;
        public Quaternion InitialUnityRot => initialUnityRot;

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
            if (initialUnityPos == Vector3.zero && transform.position != Vector3.zero)
            {
                initialUnityPos = transform.position;
                initialUnityRot = transform.rotation;
            }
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

        public void ResetState(Vector3 spawnPosUnity, Quaternion spawnRotUnity)
        {
            initialUnityPos = spawnPosUnity;
            initialUnityRot = spawnRotUnity;
            EnteredOwnExchangeZone = false;
            OutOfFieldInvalid = false;
            EnteredEnemyTerritoryInvalid = false;
            LastTouchTag = originTag;
            LastTouchSide = originSide;
            HasBeenHeld = false;
            LastHolderTag = originTag;
            LastHolderSide = originSide;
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
            IsHeldByRobot = held;
            HolderRobot = held ? robot : null;
            if (held)
            {
                HasBeenHeld = true;
                LastHolderTag = robotTag;
                LastHolderSide = robotSide;
                RegisterRobotTouch(robotTag, robotSide);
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
        /// Exchange multiplier for this prop when it is placed on <paramref name="placedSide"/> of its own tag's mountain.
        /// III-2 c: exchange is judged by color, so a tagmate-colored prop on this side is x5 and a prop back on its own
        /// color's side is x1 even after a round trip. III-6-2 a: a prop that its own color's robot carried to the
        /// tagmate's side does not score (returns false).
        /// </summary>
        public bool TryGetExchangeMultiplier(FieldSide placedSide, out int multiplier)
        {
            multiplier = 1;
            if (placedSide == originSide) return true;
            if (HasBeenHeld && LastHolderTag == originTag && LastHolderSide == originSide) return false;
            multiplier = Kourobo2027RuleConfig.ExchangeMultiplier;
            return true;
        }

        public void MarkOutOfField()
        {
            OutOfFieldInvalid = true;
        }

        public void MarkEnteredEnemyTerritory()
        {
            EnteredEnemyTerritoryInvalid = true;
        }

        public bool IsTouchingAnyRobot => IsHeldByRobot || _touchingRobots.Count > 0;

        public bool IsUprightBucket()
        {
            if (kind != PropKind.Bucket) return false;
            return Vector3.Dot(transform.up, Vector3.up) > 0.65f;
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
            var all = FindObjectsByType<KouroboPropState>(FindObjectsSortMode.None);
            for (int i = 0; i < all.Length; i++)
            {
                var p = all[i];
                if (p == null || p.kind != PropKind.Ball) continue;
                if (ignoreHeldByOther && p.IsHeldByRobot && p.HolderRobot != HolderRobot) continue;
                if (ContainsBallCenter(p.transform.position)) result.Add(p);
            }
            return result;
        }

        public void UpdateZoneTracking(Kourobo2027RuleConfig cfg)
        {
            if (cfg == null) return;
            Vector3 ros = ROSCoordinateConverter.UnityToROSPosition(transform.position);

            if (!cfg.FenceInnerBounds.Contains(ros.x, ros.y) && ros.z < 0.25f)
            {
                // Outside fence at low height -> out of field
                if (Mathf.Abs(ros.x) > cfg.FenceInnerBounds.max_x + 0.05f ||
                    Mathf.Abs(ros.y) > cfg.FenceInnerBounds.max_y + 0.05f)
                {
                    OutOfFieldInvalid = true;
                }
            }

            if (cfg.GetExchangeZone(originTag).Contains(ros.x, ros.y))
            {
                EnteredOwnExchangeZone = true;
            }

            // Check if prop crossed into enemy tag territory. Mt. Fuji (summit, huts, trailheads) is shared (II-1).
            bool onMountain = cfg.MountainSharedBounds.Contains(ros.x, ros.y);
            if (!onMountain)
            {
                if (originTag == TagTeam.Tag1 && ros.y > 0.15f) EnteredEnemyTerritoryInvalid = true;
                if (originTag == TagTeam.Tag2 && ros.y < -0.15f) EnteredEnemyTerritoryInvalid = true;
            }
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
                _touchingRobots.Add(identity.gameObject);
                RegisterRobotTouch(identity.tagTeam, identity.fieldSide);
            }
            else
            {
                _touchingRobots.Remove(identity.gameObject);
            }
        }
    }
}
