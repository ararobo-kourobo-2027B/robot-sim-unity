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
    /// Tracks ownership, exchange-zone transfer state, field validity, and bucket containment for a prop.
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
        public bool ExchangedWithTagmate { get; private set; }
        public bool OutOfFieldInvalid { get; private set; }
        public bool EnteredEnemyTerritoryInvalid { get; private set; }
        public bool IsHeldByRobot { get; private set; }
        public TagTeam LastTouchTag { get; private set; }
        public FieldSide LastTouchSide { get; private set; }
        public GameObject HolderRobot { get; private set; }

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
            ExchangedWithTagmate = false;
            OutOfFieldInvalid = false;
            EnteredEnemyTerritoryInvalid = false;
            IsHeldByRobot = false;
            HolderRobot = null;
            LastTouchTag = originTag;
            LastTouchSide = originSide;
            _touchingRobots.Clear();

            if (_rb != null)
            {
                _rb.isKinematic = false;
                _rb.linearVelocity = Vector3.zero;
                _rb.angularVelocity = Vector3.zero;
                _rb.position = spawnPosUnity;
                _rb.rotation = spawnRotUnity;
            }
            transform.SetPositionAndRotation(spawnPosUnity, spawnRotUnity);
        }

        public void SetHeld(bool held, GameObject robot, TagTeam robotTag, FieldSide robotSide)
        {
            IsHeldByRobot = held;
            HolderRobot = held ? robot : null;
            if (held)
            {
                RegisterRobotTouch(robotTag, robotSide);
            }
        }

        public void RegisterRobotTouch(TagTeam robotTag, FieldSide robotSide)
        {
            LastTouchTag = robotTag;
            LastTouchSide = robotSide;
            if (robotTag != originTag)
            {
                // Enemy object touched/used by opposing tag cannot be scored by opposing tag;
                // rulebook III-2*3 protects victims, handled in match manager if needed.
                return;
            }
            if (robotSide != originSide && EnteredOwnExchangeZone)
            {
                ExchangedWithTagmate = true;
            }
            else if (robotSide == originSide && ExchangedWithTagmate && EnteredOwnExchangeZone)
            {
                // Rulebook III-2-c: returning back to original color cancels exchange bonus.
                ExchangedWithTagmate = false;
            }
        }

        public void MarkEnteredExchangeZone()
        {
            EnteredOwnExchangeZone = true;
        }

        public void MarkExchangedDirect(bool exchanged)
        {
            EnteredOwnExchangeZone = exchanged;
            ExchangedWithTagmate = exchanged;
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

            // Check if prop crossed completely into enemy tag territory (excluding shared mountain center)
            bool onMountain = cfg.HutBounds.Contains(ros.x, ros.y) || cfg.SummitBounds.Contains(ros.x, ros.y);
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
