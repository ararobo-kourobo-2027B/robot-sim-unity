#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEditor;
using UnityEngine;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.Editor
{
    /// <summary>
    /// EditMode automated verification for Kourobo 2027 rules, scoring, and 3D foul detection,
    /// against the official field drawing ver2 (2026-12-13) and rulebook ver2 (12月13日修正版).
    /// The referee only sees the objects each check creates, never the scene's own robots and props.
    /// Callable via: unity command script eval 'return RobotSim.Editor.Kourobo2027RuleVerification.Run();'
    /// </summary>
    public static class Kourobo2027RuleVerification
    {
        [Serializable]
        public sealed class Report
        {
            public bool passed;
            public int assertions;
            public string error;
        }

        private const float BucketRadius = 0.1365f;
        private static Report _report;

        private static void Check(bool condition, string message)
        {
            _report.assertions++;
            if (!condition) throw new InvalidOperationException(message);
        }

        private static void CheckNear(float actual, float expected, string what)
        {
            Check(Mathf.Abs(actual - expected) < 0.0015f, $"{what}: expected {expected:F3}, got {actual:F3}");
        }

        private static void CheckBounds(RosBounds2D b, float minX, float maxX, float minY, float maxY, string what)
        {
            CheckNear(b.min_x, minX, what + ".min_x");
            CheckNear(b.max_x, maxX, what + ".max_x");
            CheckNear(b.min_y, minY, what + ".min_y");
            CheckNear(b.max_y, maxY, what + ".max_y");
        }

        [MenuItem("RobotSim/Verify Kourobo 2027 Rules")]
        public static string Run()
        {
            _report = new Report();
            var createdObjects = new List<GameObject>();

            try
            {
                var cfg = Kourobo2027RuleConfig.LoadDefault();
                VerifyOfficialLayout(cfg);

                var mgr = CreateManager("Verify_MatchManager", createdObjects);

                VerifyFouls(mgr, createdObjects);
                VerifyPropTerritory(mgr, cfg, createdObjects);
                VerifyScoring(mgr, createdObjects);
                VerifyObjectRules(mgr, createdObjects);
                VerifyVGoal(createdObjects);
                VerifyAiPlacementSlots(mgr, cfg, createdObjects);
                VerifyRetryReturns(mgr, cfg, createdObjects);
                VerifyRandomizedStorage(mgr, cfg, createdObjects);

                _report.passed = true;
            }
            catch (Exception ex)
            {
                _report.passed = false;
                _report.error = ex.ToString();
            }
            finally
            {
                foreach (var go in createdObjects)
                {
                    if (go != null) UnityEngine.Object.DestroyImmediate(go);
                }
            }

            string json = JsonUtility.ToJson(_report, true);
            Debug.Log($"[Kourobo2027RuleVerification] {json}");
            return json;
        }

        private static Kourobo2027MatchManager CreateManager(string name, List<GameObject> created)
        {
            GameObject mgrObj = new GameObject(name);
            created.Add(mgrObj);
            var mgr = mgrObj.AddComponent<Kourobo2027MatchManager>();
            mgr.CapMode = ScoringCapMode.UnlimitedPerTier_Max600;
            mgr.UseParticipants(null, null);
            return mgr;
        }

        // 1. Zones of config/kourobo2027_map.json match the official drawing (ver2 keeps the ver1 dimensions)
        private static void VerifyOfficialLayout(Kourobo2027RuleConfig cfg)
        {
            CheckBounds(cfg.SummitBounds, -0.648f, 0.648f, -0.425f, 0.425f, "Summit (4 desks 648x425)");
            Check(Mathf.Abs(cfg.SummitHeightM - 1.52f) < 0.01f, "Summit height must be 1.52m.");
            Check(Mathf.Abs(cfg.LowerDeskTopM - 0.76f) < 0.01f, "The lower summit desk top must be at 0.76m.");
            CheckBounds(cfg.HutBounds, -1.648f, 1.648f, -0.425f, 0.425f, "Hut (1000 wide each side)");
            CheckBounds(cfg.GetHutBox(FieldSide.Left), -1.648f, -0.648f, -0.425f, 0.425f, "Left hut box");
            CheckBounds(cfg.GetHutBox(FieldSide.Right), 0.648f, 1.648f, -0.425f, 0.425f, "Right hut box");
            Check(Mathf.Abs(cfg.HutHeightM - 0.60f) < 0.01f, "Hut height must be 0.60m.");
            CheckBounds(cfg.MountainSharedBounds, -2.86f, 2.86f, -0.425f, 0.425f, "Mt. Fuji");
            CheckBounds(cfg.NoEntryTag1, -0.558f, 0.558f, -0.835f, -0.425f, "No-entry Tag1 (1116x410)");
            CheckBounds(cfg.NoEntryTag2, -0.558f, 0.558f, 0.425f, 0.835f, "No-entry Tag2 (1116x410)");
            CheckBounds(cfg.NoEntryFrameTag1, -0.648f, 0.648f, -0.925f, -0.425f, "No-entry frame Tag1");
            CheckBounds(cfg.DividerTag1, -0.045f, 0.045f, -2.10f, -0.925f, "Tagmate-boundary timber Tag1");
            CheckBounds(cfg.DividerTag2, -0.045f, 0.045f, 0.925f, 2.10f, "Tagmate-boundary timber Tag2");
            Check(Mathf.Abs(cfg.TimberHeightM - 0.09f) < 0.001f, "The timbers must be 90 mm high.");
            Check(cfg.TimberFootprints.Count == 8, $"Expected 8 timber footprints (2 boundary timbers + 2x3 frame sides), got {cfg.TimberFootprints.Count}.");
            CheckBounds(cfg.ExchangeTag1, -0.45f, 0.45f, -3.30f, -2.10f, "Exchange Tag1 (900x1200)");
            CheckBounds(cfg.ExchangeTag2, -0.45f, 0.45f, 2.10f, 3.30f, "Exchange Tag2 (900x1200)");
            CheckBounds(cfg.GetTrailheadZone(TagTeam.Tag1, FieldSide.Left), -2.86f, -1.648f, -0.425f, 0f, "Trailhead Tag1 Left");
            CheckBounds(cfg.GetTrailheadZone(TagTeam.Tag2, FieldSide.Right), 1.648f, 2.86f, 0f, 0.425f, "Trailhead Tag2 Right");
            CheckBounds(cfg.GetTrailheadFloor(FieldSide.Left), -2.86f, -1.648f, -0.425f, 0.425f, "Left trailhead floor (both tags)");
            CheckBounds(cfg.GetStorageZone(TagTeam.Tag1, FieldSide.Left), -3.25f, -2.90f, -2.40f, 0f, "Storage Tag1 Left (350x2400)");
            CheckBounds(cfg.GetStorageZone(TagTeam.Tag2, FieldSide.Right), 2.90f, 3.25f, 0f, 2.40f, "Storage Tag2 Right (350x2400)");

            foreach (TagTeam tag in new[] { TagTeam.Tag1, TagTeam.Tag2 })
            {
                foreach (FieldSide side in new[] { FieldSide.Left, FieldSide.Right })
                {
                    RosBounds2D start = cfg.GetStartZone(tag, side);
                    string name = Kourobo2027RuleConfig.TeamKey(tag, side);
                    CheckNear(start.max_x - start.min_x, 0.90f, $"Start zone {name} width");
                    CheckNear(start.max_y - start.min_y, 0.90f, $"Start zone {name} depth");
                    Vector4 spawn = cfg.GetSpawnRos(tag, side);
                    CheckNear(spawn.x, start.Center.x, $"Spawn {name} x");
                    CheckNear(spawn.y, start.Center.y, $"Spawn {name} y");
                    // II-2: the robot (700 mm square at the start) is fully inside the start zone
                    Check(start.Contains(spawn.x - 0.35f, spawn.y - 0.35f) && start.Contains(spawn.x + 0.35f, spawn.y + 0.35f),
                        $"A 700mm robot at spawn {name} must fit inside its start zone.");
                }
            }

            Check(Kourobo2027RuleConfig.GetTeamColor(TagTeam.Tag1, FieldSide.Left) == TeamColor.Red, "Tag1 left must be red.");
            Check(Kourobo2027RuleConfig.GetTeamColor(TagTeam.Tag1, FieldSide.Right) == TeamColor.Blue, "Tag1 right must be blue.");
            Check(Kourobo2027RuleConfig.GetTeamColor(TagTeam.Tag2, FieldSide.Left) == TeamColor.Blue, "Tag2 left must be blue.");
            Check(Kourobo2027RuleConfig.GetTeamColor(TagTeam.Tag2, FieldSide.Right) == TeamColor.Red, "Tag2 right must be red.");
        }

        // 2. Forced-retry fouls (III-6-1) for a 0.60m chassis and a 0.40m x 0.16m arm
        private static void VerifyFouls(Kourobo2027MatchManager mgr, List<GameObject> created)
        {
            GameObject robotObj = new GameObject("Verify_FoulRobot");
            created.Add(robotObj);
            var id = robotObj.AddComponent<KouroboRobotIdentity>();
            id.tagTeam = TagTeam.Tag1;
            id.fieldSide = FieldSide.Left;
            var chassis = robotObj.AddComponent<BoxCollider>();
            chassis.size = new Vector3(0.60f, 0.40f, 0.60f);
            chassis.center = new Vector3(0f, 0.22f, 0f);
            GameObject armObj = new GameObject("Verify_Arm");
            armObj.transform.SetParent(robotObj.transform, false);
            var armCol = armObj.AddComponent<BoxCollider>();
            armCol.size = new Vector3(0.16f, 0.04f, 0.40f); // ROS: 0.40 along x, 0.16 along y, 0.04 high

            void Pose(float cx, float cy, float ax, float ay, float az)
            {
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(cx, cy, 0.02f);
                armObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(ax, ay, az);
                Physics.SyncTransforms();
            }
            void ExpectFoul(string what, string reasonPart)
            {
                Check(mgr.CheckRobotFoul(id, out string r) && r.Contains(reasonPart), $"{what} must foul with '{reasonPart}', got: '{r}'");
            }
            void ExpectNoFoul(string what)
            {
                Check(!mgr.CheckRobotFoul(id, out string r), $"{what} must NOT foul, got: {r}");
            }

            // No-entry zone and its frame (II-7, III-6-1 d)
            Pose(-0.40f, -1.35f, -0.40f, -0.65f, 1.55f);
            ExpectNoFoul("Elevated arm over the own part of the own no-entry zone");
            Pose(-0.40f, -0.70f, -0.40f, -0.70f, 0.60f);
            ExpectFoul("Chassis on the no-entry floor", "No-entry");
            Pose(-0.40f, -1.24f, -0.40f, -1.24f, 0.60f);
            ExpectNoFoul("Chassis against the outer face of the no-entry frame");
            Pose(-0.40f, -1.18f, -0.40f, -1.18f, 0.60f);
            ExpectFoul("Chassis on top of the no-entry frame", "timber");
            Pose(-0.40f, -1.40f, -0.40f, -0.88f, 0.12f);
            ExpectNoFoul("Arm just above the frame (own part airspace, frame included)");
            Pose(-0.40f, -1.40f, -0.40f, -0.88f, 0.11f);
            ExpectFoul("Arm resting on the frame top", "timber");
            Pose(-0.40f, -1.40f, -0.30f, -0.60f, 0.095f);
            ExpectNoFoul("Arm floating inside own no-entry zone away from inner walls");
            Pose(-0.40f, -1.40f, -0.30f, -0.753f, 0.095f);
            ExpectFoul("Arm touching the inner face of the no-entry frame", "inner face");

            // Tagmate boundary (II-1, III-6-1 h, k): no Mt. Fuji exemption since ver2
            Pose(0.35f, -1.60f, 0.35f, -1.60f, 0.60f);
            ExpectFoul("Crossing the tagmate boundary outside the exchange zone", "tagmate");
            Pose(0.10f, -2.80f, 0.10f, -2.80f, 0.60f);
            ExpectNoFoul("Crossing x=0 with the whole robot inside the exchange zone");
            Pose(0.25f, -2.80f, 0.25f, -2.80f, 0.60f);
            ExpectFoul("Chassis sticking out of the 900mm wide exchange zone", "tagmate");
            Pose(0.10f, -2.20f, 0.10f, -2.20f, 0.60f);
            ExpectFoul("Chassis across x=0 sticking out of the exchange zone onto the boundary timber", "timber");
            Pose(-0.35f, -1.60f, -0.35f, -1.60f, 0.60f);
            ExpectNoFoul("Chassis against the own-side face of the boundary timber");
            Pose(-0.33f, -1.60f, -0.33f, -1.60f, 0.60f);
            ExpectFoul("Chassis riding onto the boundary timber", "timber");
            Pose(-0.44f, -1.60f, -0.15f, -1.60f, 0.30f);
            ExpectNoFoul("Arm in the airspace above the boundary timber, up to its far face");
            Pose(-0.44f, -1.60f, -0.12f, -1.60f, 0.30f);
            ExpectFoul("Arm past the far face of the boundary timber", "tagmate");
            Pose(-0.44f, -2.10f, -0.15f, -2.10f, 0.30f);
            ExpectNoFoul("Arm straddling exchange zone and divider airspace within divider width");
            Pose(-0.44f, -2.10f, 0.0f, -2.10f, 0.30f);
            ExpectFoul("Arm straddling exchange zone and divider airspace wider than divider", "tagmate");
            Pose(-0.44f, -1.60f, -0.15f, -1.60f, 0.11f);
            ExpectFoul("Arm resting on the boundary timber", "timber");
            Pose(-0.44f, -1.44f, 0.0f, -0.30f, 1.65f);
            ExpectFoul("Arm over the summit across x=0 (the desk seam)", "tagmate");
            Pose(-0.44f, -1.44f, 0.0f, -0.65f, 1.55f);
            ExpectFoul("Arm over the tagmate part of the no-entry zone", "tagmate");

            // Enemy territory (III-6-1 c): Mt. Fuji has no front-back boundary
            Pose(-1.50f, 0.80f, -1.50f, 0.80f, 0.60f);
            ExpectFoul("Entering Tag2 territory", "enemy");
            Pose(-2.25f, 0.05f, -2.25f, 0.05f, 0.60f);
            ExpectNoFoul("Chassis across y=0 on the trailhead");
            Pose(-2.25f, 0.20f, -2.25f, 0.20f, 0.60f);
            ExpectFoul("Chassis past the trailhead into Tag2 territory", "enemy");
            Pose(-2.95f, -0.20f, -2.95f, -0.20f, 0.60f);
            ExpectFoul("Chassis across y=0 at the storage, outside Mt. Fuji", "enemy");
            Pose(-0.44f, -1.44f, -0.30f, 0.20f, 1.65f);
            ExpectNoFoul("Arm over Tag2's half of the own side of the summit");
            Pose(-0.44f, -1.44f, -0.30f, 0.45f, 1.65f);
            ExpectFoul("Arm past the summit into Tag2 airspace", "enemy");
            Pose(-0.44f, -1.44f, -0.30f, 0.60f, 1.55f);
            ExpectFoul("Arm over Tag2's no-entry zone", "enemy");
            Pose(-3.20f, -1.00f, -3.20f, -1.00f, 0.60f);
            ExpectFoul("Chassis outside the fence", "Out of field");

            // Mt. Fuji furniture (III-6-1 k, o)
            Pose(-0.44f, -1.44f, -0.30f, -0.20f, 1.55f);
            ExpectNoFoul("Arm 1 cm above the upper summit desk top");
            Pose(-0.44f, -1.44f, -0.30f, -0.20f, 1.54f);
            ExpectFoul("Arm on the upper summit desk top", "summit desk");
            Pose(-1.20f, -0.96f, -1.20f, -0.20f, 0.64f);
            ExpectNoFoul("Arm above the hut top");
            Pose(-1.20f, -0.96f, -1.20f, -0.20f, 0.62f);
            ExpectFoul("Arm on the hut top", "hut");
            Pose(-0.44f, -1.44f, -0.30f, -0.40f, 0.30f);
            ExpectFoul("Arm under the lower summit desk", "under the lower summit desk");

            // Tag2 mirror: the trailhead toward Tag1 is allowed, beyond it is not
            id.tagTeam = TagTeam.Tag2;
            id.fieldSide = FieldSide.Right;
            Pose(2.25f, -0.05f, 2.25f, -0.05f, 0.60f);
            ExpectNoFoul("Tag2 chassis across y=0 on the trailhead");
            Pose(2.25f, -0.20f, 2.25f, -0.20f, 0.60f);
            ExpectFoul("Tag2 chassis past the trailhead into Tag1 territory", "enemy");
            Pose(-0.10f, 2.80f, -0.10f, 2.80f, 0.60f);
            ExpectNoFoul("Tag2 right robot across x=0 inside its exchange zone");
            Pose(0.44f, 1.60f, 0.15f, 1.60f, 0.30f);
            ExpectNoFoul("Tag2 right arm above its boundary timber");
            Pose(0.44f, 1.44f, 0.0f, 0.30f, 1.65f);
            ExpectFoul("Tag2 right arm over the summit across x=0", "tagmate");
        }

        // 3. Unusable objects (III-1-4): enemy territory, no-entry zones, timber tops; the referees take them away
        private static void VerifyPropTerritory(Kourobo2027MatchManager mgr, Kourobo2027RuleConfig cfg, List<GameObject> created)
        {
            var ballObj = CreateTestBall("Verify_TerritoryBall", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-2.20f, 0.30f, 0.10f));
            created.Add(ballObj);
            var ball = ballObj.GetComponent<KouroboPropState>();
            void At(GameObject go, float x, float y, float z)
            {
                go.transform.position = ROSCoordinateConverter.ROSToUnityPosition(x, y, z);
                Physics.SyncTransforms();
            }

            ball.UpdateZoneTracking(cfg);
            Check(!ball.IsUnusable, "A Tag1 ball on the trailhead past y=0 must stay usable.");
            At(ballObj, -2.20f, 0.50f, 0.10f);
            ball.UpdateZoneTracking(cfg);
            Check(ball.EnteredEnemyTerritoryInvalid && ball.IsUnusable, "A Tag1 ball past Mt. Fuji in Tag2 territory must become unusable.");

            ball.ResetState(ROSCoordinateConverter.ROSToUnityPosition(-0.30f, -0.60f, 1.00f), Quaternion.identity);
            ball.UpdateZoneTracking(cfg);
            Check(!ball.IsUnusable, "A ball falling through the airspace of a no-entry zone is still usable.");
            At(ballObj, -0.30f, -0.60f, 0.10f);
            ball.UpdateZoneTracking(cfg);
            Check(ball.EnteredNoEntryInvalid, "A ball on the no-entry floor must become unusable.");

            ball.ResetState(ROSCoordinateConverter.ROSToUnityPosition(-0.1445f, -1.50f, 0.10f), Quaternion.identity);
            ball.UpdateZoneTracking(cfg);
            Check(!ball.TouchedTimberTopInvalid, "A ball on the floor against the side of the boundary timber does not touch its top.");
            At(ballObj, 0.0f, -1.50f, 0.19f);
            ball.UpdateZoneTracking(cfg);
            Check(ball.TouchedTimberTopInvalid, "A ball on top of the boundary timber must become unusable.");
            ball.ResetState(ROSCoordinateConverter.ROSToUnityPosition(-0.30f, -0.88f, 0.19f), Quaternion.identity);
            ball.UpdateZoneTracking(cfg);
            Check(ball.TouchedTimberTopInvalid, "A ball on top of the no-entry frame must become unusable.");

            var bucketObj = CreateTestBucket("Verify_TimberBucket", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-0.20f, -1.50f, 0.0f));
            created.Add(bucketObj);
            var bucket = bucketObj.GetComponent<KouroboPropState>();
            Physics.SyncTransforms();
            bucket.UpdateZoneTracking(cfg);
            Check(!bucket.IsUnusable, "A bucket on the floor next to the boundary timber stays usable.");
            At(bucketObj, 0.0f, -1.50f, 0.09f);
            bucket.UpdateZoneTracking(cfg);
            Check(bucket.TouchedTimberTopInvalid, "A bucket resting on the boundary timber must become unusable.");

            // A ball the robot just dropped onto a timber: that robot is sent to a retry and the ball is taken away
            GameObject robotObj = new GameObject("Verify_DropRobot");
            created.Add(robotObj);
            var id = robotObj.AddComponent<KouroboRobotIdentity>();
            id.tagTeam = TagTeam.Tag1;
            id.fieldSide = FieldSide.Left;
            robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.60f, -1.50f, 0.02f);
            ball.ResetState(ROSCoordinateConverter.ROSToUnityPosition(0.0f, -1.50f, 0.19f), Quaternion.identity);
            ball.SetHeld(true, robotObj, TagTeam.Tag1, FieldSide.Left);
            ball.SetHeld(false, null, TagTeam.Tag1, FieldSide.Left);
            mgr.EnforceFoulForcedRetry = true;
            mgr.UseParticipants(new[] { id }, new[] { ball });
            int retriesBefore = id.ForcedRetryCount;
            mgr.UpdatePropRules();
            Check(id.ForcedRetryCount == retriesBefore + 1, "The robot that dropped a ball onto a timber top must be sent to a forced retry.");
            Check(ball.IsRemovedFromPlay && ball.transform.position.y < -0.5f, "A ball that touched a timber top must be taken off the field.");
            mgr.UpdatePropRules();
            Check(id.ForcedRetryCount == retriesBefore + 1, "One timber contact must cause one retry only.");

            ball.ResetState(ball.InitialUnityPos, Quaternion.identity);
            Check(!ball.IsUnusable && !ball.IsRemovedFromPlay, "A match reset must bring a removed ball back.");
            mgr.UseParticipants(null, null);
            ballObj.SetActive(false);
            bucketObj.SetActive(false);
        }

        // 4. Scoring (III-2): tier multipliers, exchange judged by color, only the placing robot's own side counts
        private static void VerifyScoring(Kourobo2027MatchManager mgr, List<GameObject> created)
        {
            var props = new List<KouroboPropState>();
            Vector3 slot0 = RobotMechanismController.GetBucketSlotLocalOffset(0);
            Vector3 slot1 = RobotMechanismController.GetBucketSlotLocalOffset(1);
            Check(Vector3.Distance(slot0, slot1) >= 0.200f,
                $"Bucket ball slots 0 and 1 must not overlap (dist={Vector3.Distance(slot0, slot1):F4}m < 0.200m).");

            // Tagmate-colored (blue) bucket + 2 balls placed by Tag1-Left on its side of the summit: (1 + 2*2) * 4 * 5 = 100
            Vector3 summitSlot = ROSCoordinateConverter.ROSToUnityPosition(-0.335f, -0.145f, 1.52f);
            GameObject bucketObj = CreateTestBucket("Verify_Bucket_Summit", TagTeam.Tag1, FieldSide.Right, summitSlot);
            created.Add(bucketObj);
            var bucketProp = bucketObj.GetComponent<KouroboPropState>();
            GameObject ball1 = CreateTestBall("Verify_Ball1", TagTeam.Tag1, FieldSide.Right, bucketObj.transform.TransformPoint(slot0));
            GameObject ball2 = CreateTestBall("Verify_Ball2", TagTeam.Tag1, FieldSide.Right, bucketObj.transform.TransformPoint(slot1));
            created.Add(ball1);
            created.Add(ball2);
            props.AddRange(new[] { bucketProp, ball1.GetComponent<KouroboPropState>(), ball2.GetComponent<KouroboPropState>() });
            PlacedBy(bucketProp, TagTeam.Tag1, FieldSide.Left);
            PlacedBy(ball1.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            PlacedBy(ball2.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            Check(bucketProp.ContainsBallCenter(ball1.transform.position), "Slot 0 ball must be contained in upright bucket.");
            Check(bucketProp.ContainsBallCenter(ball2.transform.position), "Slot 1 stacked ball must be contained in upright bucket.");

            ExpectScore(mgr, props, 100, "exchanged summit set");
            Check(mgr.Tag1Score.exchangedObjectCount == 3, $"Expected 3 exchanged objects, got {mgr.Tag1Score.exchangedObjectCount}");
            Check(mgr.Tag1Score.summitObjectCount == 3, $"Expected 3 summit objects, got {mgr.Tag1Score.summitObjectCount}");

            // Carry the filled bucket with the mechanism and release it on the summit again
            GameObject carrier = new GameObject("Verify_Carrier");
            created.Add(carrier);
            var carrierId = carrier.AddComponent<KouroboRobotIdentity>();
            carrierId.tagTeam = TagTeam.Tag1;
            carrierId.fieldSide = FieldSide.Left;
            carrier.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.44f, -1.44f, 0.02f);
            var mech = carrier.AddComponent<RobotMechanismController>();
            mech.EnableManualInput = false;
            mech.EnableRosControl = false;
            Check(mech.GrabBucket(bucketProp), "GrabBucket must succeed on upright friendly bucket.");
            Check(mech.CarriedBallsInBucketCount == 2,
                $"Grabbing a 2-ball filled bucket must carry both balls (got {mech.CarriedBallsInBucketCount}).");
            ExpectScore(mgr, props, 0, "set held by the robot");
            mech.ReleaseBucket(ROSCoordinateConverter.ROSToUnityPosition(-0.165f, -0.38f, 1.52f));
            Physics.SyncTransforms();
            Check(bucketProp.FindContainedBalls(ignoreHeldByOther: false).Count == 2,
                "Releasing a carried filled bucket must keep both balls contained inside.");
            ExpectScore(mgr, props, 100, "carried and released summit set (overhanging the front edge)");

            // III-2 *4: a tipped bucket scores nothing
            bucketObj.transform.rotation = Quaternion.Euler(90f, 0f, 0f);
            ExpectScore(mgr, props, 0, "tipped bucket");
            bucketObj.transform.rotation = Quaternion.identity;
            ball1.transform.position = bucketObj.transform.TransformPoint(slot0);
            ball2.transform.position = bucketObj.transform.TransformPoint(slot1);
            ExpectScore(mgr, props, 100, "restored summit set");

            // Own color on own side of the hut: 1 * 2 = 2
            var hut = AddBucket(props, created, "Verify_Bucket_Hut", TagTeam.Tag1, FieldSide.Left, -1.20f, -0.20f, 0.60f);
            PlacedBy(hut, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 102, "own-color hut bucket");

            // Round trip: red handed to the tagmate and back is not exchanged (III-2 c)
            PlacedBy(hut, TagTeam.Tag1, FieldSide.Right);
            PlacedBy(hut, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 102, "red bucket back on the red side after a round trip (x1)");

            // III-2 *7: an object on the tagmate's side of the robot that placed it scores nothing, whatever its color
            PlacedBy(hut, TagTeam.Tag1, FieldSide.Right);
            ExpectScore(mgr, props, 100, "red bucket last placed by the tagmate on the red side");
            PlacedBy(hut, TagTeam.Tag1, FieldSide.Left);
            var intruder = AddBucket(props, created, "Verify_Bucket_OwnColorOnTagmateSide", TagTeam.Tag1, FieldSide.Left, 1.30f, -0.20f, 0.60f);
            PlacedBy(intruder, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 102, "own color placed on the tagmate's side (III-2 *7)");
            var blueOnRed = AddBucket(props, created, "Verify_Bucket_BlueOnTagmateSide", TagTeam.Tag1, FieldSide.Right, 1.30f, 0.20f, 0.60f);
            PlacedBy(blueOnRed, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 102, "tagmate color placed on the tagmate's side by this robot (III-2 *7)");

            // Tagmate-colored bucket on the own side of the trailhead floor: 1 * 1 * 5 = 5
            var trail = AddBucket(props, created, "Verify_Bucket_Trailhead", TagTeam.Tag1, FieldSide.Right, -2.20f, -0.20f, 0.0f);
            PlacedBy(trail, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 107, "tagmate-colored bucket on the trailhead");
            Check(mgr.Tag1Score.trailheadObjectCount == 1, $"Expected 1 trailhead object, got {mgr.Tag1Score.trailheadObjectCount}");

            // Floor in front of the hut is the team area, not the trailhead
            var notTrail = AddBucket(props, created, "Verify_Bucket_TeamAreaFloor", TagTeam.Tag1, FieldSide.Left, -1.30f, -0.72f, 0.0f);
            PlacedBy(notTrail, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 107, "bucket on the team-area floor in front of the hut");

            // II-6 (ver2): no front-back boundary on Mt. Fuji; Tag1 scores on Tag2's half of its side too
            var enemyHalf = AddBucket(props, created, "Verify_Bucket_Tag2HalfSummit", TagTeam.Tag1, FieldSide.Left, -0.335f, 0.145f, 1.52f);
            PlacedBy(enemyHalf, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 111, "Tag1 bucket on Tag2's half of the own side of the summit");
            Check(mgr.Tag2Score.totalScore == 0, $"Tag2 must not score Tag1's bucket, got {mgr.Tag2Score.totalScore}");
            var enemyHalfTrail = AddBucket(props, created, "Verify_Bucket_Tag2HalfTrailhead", TagTeam.Tag1, FieldSide.Left, -2.20f, 0.20f, 0.0f);
            PlacedBy(enemyHalfTrail, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 112, "Tag1 bucket on Tag2's half of the trailhead");

            // III-2 *4: the lower desk top is not a scoring surface; *6: a bucket over the center line does not count
            var lowerDesk = AddBucket(props, created, "Verify_Bucket_LowerDesk", TagTeam.Tag1, FieldSide.Left, -0.335f, -0.20f, 0.76f);
            PlacedBy(lowerDesk, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 112, "bucket on the lower summit desk top");
            var seam = AddBucket(props, created, "Verify_Bucket_CenterLine", TagTeam.Tag1, FieldSide.Left, -0.10f, 0.20f, 1.52f);
            PlacedBy(seam, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 112, "bucket sticking out over the summit's center line");
            var hovering = AddBucket(props, created, "Verify_Bucket_Hovering", TagTeam.Tag1, FieldSide.Left, -1.48f, 0.20f, 0.70f);
            PlacedBy(hovering, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 112, "bucket 10 cm above the hut top");

            foreach (var p in props) p.gameObject.SetActive(false);
        }

        // 5. Object rules: stacks (III-2 *5), balls above the rim (III-2 a), enemy objects (III-1-5), handovers
        //    (III-1-6) and robots touching objects (III-2 *2, *3)
        private static void VerifyObjectRules(Kourobo2027MatchManager mgr, List<GameObject> created)
        {
            var props = new List<KouroboPropState>();
            Vector3 slot0 = RobotMechanismController.GetBucketSlotLocalOffset(0);
            Vector3 slot1 = RobotMechanismController.GetBucketSlotLocalOffset(1);

            // Own-color hut set (1 + 2*2) * 2 = 10, then a third ball stacked above the rim: +4
            var lower = AddBucket(props, created, "Verify_Stack_Lower", TagTeam.Tag1, FieldSide.Left, -1.20f, -0.20f, 0.60f);
            var b0 = AddBall(props, created, "Verify_Stack_Ball0", TagTeam.Tag1, FieldSide.Left, lower.transform.TransformPoint(slot0));
            var b1 = AddBall(props, created, "Verify_Stack_Ball1", TagTeam.Tag1, FieldSide.Left, lower.transform.TransformPoint(slot1));
            foreach (var p in new[] { lower, b0, b1 }) PlacedBy(p, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 10, "own-color hut set");
            var top = AddBall(props, created, "Verify_Stack_Ball2", TagTeam.Tag1, FieldSide.Left,
                b1.transform.position + Vector3.up * 0.20f);
            PlacedBy(top, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 14, "a third ball stacked above the rim");

            props.Remove(top);
            top.gameObject.SetActive(false);

            // III-2 *5: of two nested buckets only the bottom one counts, without the balls in the upper bucket
            var nestLow = AddBucket(props, created, "Verify_Stack_Lower2", TagTeam.Tag1, FieldSide.Left, -1.48f, 0.20f, 0.60f);
            PlacedBy(nestLow, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 12, "an empty hut bucket");
            var nestUp = AddBucket(props, created, "Verify_Stack_Upper", TagTeam.Tag1, FieldSide.Left, -1.48f, 0.20f, 0.64f);
            var u0 = AddBall(props, created, "Verify_Stack_UpperBall0", TagTeam.Tag1, FieldSide.Left, nestUp.transform.TransformPoint(slot0));
            var u1 = AddBall(props, created, "Verify_Stack_UpperBall1", TagTeam.Tag1, FieldSide.Left, nestUp.transform.TransformPoint(slot1));
            foreach (var p in new[] { nestUp, u0, u1 }) PlacedBy(p, TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, props, 12, "a filled bucket nested in the empty one");
            foreach (var p in new[] { nestLow, nestUp, u0, u1 })
            {
                props.Remove(p);
                p.gameObject.SetActive(false);
            }
            ExpectScore(mgr, props, 10, "the hut set alone again");

            // III-1-5: a Tag1 ball in a Tag2 bucket, and a Tag1 bucket in a Tag2 bucket, are taken away
            var enemyBucket = AddBucket(props, created, "Verify_EnemyBucket", TagTeam.Tag2, FieldSide.Left, -0.335f, 0.145f, 1.52f);
            PlacedBy(enemyBucket, TagTeam.Tag2, FieldSide.Left);
            var intruderBall = AddBall(props, created, "Verify_BallInEnemyBucket", TagTeam.Tag1, FieldSide.Left,
                enemyBucket.transform.TransformPoint(slot0));
            PlacedBy(intruderBall, TagTeam.Tag1, FieldSide.Left);
            var enemyBucket2 = AddBucket(props, created, "Verify_EnemyBucket2", TagTeam.Tag2, FieldSide.Left, -0.45f, -0.25f, 1.52f);
            PlacedBy(enemyBucket2, TagTeam.Tag2, FieldSide.Left);
            var onEnemy = AddBucket(props, created, "Verify_BucketInEnemyBucket", TagTeam.Tag1, FieldSide.Left, -0.45f, -0.25f, 1.56f);
            PlacedBy(onEnemy, TagTeam.Tag1, FieldSide.Left);
            mgr.UseParticipants(null, props);
            mgr.UpdatePropRules();
            Check(intruderBall.IsRemovedFromPlay, "A Tag1 ball put into a Tag2 bucket must be taken away (III-1-5).");
            Check(onEnemy.IsRemovedFromPlay, "A Tag1 bucket put into a Tag2 bucket must be taken away (III-1-5).");
            Check(!enemyBucket.IsUnusable && !enemyBucket2.IsUnusable && !lower.IsUnusable && !b0.IsUnusable,
                "Objects nobody put anything on stay usable.");
            ExpectScore(mgr, props, 10, "after the referees removed the objects put on enemy objects");
            Check(mgr.Tag2Score.totalScore == 8, $"The two Tag2 summit buckets must still score 8 for Tag2, got {mgr.Tag2Score.totalScore}.");

            // III-2 *2 / *3: touched by an own-tag robot -> not placed; touched by an enemy robot -> still scores
            GameObject enemyRobot = new GameObject("Verify_EnemyToucher");
            created.Add(enemyRobot);
            var enemyId = enemyRobot.AddComponent<KouroboRobotIdentity>();
            enemyId.tagTeam = TagTeam.Tag2;
            enemyId.fieldSide = FieldSide.Left;
            var enemyCol = enemyRobot.AddComponent<BoxCollider>();
            GameObject ownRobot = new GameObject("Verify_OwnToucher");
            created.Add(ownRobot);
            var ownId = ownRobot.AddComponent<KouroboRobotIdentity>();
            ownId.tagTeam = TagTeam.Tag1;
            ownId.fieldSide = FieldSide.Left;
            var ownCol = ownRobot.AddComponent<BoxCollider>();
            MethodInfo touch = typeof(KouroboPropState).GetMethod("TrackRobotCollision", BindingFlags.Instance | BindingFlags.NonPublic);
            Check(touch != null, "KouroboPropState.TrackRobotCollision must exist.");
            touch.Invoke(lower, new object[] { enemyCol, true });
            ExpectScore(mgr, props, 10, "hut set touched by an enemy robot");
            touch.Invoke(lower, new object[] { ownCol, true });
            ExpectScore(mgr, props, 0, "hut set touched by an own-tag robot");
            touch.Invoke(lower, new object[] { ownCol, false });
            touch.Invoke(lower, new object[] { enemyCol, false });
            ExpectScore(mgr, props, 10, "hut set after the robots moved away");

            // III-1-6: a handover from the tagmate on Mt. Fuji makes the object worthless
            var handed = AddBucket(props, created, "Verify_HandedOnTrailhead", TagTeam.Tag1, FieldSide.Right, -2.20f, -0.20f, 0.0f);
            PlacedBy(handed, TagTeam.Tag1, FieldSide.Right);
            handed.SetHeld(true, ownRobot, TagTeam.Tag1, FieldSide.Left);
            handed.SetHeld(false, null, TagTeam.Tag1, FieldSide.Left);
            mgr.UseParticipants(null, props);
            mgr.UpdatePropRules();
            Check(handed.IllegalHandover, "Taking an object from the tagmate on the trailhead is a handover on Mt. Fuji.");
            ExpectScore(mgr, props, 10, "object handed over on Mt. Fuji");
            var legal = AddBucket(props, created, "Verify_HandedInExchange", TagTeam.Tag1, FieldSide.Right, -0.20f, -2.80f, 0.0f);
            PlacedBy(legal, TagTeam.Tag1, FieldSide.Right);
            legal.SetHeld(true, ownRobot, TagTeam.Tag1, FieldSide.Left);
            mgr.UseParticipants(null, props);
            mgr.UpdatePropRules();
            legal.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-2.20f, 0.20f, 0.0f);
            legal.SetHeld(false, null, TagTeam.Tag1, FieldSide.Left);
            Check(!legal.IllegalHandover, "A handover in the exchange zone is legal.");
            ExpectScore(mgr, props, 15, "object handed over in the exchange zone and placed on the trailhead (x5)");

            mgr.UseParticipants(null, null);
            foreach (var p in props) p.gameObject.SetActive(false);
        }

        // 6. V goal (III-4): 6 exchanged 2-ball sets on all tiers of both sides win whatever the score
        private static void VerifyVGoal(List<GameObject> created)
        {
            var mgr = CreateManager("Verify_VGoalManager", created);
            var props = new List<KouroboPropState>();
            Vector3 slot0 = RobotMechanismController.GetBucketSlotLocalOffset(0);
            Vector3 slot1 = RobotMechanismController.GetBucketSlotLocalOffset(1);

            KouroboPropState AddSet(TagTeam tag, FieldSide placer, FieldSide color, float x, float y, float z)
            {
                var bucket = AddBucket(props, created, "Verify_VGoalBucket", tag, color, x, y, z);
                var ba = AddBall(props, created, "Verify_VGoalBall", tag, color, bucket.transform.TransformPoint(slot0));
                var bb = AddBall(props, created, "Verify_VGoalBall", tag, color, bucket.transform.TransformPoint(slot1));
                foreach (var p in new[] { bucket, ba, bb }) PlacedBy(p, tag, placer);
                return bb;
            }

            // Tag2: 4 exchanged sets on the summit (2 per side) = 400 pt, no V goal
            AddSet(TagTeam.Tag2, FieldSide.Left, FieldSide.Right, -0.335f, 0.145f, 1.52f);
            AddSet(TagTeam.Tag2, FieldSide.Left, FieldSide.Right, -0.335f, -0.145f, 1.52f);
            AddSet(TagTeam.Tag2, FieldSide.Right, FieldSide.Left, 0.335f, 0.145f, 1.52f);
            AddSet(TagTeam.Tag2, FieldSide.Right, FieldSide.Left, 0.335f, -0.145f, 1.52f);
            // Tag1: one exchanged set on each tier of both sides = 350 pt
            KouroboPropState lastBall = null;
            foreach (FieldSide side in new[] { FieldSide.Left, FieldSide.Right })
            {
                float sx = side == FieldSide.Left ? -1f : 1f;
                FieldSide color = side == FieldSide.Left ? FieldSide.Right : FieldSide.Left;
                AddSet(TagTeam.Tag1, side, color, sx * 0.505f, -0.38f, 1.52f);
                AddSet(TagTeam.Tag1, side, color, sx * 1.18f, -0.22f, 0.60f);
                if (side == FieldSide.Right)
                {
                    mgr.UseParticipants(null, props);
                    Physics.SyncTransforms();
                    mgr.EvaluateScores();
                    Check(mgr.VGoalTag == 0 && mgr.Tag1Score.vGoalSetCount == 5,
                        $"5 of 6 sets is not a V goal (count {mgr.Tag1Score.vGoalSetCount}, V goal tag {mgr.VGoalTag}).");
                }
                lastBall = AddSet(TagTeam.Tag1, side, color, sx * 2.02f, -0.21f, 0.0f);
            }
            mgr.UseParticipants(null, props);
            Physics.SyncTransforms();
            mgr.EvaluateScores();
            Check(mgr.Tag1Score.totalScore == 350 && mgr.Tag2Score.totalScore == 400,
                $"Expected Tag1 350 / Tag2 400, got {mgr.Tag1Score.totalScore} / {mgr.Tag2Score.totalScore}.");
            Check(mgr.Tag1Score.vGoalSetCount == 6 && mgr.VGoalTag == 1, $"Tag1 must reach the V goal (count {mgr.Tag1Score.vGoalSetCount}).");
            Check(mgr.GetWinningTag() == 1, "The V goal wins against a higher score.");

            // The win stands once reached, even if a set falls apart later
            lastBall.transform.position = ROSCoordinateConverter.ROSToUnityPosition(2.50f, -1.50f, 0.10f);
            Physics.SyncTransforms();
            mgr.EvaluateScores();
            Check(mgr.Tag1Score.vGoalSetCount == 5 && mgr.Tag1Score.totalScore == 340 && mgr.GetWinningTag() == 1,
                "A V goal, once reached, decides the match.");

            mgr.UseParticipants(null, null);
            foreach (var p in props) p.gameObject.SetActive(false);
        }

        // 7. AI placement slots: on the own side of each tier, no overlaps with any team's slots
        private static void VerifyAiPlacementSlots(Kourobo2027MatchManager mgr, Kourobo2027RuleConfig cfg, List<GameObject> created)
        {
            foreach (MountainTier tier in new[] { MountainTier.Summit, MountainTier.Hut, MountainTier.Trailhead })
            {
                var all = new List<Vector2>();
                foreach (TagTeam tag in new[] { TagTeam.Tag1, TagTeam.Tag2 })
                {
                    foreach (FieldSide side in new[] { FieldSide.Left, FieldSide.Right })
                    {
                        for (int i = 0; i < KouroboMatchRobotAI.GetPlacementSlotCount(tier); i++)
                        {
                            Vector2 p = KouroboMatchRobotAI.GetPlacementRos(tag, side, tier, i, out float z);
                            string what = $"{tier} slot {i} of {Kourobo2027RuleConfig.TeamKey(tag, side)}";
                            // III-2 *6: no bucket over the center line; the AI also keeps to its own tag's half
                            Check(Mathf.Abs(p.x) >= BucketRadius + 0.02f && Mathf.Abs(p.y) >= BucketRadius + 0.005f,
                                $"{what} at {p} must not cross x=0 or y=0.");

                            var b = CreateTestBucket("Verify_Slot", tag, side, ROSCoordinateConverter.ROSToUnityPosition(p.x, p.y, z));
                            created.Add(b);
                            Physics.SyncTransforms();
                            Check(mgr.TryClassifyBucketPlacement(b.GetComponent<KouroboPropState>(),
                                    out FieldSide placedSide, out MountainTier placedTier) &&
                                  placedTier == tier && placedSide == side,
                                $"{what} at {p} must count as {tier} on its own side.");
                            UnityEngine.Object.DestroyImmediate(b);

                            if (tier == MountainTier.Summit)
                            {
                                // Center at least 4 cm inside the desk edges so the bucket does not tip off
                                Check(Mathf.Abs(p.x) <= cfg.SummitBounds.max_x - 0.04f && Mathf.Abs(p.y) <= cfg.SummitBounds.max_y - 0.04f,
                                    $"{what} at {p} must keep its center on the desk.");
                            }
                            else
                            {
                                RosBounds2D area = tier == MountainTier.Hut
                                    ? new RosBounds2D { min_x = 0.648f, max_x = cfg.HutBounds.max_x, min_y = 0f, max_y = cfg.HutBounds.max_y }
                                    : AbsBounds(cfg.GetTrailheadZone(tag, side));
                                Check(area.Contains(Mathf.Abs(p.x) - BucketRadius, Mathf.Abs(p.y) - BucketRadius) &&
                                      area.Contains(Mathf.Abs(p.x) + BucketRadius, Mathf.Abs(p.y) + BucketRadius),
                                    $"{what} at {p} must lie fully on the {tier}.");
                            }
                            all.Add(p);
                        }
                    }
                }
                for (int i = 0; i < all.Count; i++)
                {
                    for (int j = i + 1; j < all.Count; j++)
                    {
                        float d = Vector2.Distance(all[i], all[j]);
                        Check(d >= 2f * BucketRadius + 0.007f, $"{tier} slots {all[i]} and {all[j]} are too close ({d:F3}m).");
                    }
                }
            }
        }

        // 8. III-5-2: a retry returns everything the robot held to its own storage, tagmate colors and balls in the bucket too
        private static void VerifyRetryReturns(Kourobo2027MatchManager mgr, Kourobo2027RuleConfig cfg, List<GameObject> created)
        {
            GameObject robotObj = new GameObject("Verify_RetryRobot");
            created.Add(robotObj);
            var id = robotObj.AddComponent<KouroboRobotIdentity>();
            id.tagTeam = TagTeam.Tag1;
            id.fieldSide = FieldSide.Left;
            robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.60f, -2.60f, 0.02f);
            var mech = robotObj.AddComponent<RobotMechanismController>();
            mech.EnableManualInput = false;
            mech.EnableRosControl = false;
            RosBounds2D storage = cfg.GetStorageZone(TagTeam.Tag1, FieldSide.Left);
            var props = new List<KouroboPropState>();

            bool InStorage(KouroboPropState p, float radius)
            {
                Vector3 r = ROSCoordinateConverter.UnityToROSPosition(p.transform.position);
                return storage.Contains(r.x - radius, r.y - radius) && storage.Contains(r.x + radius, r.y + radius);
            }

            // Partner-colored (blue) bucket with two balls -> the own (red) storage, balls still inside
            Vector3 blueStorage = ROSCoordinateConverter.ROSToUnityPosition(3.075f, -1.80f, 0.002f);
            var bucket = AddBucket(props, created, "Verify_RetryBucket", TagTeam.Tag1, FieldSide.Right, 3.075f, -1.80f, 0.002f);
            AddBall(props, created, "Verify_RetryBall1", TagTeam.Tag1, FieldSide.Right, bucket.transform.TransformPoint(RobotMechanismController.GetBucketSlotLocalOffset(0)));
            AddBall(props, created, "Verify_RetryBall2", TagTeam.Tag1, FieldSide.Right, bucket.transform.TransformPoint(RobotMechanismController.GetBucketSlotLocalOffset(1)));
            mgr.UseParticipants(new[] { id }, props);
            Check(mech.GrabBucket(bucket) && mech.CarriedBallsInBucketCount == 2, "Retry test robot must carry the filled bucket.");
            mgr.RequestVoluntaryRetry(id);
            Physics.SyncTransforms();
            Check(InStorage(bucket, BucketRadius), $"A retry must put a tagmate-colored bucket in the own storage, got {ROSCoordinateConverter.UnityToROSPosition(bucket.transform.position)}.");
            Check(bucket.FindContainedBalls(ignoreHeldByOther: false).Count == 2,
                "Balls that rode in the bucket must stay inside it after the retry.");
            Check(Vector3.Distance(bucket.InitialUnityPos, blueStorage) < 1e-4f, "Retry must keep the bucket's storage position for the next match.");
            Vector3 spawnUnity = ROSCoordinateConverter.ROSToUnityPosition(cfg.GetSpawnRos(TagTeam.Tag1, FieldSide.Left).x,
                cfg.GetSpawnRos(TagTeam.Tag1, FieldSide.Left).y, 0.02f);
            Check(Vector3.Distance(robotObj.transform.position, spawnUnity) < 1e-3f, "Retry must move the robot to its start zone.");

            // Own-colored bucket plus a loose ball -> the own storage, apart from the props already there
            var own = AddBucket(props, created, "Verify_RetryOwnBucket", TagTeam.Tag1, FieldSide.Left, -1.50f, -1.50f, 0.002f);
            var loose = AddBall(props, created, "Verify_RetryLooseBall", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-1.50f, -2.00f, 0.10f));
            mgr.UseParticipants(new[] { id }, props);
            Check(mech.GrabBucket(own) && mech.GrabBall(loose), "Retry test robot must grab its own bucket and a ball.");
            mgr.RequestVoluntaryRetry(id);
            Physics.SyncTransforms();
            Check(InStorage(own, BucketRadius) && InStorage(loose, 0.10f), "Retry with own props must return them to the own storage.");
            for (int i = 0; i < props.Count; i++)
            {
                for (int j = i + 1; j < props.Count; j++)
                {
                    if (props[i].kind == PropKind.Ball && props[j].kind == PropKind.Bucket && props[j].ContainsBallCenter(props[i].transform.position)) continue;
                    if (props[j].kind == PropKind.Ball && props[i].kind == PropKind.Bucket && props[i].ContainsBallCenter(props[j].transform.position)) continue;
                    if (props[i].kind == PropKind.Ball && props[j].kind == PropKind.Ball && IsInAnyBucket(props, props[i]) && IsInAnyBucket(props, props[j])) continue;
                    Vector3 a = ROSCoordinateConverter.UnityToROSPosition(props[i].transform.position);
                    Vector3 c = ROSCoordinateConverter.UnityToROSPosition(props[j].transform.position);
                    float ra = props[i].kind == PropKind.Bucket ? BucketRadius : 0.10f;
                    float rc = props[j].kind == PropKind.Bucket ? BucketRadius : 0.10f;
                    Check(Vector2.Distance(new Vector2(a.x, a.y), new Vector2(c.x, c.y)) >= ra + rc,
                        $"Returned props {props[i].name} and {props[j].name} must not overlap.");
                }
            }

            // An unusable prop the robot held is taken away instead
            var bad = AddBall(props, created, "Verify_RetryBadBall", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-1.50f, -2.00f, 0.10f));
            mgr.UseParticipants(new[] { id }, props);
            Check(mech.GrabBall(bad), "Retry test robot must grab the ball.");
            bad.MarkOutOfField();
            mgr.RequestVoluntaryRetry(id);
            Check(bad.IsRemovedFromPlay, "A retry must take an unusable held prop off the field.");

            mgr.UseParticipants(null, null);
            foreach (var p in props) p.gameObject.SetActive(false);
        }

        private static bool IsInAnyBucket(List<KouroboPropState> props, KouroboPropState ball)
        {
            foreach (var p in props)
            {
                if (p.kind == PropKind.Bucket && p.ContainsBallCenter(ball.transform.position)) return true;
            }
            return false;
        }

        // 9. Randomized storage (III-1-2 b): 3 buckets + 6 balls inside the 350x2400 storage without overlap
        private static void VerifyRandomizedStorage(Kourobo2027MatchManager mgr, Kourobo2027RuleConfig cfg, List<GameObject> created)
        {
            var rndProps = new List<KouroboPropState>();
            for (int i = 0; i < 3; i++)
            {
                var b = CreateTestBucket($"Verify_RndBkt_{i}", TagTeam.Tag1, FieldSide.Left,
                    ROSCoordinateConverter.ROSToUnityPosition(-3.0f, -2.0f + 0.35f * i, 0.002f));
                created.Add(b);
                rndProps.Add(b.GetComponent<KouroboPropState>());
            }
            for (int i = 0; i < 6; i++)
            {
                var bl = CreateTestBall($"Verify_RndBall_{i}", TagTeam.Tag1, FieldSide.Left,
                    ROSCoordinateConverter.ROSToUnityPosition(-3.0f, -1.0f + 0.16f * i, 0.10f));
                created.Add(bl);
                rndProps.Add(bl.GetComponent<KouroboPropState>());
            }
            mgr.ResetPropsList(rndProps, randomizeInStorage: true);
            RosBounds2D stBounds = cfg.GetStorageZone(TagTeam.Tag1, FieldSide.Left);
            for (int i = 0; i < rndProps.Count; i++)
            {
                Vector3 pi = ROSCoordinateConverter.UnityToROSPosition(rndProps[i].transform.position);
                float ri = rndProps[i].kind == PropKind.Bucket ? 0.136f : 0.10f;
                Check(stBounds.Contains(pi.x - ri, pi.y - ri) && stBounds.Contains(pi.x + ri, pi.y + ri),
                    $"Randomized prop {rndProps[i].name} must lie fully inside the storage zone.");
                for (int j = i + 1; j < rndProps.Count; j++)
                {
                    Vector3 pj = ROSCoordinateConverter.UnityToROSPosition(rndProps[j].transform.position);
                    float rj = rndProps[j].kind == PropKind.Bucket ? 0.136f : 0.10f;
                    float dist = Vector2.Distance(new Vector2(pi.x, pi.y), new Vector2(pj.x, pj.y));
                    Check(dist >= ri + rj + 0.01f,
                        $"Randomized storage props {rndProps[i].name} and {rndProps[j].name} overlapped (dist={dist:F3}m).");
                }
            }

            var initialPositions = new List<Vector3>(rndProps.Count);
            foreach (var p in rndProps) initialPositions.Add(p.InitialUnityPos);
            mgr.ResetPropsList(rndProps, randomizeInStorage: false);
            for (int i = 0; i < rndProps.Count; i++)
            {
                Check(Vector3.Distance(rndProps[i].transform.position, initialPositions[i]) < 1e-4f,
                    $"Resetting {rndProps[i].name} without randomization after randomization must restore its original pose.");
            }
        }

        private static void ExpectScore(Kourobo2027MatchManager mgr, List<KouroboPropState> props, int expected, string what)
        {
            Physics.SyncTransforms();
            mgr.UseParticipants(null, props);
            mgr.EvaluateScores();
            Check(mgr.Tag1Score.totalScore == expected, $"Expected {expected}pt for {what}, got {mgr.Tag1Score.totalScore}");
        }

        /// <summary>Simulates a robot of (tag, side) carrying the prop and putting it down where it is.</summary>
        private static void PlacedBy(KouroboPropState prop, TagTeam tag, FieldSide side)
        {
            prop.SetHeld(true, null, tag, side);
            prop.SetHeld(false, null, tag, side);
        }

        private static RosBounds2D AbsBounds(RosBounds2D b)
        {
            float ax0 = Mathf.Abs(b.min_x), ax1 = Mathf.Abs(b.max_x), ay0 = Mathf.Abs(b.min_y), ay1 = Mathf.Abs(b.max_y);
            return new RosBounds2D { min_x = Mathf.Min(ax0, ax1), max_x = Mathf.Max(ax0, ax1), min_y = Mathf.Min(ay0, ay1), max_y = Mathf.Max(ay0, ay1) };
        }

        private static KouroboPropState AddBucket(List<KouroboPropState> props, List<GameObject> created, string name,
            TagTeam tag, FieldSide side, float x, float y, float z)
        {
            var go = CreateTestBucket(name, tag, side, ROSCoordinateConverter.ROSToUnityPosition(x, y, z));
            created.Add(go);
            var p = go.GetComponent<KouroboPropState>();
            props.Add(p);
            return p;
        }

        private static KouroboPropState AddBall(List<KouroboPropState> props, List<GameObject> created, string name,
            TagTeam tag, FieldSide side, Vector3 posUnity)
        {
            var go = CreateTestBall(name, tag, side, posUnity);
            created.Add(go);
            var p = go.GetComponent<KouroboPropState>();
            props.Add(p);
            return p;
        }

        private static GameObject CreateTestBucket(string name, TagTeam tag, FieldSide side, Vector3 posUnity)
        {
            var go = new GameObject(name);
            go.transform.position = posUnity;
            var bc = go.AddComponent<BoxCollider>();
            bc.size = new Vector3(0.24f, 0.25f, 0.24f);
            bc.center = new Vector3(0f, 0.125f, 0f);
            var prop = go.AddComponent<KouroboPropState>();
            prop.ConfigureOrigin(PropKind.Bucket, tag, side, posUnity, Quaternion.identity);
            return go;
        }

        private static GameObject CreateTestBall(string name, TagTeam tag, FieldSide side, Vector3 posUnity)
        {
            var go = new GameObject(name);
            go.transform.position = posUnity;
            var sc = go.AddComponent<SphereCollider>();
            sc.radius = 0.10f;
            var prop = go.AddComponent<KouroboPropState>();
            prop.ConfigureOrigin(PropKind.Ball, tag, side, posUnity, Quaternion.identity);
            return go;
        }
    }
}
#endif
