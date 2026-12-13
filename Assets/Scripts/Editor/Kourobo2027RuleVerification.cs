#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.Editor
{
    /// <summary>
    /// EditMode automated verification for Kourobo 2027 rules, scoring, and 3D foul detection,
    /// against the official field drawing ver1 (2026-11-16) and rulebook ver1 (2026-11-18).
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

                GameObject mgrObj = new GameObject("Verify_MatchManager");
                createdObjects.Add(mgrObj);
                var mgr = mgrObj.AddComponent<Kourobo2027MatchManager>();
                mgr.CapMode = ScoringCapMode.UnlimitedPerTier_Max600;

                VerifyFouls(mgr, createdObjects);
                VerifyPropTerritory(cfg, createdObjects);
                VerifyScoring(mgr, createdObjects);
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

        // 1. Zones of config/kourobo2027_map.json match the official drawing
        private static void VerifyOfficialLayout(Kourobo2027RuleConfig cfg)
        {
            CheckBounds(cfg.SummitBounds, -0.648f, 0.648f, -0.425f, 0.425f, "Summit (4 desks 648x425)");
            Check(Mathf.Abs(cfg.SummitHeightM - 1.52f) < 0.01f, "Summit height must be 1.52m.");
            CheckBounds(cfg.HutBounds, -1.648f, 1.648f, -0.425f, 0.425f, "Hut (1000 wide each side)");
            Check(Mathf.Abs(cfg.HutHeightM - 0.60f) < 0.01f, "Hut height must be 0.60m.");
            CheckBounds(cfg.MountainSharedBounds, -2.86f, 2.86f, -0.425f, 0.425f, "Mt. Fuji shared area");
            CheckBounds(cfg.NoEntryTag1, -0.558f, 0.558f, -0.835f, -0.425f, "No-entry Tag1 (1116x410)");
            CheckBounds(cfg.NoEntryTag2, -0.558f, 0.558f, 0.425f, 0.835f, "No-entry Tag2 (1116x410)");
            CheckBounds(cfg.NoEntryFrameTag1, -0.648f, 0.648f, -0.925f, -0.425f, "No-entry frame Tag1");
            CheckBounds(cfg.ExchangeTag1, -0.45f, 0.45f, -3.30f, -2.10f, "Exchange Tag1 (900x1200)");
            CheckBounds(cfg.ExchangeTag2, -0.45f, 0.45f, 2.10f, 3.30f, "Exchange Tag2 (900x1200)");
            CheckBounds(cfg.GetTrailheadZone(TagTeam.Tag1, FieldSide.Left), -2.86f, -1.648f, -0.425f, 0f, "Trailhead Tag1 Left");
            CheckBounds(cfg.GetTrailheadZone(TagTeam.Tag2, FieldSide.Right), 1.648f, 2.86f, 0f, 0.425f, "Trailhead Tag2 Right");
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
            armCol.size = new Vector3(0.16f, 0.04f, 0.40f); // ROS: 0.40 along x, 0.16 along y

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

            Pose(-0.40f, -1.35f, -0.40f, -0.65f, 1.55f);
            ExpectNoFoul("Elevated arm over the no-entry zone");
            Pose(-0.40f, -0.70f, -0.40f, -0.70f, 0.60f);
            ExpectFoul("Chassis on the no-entry floor", "No-entry");
            Pose(-0.40f, -1.18f, -0.40f, -1.18f, 0.60f);
            ExpectNoFoul("Chassis over the timber frame but outside the 1116x410 zone");

            Pose(0.35f, -1.60f, 0.35f, -1.60f, 0.60f);
            ExpectFoul("Crossing the tagmate boundary outside the exchange zone", "tagmate");
            Pose(0.10f, -2.80f, 0.10f, -2.80f, 0.60f);
            ExpectNoFoul("Crossing x=0 with the whole robot inside the exchange zone");
            Pose(0.25f, -2.80f, 0.25f, -2.80f, 0.60f);
            ExpectFoul("Chassis sticking out of the 900mm wide exchange zone", "tagmate");
            Pose(0.10f, -2.20f, 0.10f, -2.20f, 0.60f);
            ExpectFoul("Chassis across x=0 sticking out of the exchange zone toward the field", "tagmate");

            Pose(-1.50f, 0.80f, -1.50f, 0.80f, 0.60f);
            ExpectFoul("Entering Tag2 territory", "enemy");
            Pose(-2.25f, 0.05f, -2.25f, 0.05f, 0.60f);
            ExpectNoFoul("Chassis across y=0 on the shared trailhead");
            Pose(-2.25f, 0.20f, -2.25f, 0.20f, 0.60f);
            ExpectFoul("Chassis past the trailhead into Tag2 territory", "enemy");
            Pose(-2.95f, -0.20f, -2.95f, -0.20f, 0.60f);
            ExpectFoul("Chassis across y=0 at the storage, outside Mt. Fuji", "enemy");

            Pose(-0.44f, -1.44f, -0.30f, 0.20f, 1.65f);
            ExpectNoFoul("Arm over the summit across y=0 (shared airspace)");
            Pose(-0.44f, -1.44f, -0.30f, 0.45f, 1.65f);
            ExpectFoul("Arm past the summit into Tag2 airspace", "enemy");
            Pose(-0.44f, -1.44f, 0.0f, -0.30f, 1.65f);
            ExpectNoFoul("Arm over the summit across x=0 (Mt. Fuji airspace)");
            Pose(-0.44f, -1.44f, 0.0f, -0.65f, 1.55f);
            ExpectFoul("Arm over the no-entry zone across x=0", "tagmate");
            Pose(-3.20f, -1.00f, -3.20f, -1.00f, 0.60f);
            ExpectFoul("Chassis outside the fence", "Out of field");

            // Tag2 mirror: shared trailhead toward Tag1 is allowed, beyond it is not
            id.tagTeam = TagTeam.Tag2;
            id.fieldSide = FieldSide.Right;
            Pose(2.25f, -0.05f, 2.25f, -0.05f, 0.60f);
            ExpectNoFoul("Tag2 chassis across y=0 on the shared trailhead");
            Pose(2.25f, -0.20f, 2.25f, -0.20f, 0.60f);
            ExpectFoul("Tag2 chassis past the trailhead into Tag1 territory", "enemy");
            Pose(-0.10f, 2.80f, -0.10f, 2.80f, 0.60f);
            ExpectNoFoul("Tag2 right robot across x=0 inside its exchange zone");
        }

        // 3. Props entering the enemy territory become unusable, except on shared Mt. Fuji (II-1, III-1-4)
        private static void VerifyPropTerritory(Kourobo2027RuleConfig cfg, List<GameObject> created)
        {
            var ball = CreateTestBall("Verify_TerritoryBall", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-2.20f, 0.30f, 0.10f));
            created.Add(ball);
            var prop = ball.GetComponent<KouroboPropState>();
            prop.UpdateZoneTracking(cfg);
            Check(!prop.EnteredEnemyTerritoryInvalid, "A Tag1 ball on the trailhead past y=0 must stay usable.");
            ball.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-2.20f, 0.50f, 0.10f);
            prop.UpdateZoneTracking(cfg);
            Check(prop.EnteredEnemyTerritoryInvalid, "A Tag1 ball past Mt. Fuji in Tag2 territory must become unusable.");
            ball.SetActive(false);
        }

        // 4. Scoring: tier multipliers, exchange judged by color (III-2 c) and III-6-2 a
        private static void VerifyScoring(Kourobo2027MatchManager mgr, List<GameObject> created)
        {
            Vector3 slot0 = RobotMechanismController.GetBucketSlotLocalOffset(0);
            Vector3 slot1 = RobotMechanismController.GetBucketSlotLocalOffset(1);
            Check(Vector3.Distance(slot0, slot1) >= 0.200f,
                $"Bucket ball slots 0 and 1 must not overlap (dist={Vector3.Distance(slot0, slot1):F4}m < 0.200m).");

            // Tagmate-colored (blue) bucket + 2 balls placed by Tag1-Left on its side of the summit: (1 + 2*2) * 4 * 5 = 100
            Vector3 summitSlot = ROSCoordinateConverter.ROSToUnityPosition(-0.335f, -0.145f, 1.525f);
            GameObject bucketObj = CreateTestBucket("Verify_Bucket_Summit", TagTeam.Tag1, FieldSide.Right, summitSlot);
            created.Add(bucketObj);
            var bucketProp = bucketObj.GetComponent<KouroboPropState>();
            GameObject ball1 = CreateTestBall("Verify_Ball1", TagTeam.Tag1, FieldSide.Right, bucketObj.transform.TransformPoint(slot0));
            GameObject ball2 = CreateTestBall("Verify_Ball2", TagTeam.Tag1, FieldSide.Right, bucketObj.transform.TransformPoint(slot1));
            created.Add(ball1);
            created.Add(ball2);
            PlacedBy(bucketProp, TagTeam.Tag1, FieldSide.Left);
            PlacedBy(ball1.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            PlacedBy(ball2.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            Check(bucketProp.ContainsBallCenter(ball1.transform.position), "Slot 0 ball must be contained in upright bucket.");
            Check(bucketProp.ContainsBallCenter(ball2.transform.position), "Slot 1 stacked ball must be contained in upright bucket.");

            ExpectScore(mgr, 100, "exchanged summit set");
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
            mech.ReleaseBucket(ROSCoordinateConverter.ROSToUnityPosition(-0.165f, -0.38f, 1.525f));
            Physics.SyncTransforms();
            Check(bucketProp.FindContainedBalls(ignoreHeldByOther: false).Count == 2,
                "Releasing a carried filled bucket must keep both balls contained inside.");
            ExpectScore(mgr, 100, "carried and released summit set (overhanging the front edge)");

            // III-2 *1: a tipped bucket scores nothing
            bucketObj.transform.rotation = Quaternion.Euler(90f, 0f, 0f);
            ExpectScore(mgr, 0, "tipped bucket");
            bucketObj.transform.rotation = Quaternion.identity;
            ball1.transform.position = bucketObj.transform.TransformPoint(slot0);
            ball2.transform.position = bucketObj.transform.TransformPoint(slot1);
            ExpectScore(mgr, 100, "restored summit set");

            // Own color on own side of the hut: 1 * 2 = 2
            var hutBucket = CreateTestBucket("Verify_Bucket_Hut", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-1.20f, -0.20f, 0.605f));
            created.Add(hutBucket);
            PlacedBy(hutBucket.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, 102, "own-color hut bucket");

            // Round trip: red back on the red side is not exchanged even if the tagmate carried it last
            PlacedBy(hutBucket.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Right);
            ExpectScore(mgr, 102, "red bucket returned to the red side by the tagmate (x1)");

            // III-6-2 a: own color carried to the tagmate's side of Mt. Fuji scores nothing
            var intruder = CreateTestBucket("Verify_Bucket_OwnColorOnTagmateSide", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(1.30f, -0.20f, 0.605f));
            created.Add(intruder);
            PlacedBy(intruder.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, 102, "own color placed on the tagmate's side (III-6-2 a)");

            // Tagmate-colored bucket on the own side of the trailhead floor: 1 * 1 * 5 = 5
            var trail = CreateTestBucket("Verify_Bucket_Trailhead", TagTeam.Tag1, FieldSide.Right,
                ROSCoordinateConverter.ROSToUnityPosition(-2.20f, -0.20f, 0.0f));
            created.Add(trail);
            PlacedBy(trail.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, 107, "tagmate-colored bucket on the trailhead");
            Check(mgr.Tag1Score.trailheadObjectCount == 1, $"Expected 1 trailhead object, got {mgr.Tag1Score.trailheadObjectCount}");

            // Floor in front of the hut is the team area, not the trailhead
            var notTrail = CreateTestBucket("Verify_Bucket_TeamAreaFloor", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-1.30f, -0.72f, 0.0f));
            created.Add(notTrail);
            PlacedBy(notTrail.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, 107, "bucket on the team-area floor in front of the hut");

            // II-6: a Tag1 bucket on Tag2's side of the summit counts for neither tag
            var enemySide = CreateTestBucket("Verify_Bucket_EnemySideSummit", TagTeam.Tag1, FieldSide.Left,
                ROSCoordinateConverter.ROSToUnityPosition(-0.335f, 0.145f, 1.525f));
            created.Add(enemySide);
            PlacedBy(enemySide.GetComponent<KouroboPropState>(), TagTeam.Tag1, FieldSide.Left);
            ExpectScore(mgr, 107, "Tag1 bucket on Tag2's side of the summit");
            Check(mgr.Tag2Score.totalScore == 0, $"Tag2 must not score Tag1's bucket, got {mgr.Tag2Score.totalScore}");

            foreach (var go in new[] { bucketObj, ball1, ball2, hutBucket, intruder, trail, notTrail, enemySide })
                go.SetActive(false);
        }

        // 5. AI placement slots: on the own side of each tier, no overlaps with any team's slots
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
                            Check(Mathf.Abs(p.x) >= BucketRadius + 0.02f && Mathf.Abs(p.y) >= BucketRadius + 0.005f,
                                $"{what} at {p} must not cross x=0 or y=0.");

                            var b = CreateTestBucket("Verify_Slot", tag, side, ROSCoordinateConverter.ROSToUnityPosition(p.x, p.y, z));
                            created.Add(b);
                            Physics.SyncTransforms();
                            Check(mgr.TryClassifyBucketPlacement(b.GetComponent<KouroboPropState>(), out TagTeam placedTag,
                                    out FieldSide placedSide, out MountainTier placedTier) &&
                                  placedTier == tier && placedTag == tag && placedSide == side,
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

        // 6. III-5-2: retry returns held props to the storage, or to the exchange zone when exchanged props are mixed in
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

            // Partner-colored (blue) bucket with two balls -> all of it goes to the exchange zone, balls still inside
            Vector3 storagePos = ROSCoordinateConverter.ROSToUnityPosition(3.075f, -1.80f, 0.002f);
            var bucket = CreateTestBucket("Verify_RetryBucket", TagTeam.Tag1, FieldSide.Right, storagePos);
            var b1 = CreateTestBall("Verify_RetryBall1", TagTeam.Tag1, FieldSide.Right, bucket.transform.TransformPoint(RobotMechanismController.GetBucketSlotLocalOffset(0)));
            var b2 = CreateTestBall("Verify_RetryBall2", TagTeam.Tag1, FieldSide.Right, bucket.transform.TransformPoint(RobotMechanismController.GetBucketSlotLocalOffset(1)));
            created.Add(bucket);
            created.Add(b1);
            created.Add(b2);
            mgr.RefreshSceneParticipants();
            var bucketProp = bucket.GetComponent<KouroboPropState>();
            Check(mech.GrabBucket(bucketProp) && mech.CarriedBallsInBucketCount == 2, "Retry test robot must carry the filled bucket.");
            mgr.RequestVoluntaryRetry(id);
            Physics.SyncTransforms();
            Vector3 bRos = ROSCoordinateConverter.UnityToROSPosition(bucket.transform.position);
            Check(cfg.ExchangeTag1.Contains(bRos.x - BucketRadius, bRos.y - BucketRadius) &&
                  cfg.ExchangeTag1.Contains(bRos.x + BucketRadius, bRos.y + BucketRadius),
                $"Retry with exchanged props must put the bucket inside the exchange zone, got {bRos}.");
            Check(bucketProp.FindContainedBalls(ignoreHeldByOther: false).Count == 2,
                "Balls that rode in the bucket must stay inside it after the retry.");
            Check(Vector3.Distance(bucketProp.InitialUnityPos, storagePos) < 1e-4f, "Retry must keep the bucket's storage position.");
            Vector3 spawnUnity = ROSCoordinateConverter.ROSToUnityPosition(cfg.GetSpawnRos(TagTeam.Tag1, FieldSide.Left).x,
                cfg.GetSpawnRos(TagTeam.Tag1, FieldSide.Left).y, 0.02f);
            Check(Vector3.Distance(robotObj.transform.position, spawnUnity) < 1e-3f, "Retry must move the robot to its start zone.");

            // Own-colored props only -> back to the own storage spot
            Vector3 ownStorage = ROSCoordinateConverter.ROSToUnityPosition(-3.075f, -2.10f, 0.002f);
            var own = CreateTestBucket("Verify_RetryOwnBucket", TagTeam.Tag1, FieldSide.Left, ownStorage);
            created.Add(own);
            mgr.RefreshSceneParticipants();
            Check(mech.GrabBucket(own.GetComponent<KouroboPropState>()), "Retry test robot must grab its own bucket.");
            mgr.RequestVoluntaryRetry(id);
            Check(Vector3.Distance(own.transform.position, ownStorage) < 1e-4f, "Retry with own props must return them to the storage.");

            foreach (var go in new[] { bucket, b1, b2, own }) go.SetActive(false);
        }

        // 7. Randomized storage (III-1-2 b): 3 buckets + 6 balls inside the 350x2400 storage without overlap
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
        }

        private static void ExpectScore(Kourobo2027MatchManager mgr, int expected, string what)
        {
            Physics.SyncTransforms();
            mgr.RefreshSceneParticipants();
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
