#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;

namespace RobotSim.Editor
{
    /// <summary>
    /// EditMode automated verification for Kourobo 2027 rules, scoring, and 3D foul detection.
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

        private static Report _report;

        private static void Check(bool condition, string message)
        {
            _report.assertions++;
            if (!condition) throw new InvalidOperationException(message);
        }

        [MenuItem("RobotSim/Verify Kourobo 2027 Rules")]
        public static string Run()
        {
            _report = new Report();
            var createdObjects = new List<GameObject>();

            try
            {
                // 1. Config & Exchange Zone Layout Check
                var cfg = Kourobo2027RuleConfig.LoadDefault();
                Check(cfg.ExchangeTag1.min_x < 0f && cfg.ExchangeTag1.max_x > 0f && cfg.ExchangeTag1.max_y < 0f,
                    "ExchangeTag1 must straddle x=0 on Tag1 (y<0) side.");
                Check(cfg.ExchangeTag2.min_x < 0f && cfg.ExchangeTag2.max_x > 0f && cfg.ExchangeTag2.min_y > 0f,
                    "ExchangeTag2 must straddle x=0 on Tag2 (y>0) side.");
                Check(Mathf.Abs(cfg.SummitHeightM - 1.52f) < 0.01f, "Summit height must be 1.52m.");
                Check(Mathf.Abs(cfg.HutHeightM - 0.60f) < 0.01f, "Hut height must be 0.60m.");

                // 2. Temporary isolated test objects (clean up in finally)
                GameObject mgrObj = new GameObject("Verify_MatchManager");
                createdObjects.Add(mgrObj);
                var mgr = mgrObj.AddComponent<Kourobo2027MatchManager>();
                mgr.CapMode = ScoringCapMode.UnlimitedPerTier_Max600;

                // Robot at Tag1 Left outside No-Entry, with an elevated arm reaching over No-Entry
                GameObject robotObj = new GameObject("Verify_Robot");
                createdObjects.Add(robotObj);
                var id = robotObj.AddComponent<KouroboRobotIdentity>();
                id.tagTeam = TagTeam.Tag1;
                id.fieldSide = FieldSide.Left;
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.40f, -1.35f, 0.02f);

                var chassis = robotObj.AddComponent<BoxCollider>();
                chassis.size = new Vector3(0.60f, 0.40f, 0.60f);
                chassis.center = new Vector3(0f, 0.22f, 0f);

                GameObject armObj = new GameObject("Verify_Arm");
                armObj.transform.SetParent(robotObj.transform, false);
                armObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.40f, -0.65f, 1.55f);
                var armCol = armObj.AddComponent<BoxCollider>();
                armCol.size = new Vector3(0.16f, 0.04f, 0.40f);
                Physics.SyncTransforms();

                Check(!mgr.CheckRobotFoul(id, out string r0),
                    $"Elevated arm over no-entry zone must NOT foul, got: {r0}");

                // Move chassis into No-Entry ground -> must foul
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.40f, -0.70f, 0.02f);
                Physics.SyncTransforms();
                Check(mgr.CheckRobotFoul(id, out _), "Ground contact inside NoEntryTag1 must trigger foul.");

                // Move chassis across x=0 outside exchange zone -> must foul
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(0.35f, -1.60f, 0.02f);
                Physics.SyncTransforms();
                Check(mgr.CheckRobotFoul(id, out _), "Crossing tagmate boundary outside exchange zone must trigger foul.");

                // Move chassis across x=0 inside exchange zone -> NO foul
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(0.10f, -2.85f, 0.02f);
                Physics.SyncTransforms();
                Check(!mgr.CheckRobotFoul(id, out string rEx),
                    $"Crossing x=0 inside ExchangeTag1 must NOT foul, got: {rEx}");

                // Move chassis into enemy Tag2 territory -> must foul
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-1.50f, 0.80f, 0.02f);
                Physics.SyncTransforms();
                Check(mgr.CheckRobotFoul(id, out _), "Entering enemy Tag2 territory must trigger foul.");

                // 3. Scoring & Non-overlapping 2-ball Stack Check: Exchanged bucket + 2 balls on Summit -> 100pt
                Vector3 slot0 = RobotMechanismController.GetBucketSlotLocalOffset(0);
                Vector3 slot1 = RobotMechanismController.GetBucketSlotLocalOffset(1);
                Check(Vector3.Distance(slot0, slot1) >= 0.200f,
                    $"Bucket ball slots 0 and 1 must not overlap (dist={Vector3.Distance(slot0, slot1):F4}m < 0.200m).");

                GameObject bucketObj = CreateTestBucket("Verify_Bucket_Summit", TagTeam.Tag1, FieldSide.Right,
                    ROSCoordinateConverter.ROSToUnityPosition(-0.40f, -0.25f, 1.525f));
                createdObjects.Add(bucketObj);
                var bucketProp = bucketObj.GetComponent<KouroboPropState>();
                bucketProp.MarkExchangedDirect(true);

                GameObject ball1 = CreateTestBall("Verify_Ball1", TagTeam.Tag1, FieldSide.Right,
                    bucketObj.transform.TransformPoint(slot0));
                createdObjects.Add(ball1);
                ball1.GetComponent<KouroboPropState>().MarkExchangedDirect(true);

                GameObject ball2 = CreateTestBall("Verify_Ball2", TagTeam.Tag1, FieldSide.Right,
                    bucketObj.transform.TransformPoint(slot1));
                createdObjects.Add(ball2);
                ball2.GetComponent<KouroboPropState>().MarkExchangedDirect(true);

                Check(bucketProp.ContainsBallCenter(ball1.transform.position), "Slot 0 ball must be contained in upright bucket.");
                Check(bucketProp.ContainsBallCenter(ball2.transform.position), "Slot 1 stacked ball must be contained in upright bucket.");

                Physics.SyncTransforms();
                mgr.RefreshSceneParticipants();
                mgr.EvaluateScores();

                Check(mgr.Tag1Score.totalScore == 100,
                    $"Expected 100pt for exchanged summit set, got {mgr.Tag1Score.totalScore}");
                Check(mgr.Tag1Score.exchangedObjectCount == 3,
                    $"Expected 3 exchanged objects, got {mgr.Tag1Score.exchangedObjectCount}");

                // 4. Filled-Bucket Carry & Release Check via RobotMechanismController
                var mech = robotObj.AddComponent<RobotMechanismController>();
                mech.EnableManualInput = false;
                mech.EnableRosControl = false;
                robotObj.transform.position = ROSCoordinateConverter.ROSToUnityPosition(-0.40f, -1.35f, 0.02f);
                Check(mech.GrabBucket(bucketProp), "GrabBucket must succeed on upright friendly bucket.");
                Check(mech.CarriedBallsInBucketCount == 2,
                    $"Grabbing a 2-ball filled bucket must carry both balls (got {mech.CarriedBallsInBucketCount}).");
                Vector3 movedSummitPos = ROSCoordinateConverter.ROSToUnityPosition(-0.22f, -0.25f, 1.525f);
                mech.ReleaseBucket(movedSummitPos);
                Physics.SyncTransforms();
                Check(bucketProp.FindContainedBalls(ignoreHeldByOther: false).Count == 2,
                    "Releasing a carried filled bucket must keep both balls contained inside.");
                mgr.EvaluateScores();
                Check(mgr.Tag1Score.totalScore == 100,
                    $"Carried and released summit set must still score 100pt, got {mgr.Tag1Score.totalScore}");

                // Tip bucket over -> 0pt
                bucketObj.transform.rotation = Quaternion.Euler(90f, 0f, 0f);
                mgr.EvaluateScores();
                Check(mgr.Tag1Score.totalScore == 0,
                    $"Tipped bucket must yield 0pt, got {mgr.Tag1Score.totalScore}");

                // Restore upright & add non-exchanged Hut bucket (1*2 = 2pt)
                bucketObj.transform.rotation = Quaternion.identity;
                ball1.transform.position = bucketObj.transform.TransformPoint(slot0);
                ball2.transform.position = bucketObj.transform.TransformPoint(slot1);
                GameObject hutBucket = CreateTestBucket("Verify_Bucket_Hut", TagTeam.Tag1, FieldSide.Left,
                    ROSCoordinateConverter.ROSToUnityPosition(-1.20f, -0.20f, 0.605f));
                createdObjects.Add(hutBucket);
                Physics.SyncTransforms();
                mgr.RefreshSceneParticipants();
                mgr.EvaluateScores();
                Check(mgr.Tag1Score.totalScore == 102,
                    $"Expected 102pt (100 summit + 2 hut), got {mgr.Tag1Score.totalScore}");

                // 5. Randomized Storage Non-Overlapping Placement Check (3 buckets + 6 balls in Tag1 Left storage)
                var rndProps = new List<KouroboPropState>();
                for (int i = 0; i < 3; i++)
                {
                    var b = CreateTestBucket($"Verify_RndBkt_{i}", TagTeam.Tag1, FieldSide.Left,
                        ROSCoordinateConverter.ROSToUnityPosition(-3.0f, -2.0f + 0.35f * i, 0.002f));
                    createdObjects.Add(b);
                    rndProps.Add(b.GetComponent<KouroboPropState>());
                }
                for (int i = 0; i < 6; i++)
                {
                    var bl = CreateTestBall($"Verify_RndBall_{i}", TagTeam.Tag1, FieldSide.Left,
                        ROSCoordinateConverter.ROSToUnityPosition(-3.0f, -1.0f + 0.16f * i, 0.10f));
                    createdObjects.Add(bl);
                    rndProps.Add(bl.GetComponent<KouroboPropState>());
                }
                mgr.ResetPropsList(rndProps, randomizeInStorage: true);
                RosBounds2D stBounds = cfg.GetStorageZone(TagTeam.Tag1, FieldSide.Left);
                for (int i = 0; i < rndProps.Count; i++)
                {
                    Vector3 pi = ROSCoordinateConverter.UnityToROSPosition(rndProps[i].transform.position);
                    Check(stBounds.Contains(pi.x, pi.y), $"Randomized prop {rndProps[i].name} fell outside storage zone.");
                    float ri = rndProps[i].kind == PropKind.Bucket ? 0.136f : 0.10f;
                    for (int j = i + 1; j < rndProps.Count; j++)
                    {
                        Vector3 pj = ROSCoordinateConverter.UnityToROSPosition(rndProps[j].transform.position);
                        float rj = rndProps[j].kind == PropKind.Bucket ? 0.136f : 0.10f;
                        float dist = Vector2.Distance(new Vector2(pi.x, pi.y), new Vector2(pj.x, pj.y));
                        Check(dist >= ri + rj + 0.01f,
                            $"Randomized storage props {rndProps[i].name} and {rndProps[j].name} overlapped (dist={dist:F3}m).");
                    }
                }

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
