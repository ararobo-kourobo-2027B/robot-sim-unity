using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;
using RobotSim.AI;
using RobotSim.Control;
using RobotSim.Core;
using RobotSim.Rules;
using ROS2;

namespace RobotSim.UI
{
    /// <summary>
    /// Broadcast-style uGUI HUD for both Kourobo2027_MaxScoreDemo (spectator flow & playback)
    /// and Kourobo2027_SimScene (telemetry, ROS 2 status, mechanism gauges, grab prompts).
    /// Builds its own Canvas, rounded sprites, and Japanese OS font cleanly at runtime.
    /// </summary>
    public class KouroboBroadcastUI : MonoBehaviour
    {
        [Header("Mode")]
        [SerializeField] private bool isDemoMode = false;

        public bool IsDemoMode
        {
            get => isDemoMode;
            set => isDemoMode = value;
        }

        // Theme Palette
        private static readonly Color ColPanelDark = new Color(0.043f, 0.071f, 0.129f, 0.92f);
        private static readonly Color ColPanelCard = new Color(0.082f, 0.122f, 0.208f, 0.90f);
        private static readonly Color ColPanelCardActive = new Color(0.118f, 0.235f, 0.392f, 0.96f);
        private static readonly Color ColRedTag = new Color(0.925f, 0.267f, 0.267f, 1f);
        // Tag colors (same as the robots' chassis), kept clear of the red/blue team colors of the props.
        private static readonly Color ColTag1 = new Color(0.20f, 0.74f, 0.38f, 1f);
        private static readonly Color ColTag1Soft = new Color(0.20f, 0.74f, 0.38f, 0.24f);
        private static readonly Color ColTag2 = new Color(0.96f, 0.78f, 0.16f, 1f);
        private static readonly Color ColTag2Soft = new Color(0.96f, 0.78f, 0.16f, 0.24f);
        private static readonly Color ColCyan = new Color(0.220f, 0.741f, 0.973f, 1f);
        private static readonly Color ColGold = new Color(0.980f, 0.749f, 0.141f, 1f);
        private static readonly Color ColGreen = new Color(0.133f, 0.773f, 0.369f, 1f);
        private static readonly Color ColAmber = new Color(0.961f, 0.620f, 0.043f, 1f);
        private static readonly Color ColTextMain = new Color(0.965f, 0.976f, 0.992f, 1f);
        private static readonly Color ColTextMuted = new Color(0.640f, 0.715f, 0.820f, 1f);
        private static readonly Color ColBtnIdle = new Color(0.133f, 0.184f, 0.286f, 0.95f);
        private static readonly Color ColBtnActive = new Color(0.086f, 0.482f, 0.784f, 1f);
        private static readonly Color ColTrackBg = new Color(0.118f, 0.161f, 0.243f, 1f);

        private Font _font;
        private Sprite _roundedSprite;
        private Sprite _solidSprite;
        private Canvas _canvas;

        // Scene References
        private Kourobo2027MatchManager _match;
        private Kourobo2027DemoDirector _demoDirector;
        private Kourobo2027Dashboard _dashboard;
        private KouroboRobotIdentity _selfIdentity;
        private KinematicOmniDrive _selfDrive;
        private RobotMechanismController _selfMech;
        private ROS2UnityComponent _ros2Unity;
        private KouroboMatchRobotAI[] _allAis;

        // Scoreboard UI Elements
        private Text _txtTag1Score;
        private Text _txtTag1Breakdown;
        private Text _txtTag2Score;
        private Text _txtTag2Breakdown;
        private Text _txtTimer;
        private Text _txtPhaseBadge;
        private Image _imgTimerFill;

        // Toast Banner
        private CanvasGroup _toastGroup;
        private Image _toastBg;
        private Text _txtToast;
        private float _toastTimer;
        private int _lastTag1Score;
        private int _lastTag2Score;
        private string _lastEventLog = string.Empty;
        private int _lastVGoalTag;

        // Toast backgrounds in the tag colors (TAG 1 green, TAG 2 yellow)
        private static readonly Color ColToastTag1 = new Color(0.08f, 0.40f, 0.20f, 0.96f);
        private static readonly Color ColToastTag2 = new Color(0.55f, 0.42f, 0.04f, 0.96f);

        // Demo Mode Elements
        private readonly Image[] _stepCardBgs = new Image[4];
        private readonly Image[] _stepNumBadges = new Image[4];
        private readonly List<RobotRowRefs> _demoRobotRows = new List<RobotRowRefs>();
        private Image _btnMode600Bg;
        private Image _btnMode350Bg;
        private Text _txtPauseBtn;
        private Image _btnSpeed1Bg;
        private Image _btnSpeed2Bg;
        private Image _btnSpeed4Bg;
        private readonly Image[] _demoCamBtnBgs = new Image[5];

        // Sim Mode Elements
        private GameObject _simDrawerRoot;
        private bool _simDrawerVisible = true;
        private Text _txtSimTelemetry;
        private Text _txtRosStatus;
        private Image _imgRosDot;
        private Text _txtCapBtn;
        private Text _txtRndBtn;
        private readonly Image[] _aiDiffBtnBgs = new Image[3];
        private readonly List<RobotRowRefs> _simRobotRows = new List<RobotRowRefs>();
        private Image _imgLiftFill;
        private Text _txtLiftVal;
        private Image _imgReachFill;
        private Text _txtReachVal;
        private Text _txtCargoVal;
        private Image _promptPillBg;
        private Text _txtPromptPill;
        private Text _txtSimCamLabel;

        private struct RobotRowRefs
        {
            public KouroboMatchRobotAI Ai;
            public KouroboRobotIdentity Identity;
            public Text StatusText;
            public Text StatText;
        }

        private void Awake()
        {
            LoadFontAndSprites();
            EnsureEventSystem();
        }

        private void Start()
        {
            ResolveSceneReferences();
            BuildCanvasUI();
            if (_match != null)
            {
                _lastTag1Score = _match.Tag1Score.totalScore;
                _lastTag2Score = _match.Tag2Score.totalScore;
                _lastEventLog = _match.LatestEventLog ?? string.Empty;
                _lastVGoalTag = _match.VGoalTag;
            }
        }

        private void LoadFontAndSprites()
        {
            string[] candidates =
            {
                "Noto Sans CJK JP",
                "Noto Sans CJK JP Bold",
                "Noto Sans JP",
                "Yu Gothic UI",
                "Meiryo",
                "Hiragino Sans",
                "DejaVu Sans",
                "Arial"
            };
            _font = Font.CreateDynamicFontFromOSFont(candidates, 22);
            if (_font == null) _font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            _roundedSprite = CreateRoundedRectSprite(32, 8);
            _solidSprite = CreateSolidSprite();
        }

        private static Sprite CreateSolidSprite()
        {
            Texture2D tex = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            tex.SetPixels(new[] { Color.white, Color.white, Color.white, Color.white });
            tex.Apply();
            return Sprite.Create(tex, new Rect(0, 0, 2, 2), new Vector2(0.5f, 0.5f));
        }

        private static Sprite CreateRoundedRectSprite(int size, int radius)
        {
            Texture2D tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Bilinear;
            Color[] pixels = new Color[size * size];

            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    float dx = Mathf.Max(0f, Mathf.Max(radius - x, x - (size - 1 - radius)));
                    float dy = Mathf.Max(0f, Mathf.Max(radius - y, y - (size - 1 - radius)));
                    float dist = Mathf.Sqrt(dx * dx + dy * dy);
                    float alpha = Mathf.Clamp01(radius + 0.5f - dist);
                    pixels[y * size + x] = new Color(1f, 1f, 1f, alpha);
                }
            }
            tex.SetPixels(pixels);
            tex.Apply();
            return Sprite.Create(tex, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), 100f, 0,
                SpriteMeshType.FullRect, new Vector4(radius, radius, radius, radius));
        }

        private static void EnsureEventSystem()
        {
            if (FindAnyObjectByType<EventSystem>() != null) return;
            GameObject es = new GameObject("EventSystem");
            es.AddComponent<EventSystem>();
            es.AddComponent<StandaloneInputModule>();
        }

        private void ResolveSceneReferences()
        {
            _match = FindAnyObjectByType<Kourobo2027MatchManager>();
            _demoDirector = FindAnyObjectByType<Kourobo2027DemoDirector>();
            _dashboard = FindAnyObjectByType<Kourobo2027Dashboard>();
            _ros2Unity = FindAnyObjectByType<ROS2UnityComponent>();
            _allAis = FindObjectsByType<KouroboMatchRobotAI>();

            Array.Sort(_allAis, (a, b) => string.CompareOrdinal(a.name, b.name));

            foreach (var id in FindObjectsByType<KouroboRobotIdentity>())
            {
                if (id.isSelfRobot)
                {
                    _selfIdentity = id;
                    _selfDrive = id.GetComponent<KinematicOmniDrive>();
                    _selfMech = id.GetComponent<RobotMechanismController>();
                    break;
                }
            }

            if (_demoDirector != null) isDemoMode = true;
        }

        private void BuildCanvasUI()
        {
            GameObject canvasGo = new GameObject("KouroboBroadcastCanvas");
            canvasGo.transform.SetParent(transform, false);

            _canvas = canvasGo.AddComponent<Canvas>();
            _canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            _canvas.sortingOrder = 100;

            var scaler = canvasGo.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920f, 1080f);
            scaler.screenMatchMode = CanvasScaler.ScreenMatchMode.MatchWidthOrHeight;
            scaler.matchWidthOrHeight = 0.5f;

            canvasGo.AddComponent<GraphicRaycaster>();

            RectTransform root = canvasGo.GetComponent<RectTransform>();
            BuildScoreboardBar(root);
            BuildToastBanner(root);

            if (isDemoMode)
            {
                BuildDemoFlowPanel(root);
                BuildDemoBottomDock(root);
            }
            else
            {
                BuildSimTelemetryDrawer(root);
                BuildSimBottomDock(root);
            }
        }

        private void BuildScoreboardBar(RectTransform root)
        {
            GameObject bar = CreatePanel(root, "ScoreboardBar", ColPanelDark, new Vector2(0.5f, 1f), new Vector2(0.5f, 1f),
                new Vector2(0f, -65f), new Vector2(1140f, 106f));
            RectTransform barRt = bar.GetComponent<RectTransform>();

            // Subtle top cyan highlight line
            CreateRectImage(barRt, "TopAccent", ColCyan, new Vector2(0f, 1f), new Vector2(1f, 1f),
                new Vector2(0f, -1.5f), new Vector2(-16f, 3f));

            // --- TAG 1 (LEFT, GREEN) ---
            GameObject t1Panel = CreatePanel(barRt, "Tag1Wing", ColTag1Soft, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                new Vector2(218f, -1f), new Vector2(414f, 88f));
            RectTransform t1Rt = t1Panel.GetComponent<RectTransform>();
            CreateRectImage(t1Rt, "Tag1Stripe", ColTag1, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                new Vector2(5f, 0f), new Vector2(8f, 76f));

            CreateLabel(t1Rt, "Tag1Title", "TAG 1  自タッグ", 17, FontStyle.Bold, ColTag1, TextAnchor.UpperLeft,
                new Vector2(20f, -8f), new Vector2(200f, 26f), new Vector2(0f, 1f));
            _txtTag1Score = CreateLabel(t1Rt, "Tag1Score", "0 pt", 40, FontStyle.Bold, ColTextMain, TextAnchor.MiddleRight,
                new Vector2(-16f, 12f), new Vector2(195f, 52f), new Vector2(1f, 0.5f));
            _txtTag1Breakdown = CreateLabel(t1Rt, "Tag1Break", "山頂:0  山小屋:0  登山口:0  交換:0", 14, FontStyle.Normal, ColTextMuted, TextAnchor.LowerLeft,
                new Vector2(20f, 8f), new Vector2(382f, 22f), new Vector2(0f, 0f));

            // --- CENTER TIMER ---
            GameObject center = new GameObject("CenterClock");
            center.transform.SetParent(barRt, false);
            RectTransform cRt = center.AddComponent<RectTransform>();
            cRt.anchorMin = cRt.anchorMax = new Vector2(0.5f, 0.5f);
            cRt.anchoredPosition = new Vector2(0f, -1f);
            cRt.sizeDelta = new Vector2(280f, 92f);

            CreateLabel(cRt, "EventTitle", "第24回 交流ロボコン 2027「富士登山」", 12, FontStyle.Bold, ColTextMuted, TextAnchor.UpperCenter,
                new Vector2(0f, -2f), new Vector2(280f, 18f), new Vector2(0.5f, 1f));
            _txtTimer = CreateLabel(cRt, "TimerText", "3:00", 40, FontStyle.Bold, ColTextMain, TextAnchor.MiddleCenter,
                new Vector2(0f, 4f), new Vector2(220f, 48f), new Vector2(0.5f, 0.5f));

            // Timer progress track + fill
            GameObject track = CreatePanel(cRt, "TimerTrack", ColTrackBg, new Vector2(0.5f, 0f), new Vector2(0.5f, 0f),
                new Vector2(0f, 22f), new Vector2(228f, 6f));
            GameObject fill = new GameObject("TimerFill");
            fill.transform.SetParent(track.transform, false);
            _imgTimerFill = fill.AddComponent<Image>();
            _imgTimerFill.sprite = _solidSprite;
            _imgTimerFill.color = ColCyan;
            _imgTimerFill.type = Image.Type.Filled;
            _imgTimerFill.fillMethod = Image.FillMethod.Horizontal;
            _imgTimerFill.fillAmount = 1f;
            RectTransform fRt = fill.GetComponent<RectTransform>();
            fRt.anchorMin = Vector2.zero;
            fRt.anchorMax = Vector2.one;
            fRt.offsetMin = Vector2.zero;
            fRt.offsetMax = Vector2.zero;

            _txtPhaseBadge = CreateLabel(cRt, "PhaseBadge", isDemoMode ? "最高得点デモ  600pt" : "SIM MODE  ROS 2", 12, FontStyle.Bold, ColCyan, TextAnchor.LowerCenter,
                new Vector2(0f, 1f), new Vector2(260f, 18f), new Vector2(0.5f, 0f));

            // --- TAG 2 (RIGHT, YELLOW) ---
            GameObject t2Panel = CreatePanel(barRt, "Tag2Wing", ColTag2Soft, new Vector2(1f, 0.5f), new Vector2(1f, 0.5f),
                new Vector2(-218f, -1f), new Vector2(414f, 88f));
            RectTransform t2Rt = t2Panel.GetComponent<RectTransform>();
            CreateRectImage(t2Rt, "Tag2Stripe", ColTag2, new Vector2(1f, 0.5f), new Vector2(1f, 0.5f),
                new Vector2(-5f, 0f), new Vector2(8f, 76f));

            CreateLabel(t2Rt, "Tag2Title", "TAG 2  敵タッグ", 17, FontStyle.Bold, ColTag2, TextAnchor.UpperRight,
                new Vector2(-20f, -8f), new Vector2(200f, 26f), new Vector2(1f, 1f));
            _txtTag2Score = CreateLabel(t2Rt, "Tag2Score", "0 pt", 40, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft,
                new Vector2(16f, 12f), new Vector2(195f, 52f), new Vector2(0f, 0.5f));
            _txtTag2Breakdown = CreateLabel(t2Rt, "Tag2Break", "山頂:0  山小屋:0  登山口:0  交換:0", 14, FontStyle.Normal, ColTextMuted, TextAnchor.LowerRight,
                new Vector2(-20f, 8f), new Vector2(382f, 22f), new Vector2(1f, 0f));
        }

        private void BuildToastBanner(RectTransform root)
        {
            GameObject toast = CreatePanel(root, "ToastBanner", new Color(0.08f, 0.14f, 0.24f, 0.95f),
                new Vector2(0.5f, 1f), new Vector2(0.5f, 1f), new Vector2(0f, -150f), new Vector2(780f, 44f));
            _toastBg = toast.GetComponent<Image>();
            _toastGroup = toast.AddComponent<CanvasGroup>();
            _toastGroup.alpha = 0f;
            _toastGroup.blocksRaycasts = false;
            _txtToast = CreateLabel(toast.GetComponent<RectTransform>(), "ToastText", string.Empty, 16, FontStyle.Bold, ColTextMain,
                TextAnchor.MiddleCenter, Vector2.zero, new Vector2(750f, 38f), new Vector2(0.5f, 0.5f));
        }

        private void BuildDemoFlowPanel(RectTransform root)
        {
            GameObject panel = CreatePanel(root, "DemoFlowPanel", ColPanelDark, new Vector2(0f, 1f), new Vector2(0f, 1f),
                new Vector2(194f, -352f), new Vector2(352f, 444f));
            RectTransform rt = panel.GetComponent<RectTransform>();

            CreateLabel(rt, "FlowHeader", "試合の流れ（高得点フロー）", 17, FontStyle.Bold, ColGold, TextAnchor.MiddleLeft,
                new Vector2(16f, -10f), new Vector2(320f, 28f), new Vector2(0f, 1f));
            CreateRectImage(rt, "HeaderLine", new Color(0.98f, 0.75f, 0.14f, 0.45f), new Vector2(0.5f, 1f), new Vector2(0.5f, 1f),
                new Vector2(0f, -42f), new Vector2(320f, 2f));

            string[] titles =
            {
                "置き場から回収",
                "交換ゾーンで受渡 (×5)",
                "進入禁止回避・昇降",
                "山頂へ上空リーチ設置 (+100pt)"
            };
            string[] subs =
            {
                "バケツ1＋ボール2を収容して運搬",
                "タッグメイトと色交換で得点5倍",
                "地上接触を避け上空からアプローチ",
                "山頂(×4)×交換(×5)で1セット100pt"
            };

            for (int i = 0; i < 4; i++)
            {
                float yPos = -74f - i * 54f;
                GameObject card = CreatePanel(rt, $"StepCard_{i}", ColPanelCard, new Vector2(0.5f, 1f), new Vector2(0.5f, 1f),
                    new Vector2(0f, yPos), new Vector2(324f, 48f));
                _stepCardBgs[i] = card.GetComponent<Image>();
                RectTransform cRt = card.GetComponent<RectTransform>();

                GameObject badge = CreatePanel(cRt, "StepNum", ColBtnIdle, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                    new Vector2(22f, 0f), new Vector2(28f, 28f));
                _stepNumBadges[i] = badge.GetComponent<Image>();
                CreateLabel(badge.GetComponent<RectTransform>(), "NumTxt", (i + 1).ToString(), 15, FontStyle.Bold, ColTextMain,
                    TextAnchor.MiddleCenter, Vector2.zero, new Vector2(28f, 28f), new Vector2(0.5f, 0.5f));

                CreateLabel(cRt, "StepTitle", titles[i], 14, FontStyle.Bold, ColTextMain, TextAnchor.UpperLeft,
                    new Vector2(44f, -4f), new Vector2(272f, 22f), new Vector2(0f, 1f));
                CreateLabel(cRt, "StepSub", subs[i], 11, FontStyle.Normal, ColTextMuted, TextAnchor.LowerLeft,
                    new Vector2(44f, 4f), new Vector2(272f, 18f), new Vector2(0f, 0f));
            }

            CreateLabel(rt, "RobotsHeader", "ロボット稼働状況 (4台)", 15, FontStyle.Bold, ColCyan, TextAnchor.MiddleLeft,
                new Vector2(16f, -270f), new Vector2(320f, 24f), new Vector2(0f, 1f));

            _demoRobotRows.Clear();
            if (_allAis != null)
            {
                for (int i = 0; i < _allAis.Length && i < 4; i++)
                {
                    var ai = _allAis[i];
                    var id = ai.GetComponent<KouroboRobotIdentity>();
                    float yPos = -312f - i * 33f;
                    _demoRobotRows.Add(CreateRobotStatusRow(rt, ai, id, yPos, 324f));
                }
            }
        }

        private void BuildDemoBottomDock(RectTransform root)
        {
            GameObject dock = CreatePanel(root, "DemoBottomDock", ColPanelDark, new Vector2(0.5f, 0f), new Vector2(0.5f, 0f),
                new Vector2(0f, 52f), new Vector2(1140f, 86f));
            RectTransform rt = dock.GetComponent<RectTransform>();

            // Row 1: Scenario & Playback Controls
            float row1Y = 19f;
            _btnMode600Bg = CreateButton(rt, "BtnMode600", "目標 600pt (全山頂)", new Vector2(-430f, row1Y), new Vector2(185f, 32f),
                () => _demoDirector?.ApplyScenarioMode(true, true));
            _btnMode350Bg = CreateButton(rt, "BtnMode350", "目標 350pt (各段1セット)", new Vector2(-225f, row1Y), new Vector2(205f, 32f),
                () => _demoDirector?.ApplyScenarioMode(false, true));
            CreateButton(rt, "BtnRestart", "リスタート", new Vector2(-40f, row1Y), new Vector2(120f, 32f),
                () => _demoDirector?.RestartCurrentScenario());
            CreateButton(rt, "BtnPause", "一時停止", new Vector2(95f, row1Y), new Vector2(120f, 32f),
                () => _demoDirector?.TogglePause(), out _txtPauseBtn);
            _btnSpeed1Bg = CreateButton(rt, "BtnSpd1", "1x", new Vector2(215f, row1Y), new Vector2(64f, 32f),
                () => _demoDirector?.SetTimeScale(1f));
            _btnSpeed2Bg = CreateButton(rt, "BtnSpd2", "2x", new Vector2(288f, row1Y), new Vector2(64f, 32f),
                () => _demoDirector?.SetTimeScale(2f));
            _btnSpeed4Bg = CreateButton(rt, "BtnSpd4", "4x", new Vector2(361f, row1Y), new Vector2(64f, 32f),
                () => _demoDirector?.SetTimeScale(4f));

            // Row 2: Camera Presets
            float row2Y = -20f;
            string[] camLabels =
            {
                "[1] 全体俯瞰",
                "[2] 交換ゾーン(×5)",
                "[3] 山頂・進入禁止",
                "[4] 自機追従",
                "[5] ローアングル"
            };
            for (int i = 0; i < 5; i++)
            {
                int idx = i;
                float x = -432f + i * 216f;
                _demoCamBtnBgs[i] = CreateButton(rt, $"BtnCam_{i}", camLabels[i], new Vector2(x, row2Y), new Vector2(204f, 30f),
                    () => _demoDirector?.SetCameraPreset((Kourobo2027DemoDirector.CameraPreset)idx));
            }
        }

        private void BuildSimTelemetryDrawer(RectTransform root)
        {
            _simDrawerRoot = CreatePanel(root, "SimTelemetryDrawer", ColPanelDark, new Vector2(0f, 1f), new Vector2(0f, 1f),
                new Vector2(194f, -356f), new Vector2(352f, 452f));
            RectTransform rt = _simDrawerRoot.GetComponent<RectTransform>();

            CreateLabel(rt, "DrawerTitle", "自機テレメトリ / ROS 2  [H]切替", 15, FontStyle.Bold, ColCyan, TextAnchor.MiddleLeft,
                new Vector2(16f, -10f), new Vector2(240f, 26f), new Vector2(0f, 1f));

            // ROS2 status badge
            GameObject rosBadge = CreatePanel(rt, "RosBadge", ColPanelCard, new Vector2(1f, 1f), new Vector2(1f, 1f),
                new Vector2(-56f, -22f), new Vector2(92f, 24f));
            RectTransform rbRt = rosBadge.GetComponent<RectTransform>();
            _imgRosDot = CreatePanel(rbRt, "RosDot", ColTextMuted, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                new Vector2(14f, 0f), new Vector2(10f, 10f)).GetComponent<Image>();
            _txtRosStatus = CreateLabel(rbRt, "RosTxt", "ROS2", 12, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft,
                new Vector2(25f, 0f), new Vector2(64f, 22f), new Vector2(0f, 0.5f));

            _txtSimTelemetry = CreateLabel(rt, "TelemetryTxt", string.Empty, 13, FontStyle.Normal, ColTextMain, TextAnchor.UpperLeft,
                new Vector2(16f, -46f), new Vector2(320f, 108f), new Vector2(0f, 1f));

            // Action Buttons Row 1
            CreateButton(rt, "BtnResetPose", "自機リセット (R)", new Vector2(-84f, 48f), new Vector2(156f, 30f),
                () => _dashboard?.ResetRobotPose());
            CreateButton(rt, "BtnResetMatch", "試合リセット", new Vector2(84f, 48f), new Vector2(156f, 30f),
                () => _dashboard?.RestartMatch());

            // Action Buttons Row 2
            CreateButton(rt, "BtnCapMode", "Cap: 600pt", new Vector2(-84f, 10f), new Vector2(156f, 28f),
                () => _dashboard?.ToggleCapMode(), out _txtCapBtn);
            CreateButton(rt, "BtnRndStorage", "ランダム配置: OFF", new Vector2(84f, 10f), new Vector2(156f, 28f),
                () => _dashboard?.ToggleRandomizeStorage(), out _txtRndBtn);

            // AI Difficulty Row
            CreateLabel(rt, "AiDiffLabel", "AI難易度 (タッグメイト・敵)", 13, FontStyle.Bold, ColTextMuted, TextAnchor.MiddleLeft,
                new Vector2(16f, -246f), new Vector2(320f, 20f), new Vector2(0f, 1f));
            _aiDiffBtnBgs[0] = CreateButton(rt, "BtnAiPass", "Passive", new Vector2(-108f, -56f), new Vector2(102f, 28f),
                () => _dashboard?.SetAllAiDifficulty(AIDifficulty.Passive));
            _aiDiffBtnBgs[1] = CreateButton(rt, "BtnAiStd", "Standard", new Vector2(0f, -56f), new Vector2(102f, 28f),
                () => _dashboard?.SetAllAiDifficulty(AIDifficulty.Standard));
            _aiDiffBtnBgs[2] = CreateButton(rt, "BtnAiAgg", "Aggressive", new Vector2(108f, -56f), new Vector2(102f, 28f),
                () => _dashboard?.SetAllAiDifficulty(AIDifficulty.Aggressive));

            // AI Robots List
            _simRobotRows.Clear();
            if (_allAis != null)
            {
                int row = 0;
                for (int i = 0; i < _allAis.Length && row < 3; i++)
                {
                    var ai = _allAis[i];
                    var id = ai.GetComponent<KouroboRobotIdentity>();
                    if (id != null && id.isSelfRobot) continue;
                    float yPos = -322f - row * 36f;
                    _simRobotRows.Add(CreateRobotStatusRow(rt, ai, id, yPos, 324f));
                    row++;
                }
            }
        }

        private void BuildSimBottomDock(RectTransform root)
        {
            GameObject dock = CreatePanel(root, "SimBottomDock", ColPanelDark, new Vector2(0.5f, 0f), new Vector2(0.5f, 0f),
                new Vector2(0f, 54f), new Vector2(1140f, 88f));
            RectTransform rt = dock.GetComponent<RectTransform>();

            // Left: Lift & Reach Gauges
            BuildGauge(rt, "LiftGauge", "昇降", ColCyan, new Vector2(-410f, 18f), out _imgLiftFill, out _txtLiftVal);
            BuildGauge(rt, "ReachGauge", "伸縮", ColGreen, new Vector2(-410f, -18f), out _imgReachFill, out _txtReachVal);

            // Center: Cargo + Dynamic Prompt Pill
            _txtCargoVal = CreateLabel(rt, "CargoTxt", "バケツ: なし  |  ボール: 0個", 15, FontStyle.Bold, ColTextMain, TextAnchor.MiddleCenter,
                new Vector2(15f, 18f), new Vector2(360f, 26f), new Vector2(0.5f, 0.5f));

            GameObject pill = CreatePanel(rt, "PromptPill", ColPanelCard, new Vector2(0.5f, 0.5f), new Vector2(0.5f, 0.5f),
                new Vector2(15f, -16f), new Vector2(380f, 30f));
            _promptPillBg = pill.GetComponent<Image>();
            _txtPromptPill = CreateLabel(pill.GetComponent<RectTransform>(), "PromptTxt",
                "WASD移動  U/J昇降  I/K伸縮  F把持  G回収  V投入", 13, FontStyle.Bold, ColTextMuted,
                TextAnchor.MiddleCenter, Vector2.zero, new Vector2(370f, 26f), new Vector2(0.5f, 0.5f));

            // Right: Camera Cycle + Drawer Toggle + Controls Hint
            CreateButton(rt, "BtnSimCam", "カメラ: 全体俯瞰 [C]", new Vector2(345f, 18f), new Vector2(195f, 30f),
                () => _dashboard?.CycleCameraPreset(), out _txtSimCamLabel);
            CreateButton(rt, "BtnToggleDrawer", "詳細パネル [H]", new Vector2(500f, 18f), new Vector2(105f, 30f),
                ToggleSimDrawer);

            CreateLabel(rt, "KeyHint", "[1/2/3/0] 段プリセット  [X] 非常停止  [T] 任意リトライ", 12, FontStyle.Normal, ColTextMuted,
                TextAnchor.MiddleCenter, new Vector2(395f, -18f), new Vector2(330f, 24f), new Vector2(0.5f, 0.5f));
        }

        private void BuildGauge(RectTransform parent, string name, string label, Color fillColor, Vector2 pos,
            out Image fillImg, out Text valTxt)
        {
            GameObject row = new GameObject(name);
            row.transform.SetParent(parent, false);
            RectTransform rt = row.AddComponent<RectTransform>();
            rt.anchorMin = rt.anchorMax = new Vector2(0.5f, 0.5f);
            rt.anchoredPosition = pos;
            rt.sizeDelta = new Vector2(290f, 26f);

            CreateLabel(rt, "Lbl", label, 13, FontStyle.Bold, ColTextMuted, TextAnchor.MiddleLeft,
                new Vector2(0f, 0f), new Vector2(40f, 24f), new Vector2(0f, 0.5f));

            GameObject track = CreatePanel(rt, "Track", ColTrackBg, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                new Vector2(124f, 0f), new Vector2(160f, 12f));
            GameObject fill = new GameObject("Fill");
            fill.transform.SetParent(track.transform, false);
            fillImg = fill.AddComponent<Image>();
            fillImg.sprite = _solidSprite;
            fillImg.color = fillColor;
            fillImg.type = Image.Type.Filled;
            fillImg.fillMethod = Image.FillMethod.Horizontal;
            fillImg.fillAmount = 0f;
            RectTransform fRt = fill.GetComponent<RectTransform>();
            fRt.anchorMin = Vector2.zero;
            fRt.anchorMax = Vector2.one;
            fRt.offsetMin = Vector2.zero;
            fRt.offsetMax = Vector2.zero;

            valTxt = CreateLabel(rt, "Val", "0.00m", 13, FontStyle.Bold, ColTextMain, TextAnchor.MiddleRight,
                new Vector2(0f, 0f), new Vector2(78f, 24f), new Vector2(1f, 0.5f));
        }

        private RobotRowRefs CreateRobotStatusRow(RectTransform parent, KouroboMatchRobotAI ai, KouroboRobotIdentity id, float yPos, float width)
        {
            GameObject row = CreatePanel(parent, $"Row_{ai.name}", ColPanelCard, new Vector2(0.5f, 1f), new Vector2(0.5f, 1f),
                new Vector2(0f, yPos), new Vector2(width, 29f));
            RectTransform rt = row.GetComponent<RectTransform>();

            // Tag color, so tagmates read as one group
            Color dotColor = id != null && id.tagTeam == TagTeam.Tag2 ? ColTag2 : ColTag1;
            CreatePanel(rt, "Dot", dotColor, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f),
                new Vector2(12f, 0f), new Vector2(8f, 16f));

            string shortName = id != null ? id.displayName : ai.name;
            CreateLabel(rt, "Name", shortName, 12, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft,
                new Vector2(22f, 0f), new Vector2(124f, 24f), new Vector2(0f, 0.5f));

            Text statusTxt = CreateLabel(rt, "Status", ai.StatusSummary, 12, FontStyle.Normal, new Color(0.847f, 0.890f, 0.949f, 1f), TextAnchor.MiddleLeft,
                new Vector2(146f, 0f), new Vector2(122f, 24f), new Vector2(0f, 0.5f));

            Text statTxt = CreateLabel(rt, "Stat", "完了:0", 12, FontStyle.Bold, ColGold, TextAnchor.MiddleRight,
                new Vector2(-8f, 0f), new Vector2(64f, 24f), new Vector2(1f, 0.5f));

            return new RobotRowRefs { Ai = ai, Identity = id, StatusText = statusTxt, StatText = statTxt };
        }

        private void ToggleSimDrawer()
        {
            _simDrawerVisible = !_simDrawerVisible;
            if (_simDrawerRoot != null) _simDrawerRoot.SetActive(_simDrawerVisible);
        }

        private void Update()
        {
            if (!isDemoMode && Input.GetKeyDown(KeyCode.H))
            {
                ToggleSimDrawer();
            }

            UpdateScoreboardAndToasts();
            if (isDemoMode) UpdateDemoUI();
            else UpdateSimUI();
        }

        private void UpdateScoreboardAndToasts()
        {
            if (_match == null) return;

            var t1 = _match.Tag1Score;
            var t2 = _match.Tag2Score;

            if (_txtTag1Score != null) _txtTag1Score.text = $"{t1.totalScore} pt";
            if (_txtTag1Breakdown != null)
                _txtTag1Breakdown.text = $"山頂:{t1.summitScore}  山小屋:{t1.hutScore}  登山口:{t1.trailheadScore}  交換:{t1.exchangedObjectCount}個";

            if (_txtTag2Score != null) _txtTag2Score.text = $"{t2.totalScore} pt";
            if (_txtTag2Breakdown != null)
                _txtTag2Breakdown.text = $"山頂:{t2.summitScore}  山小屋:{t2.hutScore}  登山口:{t2.trailheadScore}  交換:{t2.exchangedObjectCount}個";

            float rem = Mathf.Max(0f, _match.PhaseRemainingSec);
            int mins = Mathf.FloorToInt(rem / 60f);
            int secs = Mathf.FloorToInt(rem % 60f);
            if (_txtTimer != null)
            {
                _txtTimer.text = $"{mins}:{secs:00}";
                _txtTimer.color = rem <= 10f ? ColRedTag : (rem <= 30f ? ColAmber : ColTextMain);
            }
            if (_imgTimerFill != null)
            {
                float maxSec = _match.CurrentPhase == MatchPhase.Setting
                    ? Kourobo2027RuleConfig.SettingDurationSec
                    : Kourobo2027RuleConfig.MatchDurationSec;
                _imgTimerFill.fillAmount = Mathf.Clamp01(rem / Mathf.Max(1f, maxSec));
                _imgTimerFill.color = rem <= 10f ? ColRedTag : (rem <= 30f ? ColAmber : ColCyan);
            }
            if (_txtPhaseBadge != null)
            {
                string capStr = _match.CapMode == ScoringCapMode.UnlimitedPerTier_Max600 ? "600pt" : "350pt";
                string modeStr = isDemoMode ? $"最高得点デモ ({capStr})" : $"SIM ({capStr})";
                string vGoal = _match.VGoalTag != 0 ? $"  |  V GOAL TAG {_match.VGoalTag}" : string.Empty;
                _txtPhaseBadge.text = $"{modeStr}  |  {_match.CurrentPhase.ToString().ToUpperInvariant()}{vGoal}";
            }

            // Toast banner: V goal first, then score jumps, then forced retries and removed objects
            if (_match.VGoalTag != 0 && _match.VGoalTag != _lastVGoalTag)
            {
                ShowToast($"V ゴール！  TAG {_match.VGoalTag} の勝利が確定", _match.VGoalTag == 1 ? ColToastTag1 : ColToastTag2, 6f);
            }
            else if (t1.totalScore > _lastTag1Score)
            {
                int delta = t1.totalScore - _lastTag1Score;
                ShowToast($"TAG 1  +{delta} pt !  (合計 {t1.totalScore} pt)", ColToastTag1);
            }
            else if (t2.totalScore > _lastTag2Score)
            {
                int delta = t2.totalScore - _lastTag2Score;
                ShowToast($"TAG 2  +{delta} pt !  (合計 {t2.totalScore} pt)", ColToastTag2);
            }
            else if (!string.IsNullOrEmpty(_match.LatestEventLog) && _match.LatestEventLog != _lastEventLog)
            {
                if (_match.LatestEventLog.Contains("FORCED RETRY"))
                {
                    ShowToast(_match.LatestEventLog, new Color(0.65f, 0.35f, 0.04f, 0.96f));
                }
                else if (_match.LatestEventLog.Contains("REMOVED"))
                {
                    ShowToast(_match.LatestEventLog, new Color(0.28f, 0.31f, 0.38f, 0.96f));
                }
            }

            _lastTag1Score = t1.totalScore;
            _lastTag2Score = t2.totalScore;
            _lastEventLog = _match.LatestEventLog ?? string.Empty;
            _lastVGoalTag = _match.VGoalTag;

            if (_toastTimer > 0f)
            {
                _toastTimer -= Time.unscaledDeltaTime;
                if (_toastGroup != null)
                    _toastGroup.alpha = Mathf.Clamp01(_toastTimer * 2.5f);
            }
            else if (_toastGroup != null && _toastGroup.alpha > 0f)
            {
                _toastGroup.alpha = 0f;
            }
        }

        private void ShowToast(string message, Color bgColor, float seconds = 3.0f)
        {
            if (_txtToast == null || _toastBg == null || _toastGroup == null) return;
            _txtToast.text = message;
            _toastBg.color = bgColor;
            _toastTimer = seconds;
            _toastGroup.alpha = 1f;
        }

        private void UpdateDemoUI()
        {
            bool[] activeSteps = new bool[4];
            if (_demoRobotRows.Count > 0)
            {
                for (int i = 0; i < _demoRobotRows.Count; i++)
                {
                    var row = _demoRobotRows[i];
                    if (row.Ai == null) continue;
                    if (row.Identity != null && row.Identity.tagTeam == TagTeam.Tag1 && row.Ai.CurrentState != AIState.Idle)
                    {
                        int step = Mathf.Clamp(row.Ai.FlowStepIndex, 0, 3);
                        activeSteps[step] = true;
                    }
                    row.StatusText.text = row.Ai.StatusSummary;
                    int fouls = row.Identity != null ? row.Identity.ForcedRetryCount : 0;
                    row.StatText.text = fouls > 0 ? $"完:{row.Ai.CompletedSets} 罰:{fouls}" : $"完了:{row.Ai.CompletedSets}";
                    row.StatText.color = fouls > 0 ? ColRedTag : ColGold;
                }
            }

            for (int i = 0; i < 4; i++)
            {
                if (_stepCardBgs[i] != null)
                    _stepCardBgs[i].color = activeSteps[i] ? ColPanelCardActive : ColPanelCard;
                if (_stepNumBadges[i] != null)
                    _stepNumBadges[i].color = activeSteps[i] ? ColCyan : ColBtnIdle;
            }

            if (_demoDirector != null)
            {
                if (_btnMode600Bg != null) _btnMode600Bg.color = _demoDirector.Is600Mode ? ColBtnActive : ColBtnIdle;
                if (_btnMode350Bg != null) _btnMode350Bg.color = !_demoDirector.Is600Mode ? ColBtnActive : ColBtnIdle;
                if (_txtPauseBtn != null) _txtPauseBtn.text = _demoDirector.CurrentTimeScale <= 0.01f ? "再生" : "一時停止";
                if (_btnSpeed1Bg != null) _btnSpeed1Bg.color = Mathf.Approximately(_demoDirector.CurrentTimeScale, 1f) ? ColBtnActive : ColBtnIdle;
                if (_btnSpeed2Bg != null) _btnSpeed2Bg.color = Mathf.Approximately(_demoDirector.CurrentTimeScale, 2f) ? ColBtnActive : ColBtnIdle;
                if (_btnSpeed4Bg != null) _btnSpeed4Bg.color = Mathf.Approximately(_demoDirector.CurrentTimeScale, 4f) ? ColBtnActive : ColBtnIdle;

                int activeCam = (int)_demoDirector.CurrentCameraPreset;
                for (int i = 0; i < _demoCamBtnBgs.Length; i++)
                {
                    if (_demoCamBtnBgs[i] != null)
                        _demoCamBtnBgs[i].color = (i == activeCam) ? ColBtnActive : ColBtnIdle;
                }
            }
        }

        private void UpdateSimUI()
        {
            bool rosOk = _ros2Unity != null && _ros2Unity.Ok();
            if (_imgRosDot != null) _imgRosDot.color = rosOk ? ColGreen : ColTextMuted;
            if (_txtRosStatus != null) _txtRosStatus.text = rosOk ? "ROS2 OK" : "OFFLINE";

            if (_selfIdentity != null && _txtSimTelemetry != null)
            {
                Vector3 rosPos = ROSCoordinateConverter.UnityToROSPosition(_selfIdentity.transform.position);
                float yawDeg = (_selfDrive != null ? _selfDrive.InstanceYawRad : KinematicOmniDrive.SharedRobotYawRad) * Mathf.Rad2Deg;
                Vector3 rosVel = ROSCoordinateConverter.UnityToROSVelocity(
                    _selfDrive != null ? _selfDrive.InstanceLinearVelocityWorld : KinematicOmniDrive.SharedLinearVelocityWorld);
                float instErr = _selfDrive != null ? _selfDrive.TrackingErrorInstantMps : 0f;
                float rmsErr = _selfDrive != null ? _selfDrive.TrackingErrorRmsMps : 0f;

                _txtSimTelemetry.text =
                    $"位置 (ROS): x={rosPos.x:+0.00;-0.00}m  y={rosPos.y:+0.00;-0.00}m  yaw={yawDeg:+0.0;-0.0}°\n" +
                    $"速度 (ROS): vx={rosVel.x:+0.00;-0.00}  vy={rosVel.y:+0.00;-0.00} m/s\n" +
                    $"追従誤差:   瞬時={instErr:F3}  RMS={rmsErr:F3} m/s\n" +
                    $"最新イベント: {(_match != null ? _match.LatestEventLog : "-")}";
            }

            if (_match != null)
            {
                if (_txtCapBtn != null)
                    _txtCapBtn.text = _match.CapMode == ScoringCapMode.UnlimitedPerTier_Max600 ? "上限: 600pt" : "上限: 350pt";
                if (_txtRndBtn != null)
                    _txtRndBtn.text = _match.RandomizeStorageOnReset ? "ランダム配置: ON" : "ランダム配置: OFF";
            }

            if (_dashboard != null)
            {
                int diffIdx = (int)_dashboard.CurrentAiDifficulty;
                for (int i = 0; i < 3; i++)
                {
                    if (_aiDiffBtnBgs[i] != null)
                        _aiDiffBtnBgs[i].color = (i == diffIdx) ? ColBtnActive : ColBtnIdle;
                }
                if (_txtSimCamLabel != null)
                    _txtSimCamLabel.text = $"カメラ: {_dashboard.CurrentCameraPresetName} [C]";
            }

            for (int i = 0; i < _simRobotRows.Count; i++)
            {
                var row = _simRobotRows[i];
                if (row.Ai == null) continue;
                row.StatusText.text = row.Ai.StatusSummary;
                row.StatText.text = $"完了:{row.Ai.CompletedSets}";
            }

            if (_selfMech != null)
            {
                float liftNorm = Mathf.InverseLerp(_selfMech.MinLiftM, _selfMech.MaxLiftM, _selfMech.CurrentLiftM);
                float reachNorm = Mathf.InverseLerp(_selfMech.MinReachM, _selfMech.MaxReachM, _selfMech.CurrentReachM);
                if (_imgLiftFill != null) _imgLiftFill.fillAmount = liftNorm;
                if (_txtLiftVal != null) _txtLiftVal.text = $"{_selfMech.CurrentLiftM:F2}m";
                if (_imgReachFill != null) _imgReachFill.fillAmount = reachNorm;
                if (_txtReachVal != null) _txtReachVal.text = $"{_selfMech.CurrentReachM:F2}m";

                if (_txtCargoVal != null)
                {
                    string bStr = _selfMech.HeldBucket != null ? "保持中" : "なし";
                    _txtCargoVal.text = $"バケツ: {bStr}  |  ボール: {_selfMech.TotalBallsWithRobot}個 (バケツ内:{_selfMech.CarriedBallsInBucketCount})";
                }

                UpdateSimPromptPill();
            }
        }

        private void UpdateSimPromptPill()
        {
            if (_promptPillBg == null || _txtPromptPill == null) return;

            if (_selfDrive != null && _selfDrive.IsEmergencyStopped)
            {
                _promptPillBg.color = new Color(0.75f, 0.12f, 0.14f, 0.96f);
                _txtPromptPill.color = ColTextMain;
                _txtPromptPill.text = "非常停止中 (E-STOP) — [X] キーで解除";
                return;
            }
            if (_dashboard != null && _dashboard.InNoEntryZone)
            {
                _promptPillBg.color = new Color(0.78f, 0.48f, 0.04f, 0.96f);
                _txtPromptPill.color = ColTextMain;
                _txtPromptPill.text = "警告: 進入禁止ゾーン接触！";
                return;
            }
            if (_selfMech.NearestGrabbableBucket != null)
            {
                _promptPillBg.color = new Color(0.08f, 0.48f, 0.24f, 0.95f);
                _txtPromptPill.color = ColTextMain;
                _txtPromptPill.text = "[F] または [Space] でバケツを把持できます";
                return;
            }
            if (_selfMech.NearestGrabbableBall != null)
            {
                _promptPillBg.color = new Color(0.10f, 0.36f, 0.62f, 0.95f);
                _txtPromptPill.color = ColTextMain;
                _txtPromptPill.text = "[G] キーでボールを回収できます";
                return;
            }
            if (_selfMech.HeldBalls.Count > 0)
            {
                _promptPillBg.color = new Color(0.45f, 0.32f, 0.06f, 0.95f);
                _txtPromptPill.color = ColTextMain;
                _txtPromptPill.text = "[V] キーで保持中のボールをバケツへ投入";
                return;
            }

            _promptPillBg.color = ColPanelCard;
            _txtPromptPill.color = ColTextMuted;
            _txtPromptPill.text = "WASD移動  Q/E旋回  U/J昇降  I/K伸縮  F把持  G回収  V投入";
        }

        // --- UI Factory Helpers ---
        private GameObject CreatePanel(RectTransform parent, string name, Color color,
            Vector2 anchorMin, Vector2 anchorMax, Vector2 anchoredPos, Vector2 sizeDelta)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(parent, false);
            Image img = go.AddComponent<Image>();
            img.sprite = _roundedSprite;
            img.type = Image.Type.Sliced;
            img.color = color;
            RectTransform rt = go.GetComponent<RectTransform>();
            rt.anchorMin = anchorMin;
            rt.anchorMax = anchorMax;
            rt.anchoredPosition = anchoredPos;
            rt.sizeDelta = sizeDelta;
            return go;
        }

        private static Image CreateRectImage(RectTransform parent, string name, Color color,
            Vector2 anchorMin, Vector2 anchorMax, Vector2 anchoredPos, Vector2 sizeDelta)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(parent, false);
            Image img = go.AddComponent<Image>();
            img.color = color;
            RectTransform rt = go.GetComponent<RectTransform>();
            rt.anchorMin = anchorMin;
            rt.anchorMax = anchorMax;
            rt.anchoredPosition = anchoredPos;
            rt.sizeDelta = sizeDelta;
            return img;
        }

        private Text CreateLabel(RectTransform parent, string name, string content, int fontSize, FontStyle style,
            Color color, TextAnchor align, Vector2 anchoredPos, Vector2 sizeDelta, Vector2 anchor)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(parent, false);
            Text txt = go.AddComponent<Text>();
            txt.font = _font;
            txt.text = content;
            txt.fontSize = fontSize;
            txt.fontStyle = style;
            txt.color = color;
            txt.alignment = align;
            txt.horizontalOverflow = HorizontalWrapMode.Overflow;
            txt.verticalOverflow = VerticalWrapMode.Truncate;
            RectTransform rt = go.GetComponent<RectTransform>();
            rt.anchorMin = rt.anchorMax = anchor;
            rt.pivot = anchor;
            rt.anchoredPosition = anchoredPos;
            rt.sizeDelta = sizeDelta;
            return txt;
        }

        private Image CreateButton(RectTransform parent, string name, string label, Vector2 anchoredPos, Vector2 sizeDelta,
            Action onClick)
        {
            return CreateButton(parent, name, label, anchoredPos, sizeDelta, onClick, out _);
        }

        private Image CreateButton(RectTransform parent, string name, string label, Vector2 anchoredPos, Vector2 sizeDelta,
            Action onClick, out Text labelText)
        {
            GameObject go = CreatePanel(parent, name, ColBtnIdle, new Vector2(0.5f, 0.5f), new Vector2(0.5f, 0.5f),
                anchoredPos, sizeDelta);
            Button btn = go.AddComponent<Button>();
            ColorBlock cb = btn.colors;
            cb.normalColor = Color.white;
            cb.highlightedColor = new Color(1.15f, 1.15f, 1.15f, 1f);
            cb.pressedColor = new Color(0.82f, 0.82f, 0.82f, 1f);
            btn.colors = cb;
            if (onClick != null) btn.onClick.AddListener(() => onClick());

            labelText = CreateLabel(go.GetComponent<RectTransform>(), "Label", label, 13, FontStyle.Bold, ColTextMain,
                TextAnchor.MiddleCenter, Vector2.zero, sizeDelta, new Vector2(0.5f, 0.5f));
            return go.GetComponent<Image>();
        }
    }
}
