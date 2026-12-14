using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace RobotSim.Rules
{
    public enum TagTeam
    {
        Tag1 = 1,
        Tag2 = 2
    }

    public enum FieldSide
    {
        Left = 0,
        Right = 1
    }

    public enum MountainTier
    {
        None = 0,
        Trailhead = 1,
        Hut = 2,
        Summit = 4
    }

    /// <summary>Team color. Tag1 left and Tag2 right are red, the other two blue (point-symmetric field drawing).</summary>
    public enum TeamColor
    {
        Red = 0,
        Blue = 1
    }

    public enum ScoringCapMode
    {
        UnlimitedPerTier_Max600 = 0,
        OneSetPerTier_Max350 = 1
    }

    public enum MatchPhase
    {
        Setting = 0,
        Running = 1,
        Finished = 2
    }

    [Serializable]
    public struct RosBounds2D
    {
        public float min_x;
        public float max_x;
        public float min_y;
        public float max_y;

        public bool Contains(float rx, float ry)
        {
            return rx >= min_x && rx <= max_x && ry >= min_y && ry <= max_y;
        }

        public bool Overlaps(float aMinX, float aMaxX, float aMinY, float aMaxY)
        {
            return aMaxX >= min_x && aMinX <= max_x && aMaxY >= min_y && aMinY <= max_y;
        }

        public bool IsValid => max_x > min_x && max_y > min_y;

        public RosBounds2D Union(RosBounds2D other)
        {
            if (!other.IsValid) return this;
            if (!IsValid) return other;
            return new RosBounds2D
            {
                min_x = Mathf.Min(min_x, other.min_x),
                max_x = Mathf.Max(max_x, other.max_x),
                min_y = Mathf.Min(min_y, other.min_y),
                max_y = Mathf.Max(max_y, other.max_y)
            };
        }

        public Vector2 Center => new Vector2(0.5f * (min_x + max_x), 0.5f * (min_y + max_y));
    }

    /// <summary>
    /// Rulebook constants and zone definitions loaded from config/kourobo2027_map.json.
    /// The fallback values are the official field drawing ver2 (2026-12-13; same dimensions as ver1) in the ROS map frame.
    /// </summary>
    public sealed class Kourobo2027RuleConfig
    {
        public const float SettingDurationSec = 60f;
        public const float MatchDurationSec = 180f;
        public const int BucketBasePoints = 1;
        public const int BallBasePoints = 2;
        public const int ExchangeMultiplier = 5;

        public RosBounds2D FenceInnerBounds = new RosBounds2D { min_x = -3.27f, max_x = 3.27f, min_y = -3.32f, max_y = 3.32f };
        // Four 648x425 desks per level (1296x850, H1520); each team's side of the summit is one desk.
        public RosBounds2D SummitBounds = new RosBounds2D { min_x = -0.648f, max_x = 0.648f, min_y = -0.425f, max_y = 0.425f };
        public float SummitHeightM = 1.520f;
        // The 1000 mm huts sit at |x| 0.648..1.648; the bounds include the summit footprint.
        public RosBounds2D HutBounds = new RosBounds2D { min_x = -1.648f, max_x = 1.648f, min_y = -0.425f, max_y = 0.425f };
        public float HutHeightM = 0.600f;
        // The summit is two levels of 648x425x760 desks: the lower desk top (760 mm) is not a scoring surface and
        // robots must not go under it (ver2 III-2 *4, III-6-1 k).
        public float LowerDeskTopM = 0.760f;
        // Mt. Fuji (summit, huts and trailheads). It has no front-back boundary between the tags (II-1, II-6), but
        // its left-right halves are split at the desk seam x = 0 (ver2).
        public RosBounds2D MountainSharedBounds = new RosBounds2D { min_x = -2.86f, max_x = 2.86f, min_y = -0.425f, max_y = 0.425f };

        // No-entry zones (1116x410) inside the 90 mm timber frames (II-7). Robots may enter only the airspace of the
        // own team's part of the own tag's zone, frame included; touching the floor, or the top or inner face of the
        // frame, is a forced retry.
        public RosBounds2D NoEntryTag1 = new RosBounds2D { min_x = -0.558f, max_x = 0.558f, min_y = -0.835f, max_y = -0.425f };
        public RosBounds2D NoEntryTag2 = new RosBounds2D { min_x = -0.558f, max_x = 0.558f, min_y = 0.425f, max_y = 0.835f };
        public RosBounds2D NoEntryFrameTag1 = new RosBounds2D { min_x = -0.648f, max_x = 0.648f, min_y = -0.925f, max_y = -0.425f };
        public RosBounds2D NoEntryFrameTag2 = new RosBounds2D { min_x = -0.648f, max_x = 0.648f, min_y = 0.425f, max_y = 0.925f };
        // 90 mm timber on the tagmate boundary between the frame and the exchange zone (II-1). Its own-side face may be
        // touched and its airspace entered; its top and the tagmate-side face may not.
        public RosBounds2D DividerTag1 = new RosBounds2D { min_x = -0.045f, max_x = 0.045f, min_y = -2.10f, max_y = -0.925f };
        public RosBounds2D DividerTag2 = new RosBounds2D { min_x = -0.045f, max_x = 0.045f, min_y = 0.925f, max_y = 2.10f };
        public float TimberHeightM = 0.090f;

        public RosBounds2D ExchangeTag1 = new RosBounds2D { min_x = -0.45f, max_x = 0.45f, min_y = -3.30f, max_y = -2.10f };
        public RosBounds2D ExchangeTag2 = new RosBounds2D { min_x = -0.45f, max_x = 0.45f, min_y = 2.10f, max_y = 3.30f };

        public Dictionary<string, RosBounds2D> StartZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, Vector4> StartSpawns = new Dictionary<string, Vector4>();
        public Dictionary<string, RosBounds2D> TrailheadZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, RosBounds2D> StorageZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, RosBounds2D> TeamAreas = new Dictionary<string, RosBounds2D>();

        [Serializable] private class MapFileDto { public FieldDto field; public MountainDto mountain; public ZonesDto zones; public ObstacleDto[] obstacles; }
        [Serializable] private class FieldDto { public RosBounds2D fence_inner_bounds_ros; }
        [Serializable] private class MountainDto { public TierDto summit; public TierDto hut; public RosBounds2D shared_bounds_ros; }
        [Serializable] private class ObstacleDto { public string id; public RosBounds2D bounds_ros; public float height_m; }
        [Serializable] private class TierDto { public RosBounds2D bounds_ros; public float height_m; }
        [Serializable] private class ZonesDto
        {
            public ZoneItemDto[] no_entry_zones;
            public ZoneItemDto[] exchange_zones;
            public ZoneItemDto[] start_zones;
            public ZoneItemDto[] trailhead_zones;
            public ZoneItemDto[] object_storage_zones;
            public ZoneItemDto[] team_areas;
        }
        [Serializable] private class ZoneItemDto
        {
            public string id;
            public string tag;
            public string side;
            public RosBounds2D bounds_ros;
            public float[] spawn_ros;
        }

        public static Kourobo2027RuleConfig LoadDefault()
        {
            var cfg = new Kourobo2027RuleConfig();
            cfg.PopulateFallbackZones();

            string path = Path.Combine(Directory.GetCurrentDirectory(), "config", "kourobo2027_map.json");
            if (!File.Exists(path)) return cfg;

            try
            {
                var dto = JsonUtility.FromJson<MapFileDto>(File.ReadAllText(path));
                if (dto == null) return cfg;

                if (dto.field != null && dto.field.fence_inner_bounds_ros.max_x > 0f)
                    cfg.FenceInnerBounds = dto.field.fence_inner_bounds_ros;

                if (dto.mountain != null)
                {
                    if (dto.mountain.summit != null)
                    {
                        cfg.SummitBounds = dto.mountain.summit.bounds_ros;
                        cfg.SummitHeightM = dto.mountain.summit.height_m;
                    }
                    if (dto.mountain.hut != null)
                    {
                        cfg.HutBounds = dto.mountain.hut.bounds_ros;
                        cfg.HutHeightM = dto.mountain.hut.height_m;
                    }
                }

                if (dto.zones != null)
                {
                    if (dto.zones.no_entry_zones != null)
                    {
                        foreach (var z in dto.zones.no_entry_zones)
                        {
                            if (z.id == "no_entry_tag1") cfg.NoEntryTag1 = z.bounds_ros;
                            else if (z.id == "no_entry_tag2") cfg.NoEntryTag2 = z.bounds_ros;
                        }
                    }
                    if (dto.zones.exchange_zones != null)
                    {
                        foreach (var z in dto.zones.exchange_zones)
                        {
                            if (z.id == "exchange_tag1" || z.tag == "tag1") cfg.ExchangeTag1 = z.bounds_ros;
                            else if (z.id == "exchange_tag2" || z.tag == "tag2") cfg.ExchangeTag2 = z.bounds_ros;
                        }
                    }
                    LoadZoneList(dto.zones.start_zones, cfg.StartZones, cfg.StartSpawns);
                    LoadZoneList(dto.zones.trailhead_zones, cfg.TrailheadZones, null);
                    LoadZoneList(dto.zones.object_storage_zones, cfg.StorageZones, null);
                    LoadZoneList(dto.zones.team_areas, cfg.TeamAreas, null);
                }

                if (dto.obstacles != null)
                {
                    foreach (var o in dto.obstacles)
                    {
                        if (o == null || !o.bounds_ros.IsValid) continue;
                        if (o.id == "no_entry_frame_tag1") cfg.NoEntryFrameTag1 = o.bounds_ros;
                        else if (o.id == "no_entry_frame_tag2") cfg.NoEntryFrameTag2 = o.bounds_ros;
                        else if (o.id == "center_divider_tag1") cfg.DividerTag1 = o.bounds_ros;
                        else if (o.id == "center_divider_tag2") cfg.DividerTag2 = o.bounds_ros;
                        else continue;
                        if (o.height_m > 0f) cfg.TimberHeightM = o.height_m;
                    }
                }

                // Older map files have no shared bounds: Mt. Fuji is the summit, the huts and the trailheads together.
                if (dto.mountain != null && dto.mountain.shared_bounds_ros.IsValid)
                {
                    cfg.MountainSharedBounds = dto.mountain.shared_bounds_ros;
                }
                else
                {
                    RosBounds2D shared = cfg.SummitBounds.Union(cfg.HutBounds);
                    foreach (var trail in cfg.TrailheadZones.Values) shared = shared.Union(trail);
                    cfg.MountainSharedBounds = shared;
                }
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[Kourobo2027RuleConfig] Failed to parse {path}, using fallback bounds: {ex.Message}");
            }

            return cfg;
        }

        private static void LoadZoneList(ZoneItemDto[] items, Dictionary<string, RosBounds2D> dict, Dictionary<string, Vector4> spawns)
        {
            if (items == null) return;
            foreach (var item in items)
            {
                if (string.IsNullOrEmpty(item.id)) continue;
                dict[item.id] = item.bounds_ros;
                if (spawns != null && item.spawn_ros != null && item.spawn_ros.Length >= 4)
                {
                    spawns[item.id] = new Vector4(item.spawn_ros[0], item.spawn_ros[1], item.spawn_ros[2], item.spawn_ros[3]);
                }
            }
        }

        private void PopulateFallbackZones()
        {
            // Start zones 900x900 in the corners
            StartZones["start_tag1_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.35f, min_y = -3.30f, max_y = -2.40f };
            StartZones["start_tag1_right"] = new RosBounds2D { min_x = 2.35f, max_x = 3.25f, min_y = -3.30f, max_y = -2.40f };
            StartZones["start_tag2_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.35f, min_y = 2.40f, max_y = 3.30f };
            StartZones["start_tag2_right"] = new RosBounds2D { min_x = 2.35f, max_x = 3.25f, min_y = 2.40f, max_y = 3.30f };

            StartSpawns["start_tag1_left"] = new Vector4(-2.80f, -2.85f, 0f, 1.5708f);
            StartSpawns["start_tag1_right"] = new Vector4(2.80f, -2.85f, 0f, 1.5708f);
            StartSpawns["start_tag2_left"] = new Vector4(-2.80f, 2.85f, 0f, -1.5708f);
            StartSpawns["start_tag2_right"] = new Vector4(2.80f, 2.85f, 0f, -1.5708f);

            // Trailhead floor from the hut to the storage tape, split into each team's side
            TrailheadZones["trailhead_tag1_left"] = new RosBounds2D { min_x = -2.86f, max_x = -1.648f, min_y = -0.425f, max_y = 0.0f };
            TrailheadZones["trailhead_tag1_right"] = new RosBounds2D { min_x = 1.648f, max_x = 2.86f, min_y = -0.425f, max_y = 0.0f };
            TrailheadZones["trailhead_tag2_left"] = new RosBounds2D { min_x = -2.86f, max_x = -1.648f, min_y = 0.0f, max_y = 0.425f };
            TrailheadZones["trailhead_tag2_right"] = new RosBounds2D { min_x = 1.648f, max_x = 2.86f, min_y = 0.0f, max_y = 0.425f };

            // Object storage 350x2400 along the side fences, from the tag boundary
            StorageZones["storage_tag1_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.90f, min_y = -2.40f, max_y = 0.0f };
            StorageZones["storage_tag1_right"] = new RosBounds2D { min_x = 2.90f, max_x = 3.25f, min_y = -2.40f, max_y = 0.0f };
            StorageZones["storage_tag2_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.90f, min_y = 0.0f, max_y = 2.40f };
            StorageZones["storage_tag2_right"] = new RosBounds2D { min_x = 2.90f, max_x = 3.25f, min_y = 0.0f, max_y = 2.40f };

            TeamAreas["tag1_left"] = new RosBounds2D { min_x = -3.27f, max_x = 0.0f, min_y = -3.32f, max_y = 0.0f };
            TeamAreas["tag1_right"] = new RosBounds2D { min_x = 0.0f, max_x = 3.27f, min_y = -3.32f, max_y = 0.0f };
            TeamAreas["tag2_left"] = new RosBounds2D { min_x = -3.27f, max_x = 0.0f, min_y = 0.0f, max_y = 3.32f };
            TeamAreas["tag2_right"] = new RosBounds2D { min_x = 0.0f, max_x = 3.27f, min_y = 0.0f, max_y = 3.32f };
        }

        public static string TeamKey(TagTeam tag, FieldSide side)
        {
            string t = tag == TagTeam.Tag1 ? "tag1" : "tag2";
            string s = side == FieldSide.Left ? "left" : "right";
            return $"{t}_{s}";
        }

        public RosBounds2D GetExchangeZone(TagTeam tag) => tag == TagTeam.Tag1 ? ExchangeTag1 : ExchangeTag2;

        public RosBounds2D GetNoEntryZone(TagTeam tag) => tag == TagTeam.Tag1 ? NoEntryTag1 : NoEntryTag2;

        public RosBounds2D GetNoEntryFrame(TagTeam tag) => tag == TagTeam.Tag1 ? NoEntryFrameTag1 : NoEntryFrameTag2;

        public RosBounds2D GetDivider(TagTeam tag) => tag == TagTeam.Tag1 ? DividerTag1 : DividerTag2;

        /// <summary>The team's half of the field, split at x = 0 (the desk seam on Mt. Fuji).</summary>
        public static FieldSide SideOfX(float rosX) => rosX <= 0f ? FieldSide.Left : FieldSide.Right;

        private List<RosBounds2D> _timberFootprints;

        /// <summary>
        /// Footprints of the 90 mm timbers of both tags: the tagmate-boundary timbers and the three sides of each
        /// no-entry frame (the frame is open toward the summit). All are <see cref="TimberHeightM"/> high.
        /// </summary>
        public IReadOnlyList<RosBounds2D> TimberFootprints => _timberFootprints ??= BuildTimberFootprints();

        private List<RosBounds2D> BuildTimberFootprints()
        {
            var list = new List<RosBounds2D>(8);
            foreach (TagTeam tag in new[] { TagTeam.Tag1, TagTeam.Tag2 })
            {
                RosBounds2D outer = GetNoEntryFrame(tag);
                RosBounds2D inner = GetNoEntryZone(tag);
                list.Add(GetDivider(tag));
                if (tag == TagTeam.Tag1)
                {
                    list.Add(new RosBounds2D { min_x = outer.min_x, max_x = outer.max_x, min_y = outer.min_y, max_y = inner.min_y });
                    list.Add(new RosBounds2D { min_x = outer.min_x, max_x = inner.min_x, min_y = inner.min_y, max_y = outer.max_y });
                    list.Add(new RosBounds2D { min_x = inner.max_x, max_x = outer.max_x, min_y = inner.min_y, max_y = outer.max_y });
                }
                else
                {
                    list.Add(new RosBounds2D { min_x = outer.min_x, max_x = outer.max_x, min_y = inner.max_y, max_y = outer.max_y });
                    list.Add(new RosBounds2D { min_x = outer.min_x, max_x = inner.min_x, min_y = outer.min_y, max_y = inner.max_y });
                    list.Add(new RosBounds2D { min_x = inner.max_x, max_x = outer.max_x, min_y = outer.min_y, max_y = inner.max_y });
                }
            }
            return list;
        }

        /// <summary>The 1000 mm hut box on one side of the summit (its top is a scoring surface; the summit is not).</summary>
        public RosBounds2D GetHutBox(FieldSide side)
        {
            return side == FieldSide.Left
                ? new RosBounds2D { min_x = HutBounds.min_x, max_x = SummitBounds.min_x, min_y = HutBounds.min_y, max_y = HutBounds.max_y }
                : new RosBounds2D { min_x = SummitBounds.max_x, max_x = HutBounds.max_x, min_y = HutBounds.min_y, max_y = HutBounds.max_y };
        }

        /// <summary>
        /// The whole trailhead floor on one side of Mt. Fuji. Since ver2 there is no front-back boundary on Mt. Fuji,
        /// so a team may place on both tags' halves of its side.
        /// </summary>
        public RosBounds2D GetTrailheadFloor(FieldSide side)
        {
            return GetTrailheadZone(TagTeam.Tag1, side).Union(GetTrailheadZone(TagTeam.Tag2, side));
        }

        public static TeamColor GetTeamColor(TagTeam tag, FieldSide side)
        {
            return (tag == TagTeam.Tag1) == (side == FieldSide.Left) ? TeamColor.Red : TeamColor.Blue;
        }

        public RosBounds2D GetStartZone(TagTeam tag, FieldSide side)
        {
            string key = "start_" + TeamKey(tag, side);
            return StartZones.TryGetValue(key, out var b) ? b : default;
        }

        public Vector4 GetSpawnRos(TagTeam tag, FieldSide side)
        {
            string key = "start_" + TeamKey(tag, side);
            return StartSpawns.TryGetValue(key, out var s) ? s : new Vector4(-2.80f, -2.85f, 0f, 1.5708f);
        }

        public RosBounds2D GetStorageZone(TagTeam tag, FieldSide side)
        {
            string key = "storage_" + TeamKey(tag, side);
            return StorageZones.TryGetValue(key, out var b) ? b : default;
        }

        public RosBounds2D GetTrailheadZone(TagTeam tag, FieldSide side)
        {
            string key = "trailhead_" + TeamKey(tag, side);
            return TrailheadZones.TryGetValue(key, out var b) ? b : default;
        }
    }
}
