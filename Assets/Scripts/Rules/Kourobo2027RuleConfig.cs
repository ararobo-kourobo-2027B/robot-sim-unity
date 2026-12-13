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

        public Vector2 Center => new Vector2(0.5f * (min_x + max_x), 0.5f * (min_y + max_y));
    }

    /// <summary>
    /// Rulebook constants and zone definitions loaded from config/kourobo2027_map.json.
    /// </summary>
    public sealed class Kourobo2027RuleConfig
    {
        public const float SettingDurationSec = 60f;
        public const float MatchDurationSec = 180f;
        public const int BucketBasePoints = 1;
        public const int BallBasePoints = 2;
        public const int ExchangeMultiplier = 5;

        public RosBounds2D FenceInnerBounds = new RosBounds2D { min_x = -3.27f, max_x = 3.27f, min_y = -3.32f, max_y = 3.32f };
        public RosBounds2D SummitBounds = new RosBounds2D { min_x = -0.708f, max_x = 0.708f, min_y = -0.465f, max_y = 0.465f };
        public float SummitHeightM = 1.520f;
        public RosBounds2D HutBounds = new RosBounds2D { min_x = -1.648f, max_x = 1.648f, min_y = -0.425f, max_y = 0.425f };
        public float HutHeightM = 0.600f;

        public RosBounds2D NoEntryTag1 = new RosBounds2D { min_x = -0.648f, max_x = 0.648f, min_y = -0.925f, max_y = -0.465f };
        public RosBounds2D NoEntryTag2 = new RosBounds2D { min_x = -0.648f, max_x = 0.648f, min_y = 0.465f, max_y = 0.925f };

        public RosBounds2D ExchangeTag1 = new RosBounds2D { min_x = -0.45f, max_x = 0.45f, min_y = -3.30f, max_y = -2.50f };
        public RosBounds2D ExchangeTag2 = new RosBounds2D { min_x = -0.45f, max_x = 0.45f, min_y = 2.50f, max_y = 3.30f };

        public Dictionary<string, RosBounds2D> StartZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, Vector4> StartSpawns = new Dictionary<string, Vector4>();
        public Dictionary<string, RosBounds2D> TrailheadZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, RosBounds2D> StorageZones = new Dictionary<string, RosBounds2D>();
        public Dictionary<string, RosBounds2D> TeamAreas = new Dictionary<string, RosBounds2D>();

        [Serializable] private class MapFileDto { public FieldDto field; public MountainDto mountain; public ZonesDto zones; }
        [Serializable] private class FieldDto { public RosBounds2D fence_inner_bounds_ros; }
        [Serializable] private class MountainDto { public TierDto summit; public TierDto hut; }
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
            StartZones["start_tag1_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.25f, min_y = -3.30f, max_y = -2.30f };
            StartZones["start_tag1_right"] = new RosBounds2D { min_x = 2.25f, max_x = 3.25f, min_y = -3.30f, max_y = -2.30f };
            StartZones["start_tag2_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.25f, min_y = 2.30f, max_y = 3.30f };
            StartZones["start_tag2_right"] = new RosBounds2D { min_x = 2.25f, max_x = 3.25f, min_y = 2.30f, max_y = 3.30f };

            StartSpawns["start_tag1_left"] = new Vector4(-2.75f, -2.80f, 0f, 1.5708f);
            StartSpawns["start_tag1_right"] = new Vector4(2.75f, -2.80f, 0f, 1.5708f);
            StartSpawns["start_tag2_left"] = new Vector4(-2.75f, 2.80f, 0f, -1.5708f);
            StartSpawns["start_tag2_right"] = new Vector4(2.75f, 2.80f, 0f, -1.5708f);

            TrailheadZones["trailhead_tag1_left"] = new RosBounds2D { min_x = -1.95f, max_x = 0.0f, min_y = -1.35f, max_y = 0.0f };
            TrailheadZones["trailhead_tag1_right"] = new RosBounds2D { min_x = 0.0f, max_x = 1.95f, min_y = -1.35f, max_y = 0.0f };
            TrailheadZones["trailhead_tag2_left"] = new RosBounds2D { min_x = -1.95f, max_x = 0.0f, min_y = 0.0f, max_y = 1.35f };
            TrailheadZones["trailhead_tag2_right"] = new RosBounds2D { min_x = 0.0f, max_x = 1.95f, min_y = 0.0f, max_y = 1.35f };

            StorageZones["storage_tag1_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.65f, min_y = -2.25f, max_y = -0.05f };
            StorageZones["storage_tag1_right"] = new RosBounds2D { min_x = 2.65f, max_x = 3.25f, min_y = -2.25f, max_y = -0.05f };
            StorageZones["storage_tag2_left"] = new RosBounds2D { min_x = -3.25f, max_x = -2.65f, min_y = 0.05f, max_y = 2.25f };
            StorageZones["storage_tag2_right"] = new RosBounds2D { min_x = 2.65f, max_x = 3.25f, min_y = 0.05f, max_y = 2.25f };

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

        public RosBounds2D GetStartZone(TagTeam tag, FieldSide side)
        {
            string key = "start_" + TeamKey(tag, side);
            return StartZones.TryGetValue(key, out var b) ? b : default;
        }

        public Vector4 GetSpawnRos(TagTeam tag, FieldSide side)
        {
            string key = "start_" + TeamKey(tag, side);
            return StartSpawns.TryGetValue(key, out var s) ? s : new Vector4(-2.75f, -2.80f, 0f, 1.5708f);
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
