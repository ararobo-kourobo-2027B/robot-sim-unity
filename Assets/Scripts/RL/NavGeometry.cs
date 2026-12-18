using System;

namespace RobotSim.RL
{
    /// <summary>
    /// Forbidden regions of one team as axis-aligned rectangles in the ROS map frame.
    /// The ray and footprint math is mirrored line for line in ros2/kourobo2027_rl_nav/nav_features.py;
    /// change both together and rerun the parity check.
    /// </summary>
    public sealed class NavGeometry
    {
        public readonly struct Rect2
        {
            public readonly double MinX, MaxX, MinY, MaxY;
            public readonly string Id;

            public Rect2(string id, double minX, double maxX, double minY, double maxY)
            {
                Id = id;
                MinX = minX;
                MaxX = maxX;
                MinY = minY;
                MaxY = maxY;
            }
        }

        private readonly Rect2[] _rects;
        public NavTeam Team { get; }
        public int SignX { get; }
        public int SignY { get; }
        public int Count => _rects.Length;
        public Rect2 this[int index] => _rects[index];

        public NavGeometry(NavSpec spec, NavTeam team)
        {
            Team = team;
            var mirror = spec.Mirror(team);
            SignX = mirror.x;
            SignY = mirror.y;
            _rects = new Rect2[spec.forbidden_rects.Length];
            for (int i = 0; i < _rects.Length; i++)
            {
                NavRect r = spec.forbidden_rects[i];
                double ax = SignX * r.min_x, bx = SignX * r.max_x;
                double ay = SignY * r.min_y, by = SignY * r.max_y;
                _rects[i] = new Rect2(r.id, Math.Min(ax, bx), Math.Max(ax, bx), Math.Min(ay, by), Math.Max(ay, by));
            }
        }

        /// <summary>Distance from (ox, oy) along the map-frame angle to the first forbidden rectangle, capped at maxRange.
        /// Zero when the origin is inside one.</summary>
        public double RayDistance(double ox, double oy, double angle, double maxRange)
        {
            double dx = Math.Cos(angle);
            double dy = Math.Sin(angle);
            double best = maxRange;
            for (int i = 0; i < _rects.Length; i++)
            {
                double t = RayRect(ox, oy, dx, dy, _rects[i]);
                if (t < best) best = t;
            }
            return best;
        }

        /// <summary>
        /// How far the footprint at (x, y, yaw) can translate along the map-frame angle before it touches a forbidden
        /// rectangle, capped at maxRange; zero when it overlaps one. A convex footprint first touches a rectangle when
        /// one of its corners reaches the rectangle or one of the rectangle's corners reaches it, so both sets are cast.
        /// </summary>
        public double FootprintSweep(double x, double y, double yaw, double halfX, double halfY, double angle, double maxRange)
        {
            double dx = Math.Cos(angle), dy = Math.Sin(angle);
            double c = Math.Cos(yaw), s = Math.Sin(yaw);
            // Travel direction reversed and in the footprint frame, for the rectangle corners.
            double ldx = -(c * dx + s * dy), ldy = -(-s * dx + c * dy);
            double best = maxRange;
            for (int i = 0; i < _rects.Length; i++)
            {
                Rect2 r = _rects[i];
                if (RectPenetration(r, x, y, yaw, halfX, halfY, 0.0) > 0.0) return 0.0;
                for (int k = 0; k < 4; k++)
                {
                    double fx = (k & 1) == 0 ? -halfX : halfX;
                    double fy = (k & 2) == 0 ? -halfY : halfY;
                    double t = RayBox(x + c * fx - s * fy, y + s * fx + c * fy, dx, dy, r.MinX, r.MaxX, r.MinY, r.MaxY);
                    if (t < best) best = t;
                    double rx = ((k & 1) == 0 ? r.MinX : r.MaxX) - x;
                    double ry = ((k & 2) == 0 ? r.MinY : r.MaxY) - y;
                    t = RayBox(c * rx + s * ry, -s * rx + c * ry, ldx, ldy, -halfX, halfX, -halfY, halfY);
                    if (t < best) best = t;
                }
            }
            return best;
        }

        private static double RayRect(double ox, double oy, double dx, double dy, in Rect2 r)
            => RayBox(ox, oy, dx, dy, r.MinX, r.MaxX, r.MinY, r.MaxY);

        private static double RayBox(double ox, double oy, double dx, double dy, double minX, double maxX, double minY,
            double maxY)
        {
            if (ox >= minX && ox <= maxX && oy >= minY && oy <= maxY) return 0.0;
            double tNear = double.NegativeInfinity;
            double tFar = double.PositiveInfinity;
            if (!Slab(ox, dx, minX, maxX, ref tNear, ref tFar)) return double.PositiveInfinity;
            if (!Slab(oy, dy, minY, maxY, ref tNear, ref tFar)) return double.PositiveInfinity;
            if (tNear > tFar || tFar < 0.0) return double.PositiveInfinity;
            return Math.Max(tNear, 0.0);
        }

        private static bool Slab(double o, double d, double min, double max, ref double tNear, ref double tFar)
        {
            if (Math.Abs(d) < 1e-12) return o >= min && o <= max;
            double t1 = (min - o) / d;
            double t2 = (max - o) / d;
            if (t1 > t2) (t1, t2) = (t2, t1);
            if (t1 > tNear) tNear = t1;
            if (t2 < tFar) tFar = t2;
            return true;
        }

        /// <summary>
        /// Largest penetration depth of the robot's rectangular footprint into any forbidden rectangle grown by
        /// <paramref name="inflate"/> (separating-axis overlap on the four rectangle axes). Zero or negative when free.
        /// </summary>
        public double FootprintPenetration(double x, double y, double yaw, double halfX, double halfY, double inflate = 0.0)
            => FootprintPenetration(x, y, yaw, halfX, halfY, inflate, out _);

        /// <summary>As above, also giving the index of the rectangle with the deepest penetration.</summary>
        public double FootprintPenetration(double x, double y, double yaw, double halfX, double halfY, double inflate,
            out int worstIndex)
        {
            worstIndex = -1;
            double worst = double.NegativeInfinity;
            for (int i = 0; i < _rects.Length; i++)
            {
                double overlap = RectPenetration(_rects[i], x, y, yaw, halfX, halfY, inflate);
                if (overlap > worst) { worst = overlap; worstIndex = i; }
            }
            return worst;
        }

        /// <summary>Separating-axis overlap of the footprint with one rectangle grown by inflate: the penetration depth
        /// when they overlap, otherwise minus the widest gap along the four rectangle axes (a lower bound of the
        /// distance, exact unless the closest points are two corners).</summary>
        private static double RectPenetration(in Rect2 r, double x, double y, double yaw, double halfX, double halfY,
            double inflate)
        {
            double c = Math.Abs(Math.Cos(yaw));
            double s = Math.Abs(Math.Sin(yaw));
            // Footprint extents projected on the map axes.
            double ex = c * halfX + s * halfY;
            double ey = s * halfX + c * halfY;
            double minX = r.MinX - inflate, maxX = r.MaxX + inflate;
            double minY = r.MinY - inflate, maxY = r.MaxY + inflate;
            // Map axes.
            double overlap = Math.Min(x + ex - minX, maxX - (x - ex));
            overlap = Math.Min(overlap, Math.Min(y + ey - minY, maxY - (y - ey)));
            // Robot axes: project the rectangle's center offset and half sizes. Also when the map axes already
            // separate them: a turned footprint can sit far from a corner yet only millimeters apart along x or y.
            double cy = Math.Cos(yaw), sy = Math.Sin(yaw);
            double rcx = 0.5 * (minX + maxX) - x, rcy = 0.5 * (minY + maxY) - y;
            double rhx = 0.5 * (maxX - minX), rhy = 0.5 * (maxY - minY);
            double along = cy * rcx + sy * rcy;
            double across = -sy * rcx + cy * rcy;
            overlap = Math.Min(overlap, halfX + c * rhx + s * rhy - Math.Abs(along));
            overlap = Math.Min(overlap, halfY + s * rhx + c * rhy - Math.Abs(across));
            return overlap;
        }

        public bool FootprintFree(double x, double y, double yaw, double halfX, double halfY, double margin)
            => FootprintPenetration(x, y, yaw, halfX, halfY, margin) <= 0.0;
    }
}
