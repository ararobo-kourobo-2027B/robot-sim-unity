#if UNITY_EDITOR
using System;
using UnityEditor;
using UnityEngine;

namespace RobotSim.Editor
{
    /// <summary>
    /// Physics materials of the Kourobo 2027 field, props and robots, after the materials named in rulebook ver2
    /// (II-⑥ desks and wooden boxes, II-⑦ 90 mm timbers, II-⑧ Lonlium vinyl floor, II-⑨ fence, V balls and buckets).
    /// The rulebook gives no coefficients: the values are textbook estimates for these material pairs.
    ///
    /// Unity keeps one value per collider and combines the two values of a contact. Every material here averages
    /// friction, so each pair gets the mean of its two values (static / dynamic):
    ///   ball on floor 0.60 / 0.50, ball on ball 0.65 / 0.55, ball on bucket 0.53 / 0.44,
    ///   bucket on floor 0.48 / 0.39, bucket on desk top 0.38 / 0.30, bucket on wood 0.45 / 0.36,
    ///   bucket on bucket 0.40 / 0.32, robot frame on bucket 0.40 / 0.32.
    /// Restitution: the inflated ball does the deforming in its impacts, so it takes the larger value (Maximum) and
    /// bounces with its own 0.65 from any hard surface. Hard pairs average 0.15-0.30. PhysX ignores restitution below
    /// Physics.bounceThreshold (2 m/s, a 0.2 m drop), so slow contacts do not bounce.
    /// The omni wheels are not a material here: KinematicOmniDrive gives each robot collider that has no material
    /// (only OmniWheelContact) its low rolling friction, with the Minimum combine, which overrides Average.
    /// </summary>
    public static class Kourobo2027PhysicsMaterials
    {
        public const string Folder = "Assets/PhysicsMaterials";
        // Unity 6 still imports PhysicsMaterial assets by the old extension; ".physicsMaterial" becomes a DefaultAsset.
        public const string Extension = ".physicMaterial";

        public enum Surface
        {
            /// <summary>Lonlium vinyl floor sheet (PVC with a no-wax coat), taped with curing tape (II-⑧).</summary>
            Floor,
            /// <summary>Bare 90 mm timbers (II-⑦), the 600 mm wooden huts (II-⑥) and the 150 mm L-shaped fence (II-⑨).</summary>
            Wood,
            /// <summary>KOKUYO SSD-N6BG-P school desk: laminate top on a painted steel frame (II-⑥). One mesh holds both.</summary>
            Desk,
            /// <summary>Entec PO-24A clear polycarbonate bucket (V).</summary>
            Bucket,
            /// <summary>Ikeda Kogyo Friend Ball No. 8: soft PVC playground ball inflated to 200 mm (V).</summary>
            Ball,
            /// <summary>Robot frame and mechanisms (aluminium and resin), everything but the wheels.</summary>
            Robot
        }

        private readonly struct Spec
        {
            public readonly string Name;
            public readonly float StaticFriction;
            public readonly float DynamicFriction;
            public readonly float Bounciness;
            public readonly PhysicsMaterialCombine FrictionCombine;
            public readonly PhysicsMaterialCombine BounceCombine;

            public Spec(string name, float staticFriction, float dynamicFriction, float bounciness,
                PhysicsMaterialCombine bounceCombine = PhysicsMaterialCombine.Average)
            {
                Name = name;
                StaticFriction = staticFriction;
                DynamicFriction = dynamicFriction;
                Bounciness = bounciness;
                FrictionCombine = PhysicsMaterialCombine.Average;
                BounceCombine = bounceCombine;
            }

            public bool Matches(PhysicsMaterial m) =>
                m.name == Name && m.staticFriction == StaticFriction && m.dynamicFriction == DynamicFriction &&
                m.bounciness == Bounciness && m.frictionCombine == FrictionCombine && m.bounceCombine == BounceCombine;

            public void ApplyTo(PhysicsMaterial m)
            {
                m.name = Name;
                m.staticFriction = StaticFriction;
                m.dynamicFriction = DynamicFriction;
                m.bounciness = Bounciness;
                m.frictionCombine = FrictionCombine;
                m.bounceCombine = BounceCombine;
            }
        }

        private static Spec SpecOf(Surface surface)
        {
            switch (surface)
            {
                case Surface.Floor: return new Spec("FieldFloorVinyl", 0.55f, 0.45f, 0.30f);
                case Surface.Wood: return new Spec("FieldWood", 0.50f, 0.40f, 0.35f);
                case Surface.Desk: return new Spec("FieldDesk", 0.35f, 0.28f, 0.35f);
                case Surface.Bucket: return new Spec("BucketPolycarbonate", 0.40f, 0.32f, 0.25f);
                case Surface.Ball: return new Spec("BallSoftPVC", 0.65f, 0.55f, 0.65f, PhysicsMaterialCombine.Maximum);
                case Surface.Robot: return new Spec("RobotFrame", 0.40f, 0.32f, 0.15f);
                default: throw new ArgumentOutOfRangeException(nameof(surface), surface, null);
            }
        }

        public static string AssetPath(Surface surface) => $"{Folder}/{SpecOf(surface).Name}{Extension}";

        /// <summary>
        /// The material asset of <paramref name="surface"/>. It is created if missing, and its values are reset to the
        /// table above if they differ, so the code stays the one place that defines them.
        /// </summary>
        public static PhysicsMaterial Get(Surface surface)
        {
            Spec spec = SpecOf(surface);
            string path = AssetPath(surface);
            var material = AssetDatabase.LoadAssetAtPath<PhysicsMaterial>(path);
            if (material == null)
            {
                // Overwriting would orphan every collider that references the file.
                if (AssetDatabase.LoadMainAssetAtPath(path) != null)
                    throw new InvalidOperationException($"{path} exists but does not load as a PhysicsMaterial");
                if (!AssetDatabase.IsValidFolder(Folder))
                    AssetDatabase.CreateFolder("Assets", Folder.Substring("Assets/".Length));
                material = new PhysicsMaterial(spec.Name);
                spec.ApplyTo(material);
                AssetDatabase.CreateAsset(material, path);
            }
            else if (!spec.Matches(material))
            {
                spec.ApplyTo(material);
                EditorUtility.SetDirty(material);
                AssetDatabase.SaveAssetIfDirty(material);
            }
            return material;
        }

        /// <summary>The surface of one mesh of the field FBX, from its top-level group and name.</summary>
        public static Surface FieldSurface(Transform part, Transform fieldInstance)
        {
            Transform group = part;
            while (group.parent != null && group.parent != fieldInstance) group = group.parent;
            if (group.parent != fieldInstance)
                throw new InvalidOperationException($"'{part.name}' is not part of the field model '{fieldInstance.name}'");

            switch (group.name)
            {
                case "Floor": return Surface.Floor;
                case "Fence":
                case "Timber": return Surface.Wood;
                case "Mountain":
                    if (part.name.StartsWith("Desk_", StringComparison.Ordinal)) return Surface.Desk;
                    if (part.name.StartsWith("Hut_", StringComparison.Ordinal)) return Surface.Wood;
                    break;
            }
            throw new InvalidOperationException(
                $"No physics material for field part '{group.name}/{part.name}': add it to {nameof(Kourobo2027PhysicsMaterials)}.{nameof(FieldSurface)}");
        }
    }
}
#endif
