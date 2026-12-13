using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace RobotSim.Sensors
{
    /// <summary>
    /// Rasterizes scene meshes into a sensor render target with one replacement material,
    /// outside any camera, so depth sensors work the same in every render pipeline
    /// (URP has no Camera.RenderWithShader). Visibility follows a camera's: enabled mesh
    /// renderers on active objects in loaded scenes or created with HideFlags.DontSave,
    /// on the given layers, inside the view frustum. DrawRenderer keeps each renderer's
    /// MaterialPropertyBlock (Mid360Surface optics), skinning and static batching.
    /// </summary>
    public sealed class SensorDepthRenderer : IDisposable
    {
        private readonly CommandBuffer _commands;
        private readonly List<Renderer> _renderers = new List<Renderer>();
        private readonly List<Material> _materials = new List<Material>();
        private readonly Plane[] _planes = new Plane[6];

        public SensorDepthRenderer(string name)
        {
            _commands = new CommandBuffer { name = name };
        }

        /// <summary>Unity camera view matrix (camera looks along -Z) for a sensor pose.</summary>
        public static Matrix4x4 ViewMatrix(Vector3 position, Quaternion rotation) =>
            Matrix4x4.Scale(new Vector3(1, 1, -1)) * Matrix4x4.TRS(position, rotation, Vector3.one).inverse;

        /// <summary>Gathers the renderers a camera with this culling mask would draw. Call once per capture.</summary>
        public void CollectRenderers(int layerMask)
        {
            _renderers.Clear();
            foreach (var renderer in Resources.FindObjectsOfTypeAll<Renderer>())
                if (IsDrawable(renderer, layerMask)) _renderers.Add(renderer);
        }

        /// <summary>
        /// Clears the target to zero and draws the collected renderers with the material's first pass.
        /// Unity converts the projection for the target, as it does for a camera rendering into a texture.
        /// </summary>
        public void Render(RenderTexture target, Material material, Matrix4x4 view, Matrix4x4 projection)
        {
            GeometryUtility.CalculateFrustumPlanes(projection * view, _planes);
            _commands.Clear();
            _commands.SetRenderTarget(target);
            _commands.ClearRenderTarget(true, true, Color.clear);
            _commands.SetViewProjectionMatrices(view, projection);
            foreach (var renderer in _renderers)
            {
                if (renderer == null || !GeometryUtility.TestPlanesAABB(_planes, renderer.bounds)) continue;
                int submeshes = SubmeshCount(renderer);
                for (int submesh = 0; submesh < submeshes; submesh++)
                    _commands.DrawRenderer(renderer, material, submesh, 0);
            }
            Graphics.ExecuteCommandBuffer(_commands);
        }

        public void Dispose()
        {
            _commands.Release();
            _renderers.Clear();
        }

        private static bool IsDrawable(Renderer renderer, int layerMask)
        {
            if (renderer == null || !renderer.enabled || renderer.forceRenderingOff ||
                renderer.shadowCastingMode == ShadowCastingMode.ShadowsOnly) return false;
            // Lines, trails, particles and sprites are not physical sensor surfaces.
            if (!(renderer is MeshRenderer) && !(renderer is SkinnedMeshRenderer)) return false;
            GameObject obj = renderer.gameObject;
            if (!obj.activeInHierarchy || (layerMask & (1 << obj.layer)) == 0) return false;
            if (MeshOf(renderer) == null) return false;
            var scene = obj.scene;
            if (scene.IsValid())
            {
#if UNITY_EDITOR
                // Prefab stage and inspector previews are not part of the simulated world.
                if (UnityEditor.SceneManagement.EditorSceneManager.IsPreviewScene(scene)) return false;
#endif
                return scene.isLoaded;
            }
#if UNITY_EDITOR
            if (UnityEditor.EditorUtility.IsPersistent(obj)) return false; // Prefab and model assets.
#endif
            // Objects created with HideFlags.DontSave belong to no scene, yet cameras draw them.
            return (obj.hideFlags & HideFlags.DontSave) != 0;
        }

        private static Mesh MeshOf(Renderer renderer)
        {
            if (renderer is SkinnedMeshRenderer skin) return skin.sharedMesh;
            return renderer.TryGetComponent(out MeshFilter filter) ? filter.sharedMesh : null;
        }

        // A camera draws one submesh per material slot, up to the mesh's submesh count.
        private int SubmeshCount(Renderer renderer)
        {
            renderer.GetSharedMaterials(_materials);
            int slots = _materials.Count;
            _materials.Clear();
            if (renderer.isPartOfStaticBatch) return slots;
            Mesh mesh = MeshOf(renderer);
            return mesh == null ? 0 : Mathf.Min(slots, mesh.subMeshCount);
        }
    }
}
