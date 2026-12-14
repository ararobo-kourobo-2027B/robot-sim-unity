using UnityEngine;

namespace RobotSim.Core
{
    /// <summary>
    /// Points ros2cs at the plugin folder as soon as scripts load. ROS 2 message types
    /// load their native type support on first use; without this they could only be used
    /// after ROS2ForUnity had started (which sets the same path), unless Unity was launched
    /// with that folder on LD_LIBRARY_PATH. Edit Mode checks and components that build a
    /// message before ROS 2 starts rely on it.
    /// </summary>
    internal static class Ros2NativeLibraryPath
    {
#if UNITY_EDITOR
        [UnityEditor.InitializeOnLoadMethod]
#endif
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void Apply()
        {
            // Windows and Android find the libraries their own way (PATH, the APK).
            if (Application.platform != RuntimePlatform.LinuxEditor &&
                Application.platform != RuntimePlatform.LinuxPlayer) return;
            if (string.IsNullOrEmpty(ROS2.GlobalVariables.absolutePath))
                ROS2.GlobalVariables.absolutePath = ROS2.ROS2ForUnity.GetPluginPath() + "/";
        }
    }
}
