using UnrealBuildTool;
using System.IO;

public class DEMEBridge : ModuleRules
{
    public DEMEBridge(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.Add("Projects");
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            foreach (string Library in new[] { "DemeCuda.dll", "DemeHip.dll", "DemeSolver.dll", "DEMERuntimeDataHelper.dll", "DemeChrono.dll", "DemeDrive.dll", "Chrono_core.dll", "Chrono_dem.dll", "ChronoPour.exe", "SolverPour.exe" })
            {
                string Binary = Path.Combine(PluginDirectory, "Binaries", "Win64", Library);
                if (File.Exists(Binary))
                    RuntimeDependencies.Add(Binary, StagedFileType.NonUFS);
            }
        }
        RuntimeDependencies.Add(Path.Combine(PluginDirectory, "LICENSE.md"), StagedFileType.NonUFS);
    }
}
