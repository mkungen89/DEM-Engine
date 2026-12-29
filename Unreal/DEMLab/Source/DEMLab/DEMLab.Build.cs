using UnrealBuildTool;

public class DEMLab : ModuleRules
{
    public DEMLab(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore", "DEMEBridge" });
    }
}
