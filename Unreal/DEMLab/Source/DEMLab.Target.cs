using UnrealBuildTool;

public class DEMLabTarget : TargetRules
{
    public DEMLabTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("DEMLab");
    }
}
