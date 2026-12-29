// SPDX-License-Identifier: BSD-3-Clause
#include "DEMETray.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Interfaces/IPluginManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "UObject/ConstructorHelpers.h"
#include "DemePlayback.h"

DEFINE_LOG_CATEGORY_STATIC(LogDEMETray, Log, All);

// All worker memory is private to this actor. A failed GPU batch can be replayed from the last good input.
struct FDEMETrayState
{
    DemeLab::Grain Buffers[2][DemeLab::Count]{};
    int32 Current = 0;
    float BladeX = DemeLab::Start;
    float Remainder = 0.f;
    float Elapsed = 0.f;
    int32 Direction = 1;
    TArray<uint8> Recording;
    void* Library = nullptr;
    void* Context = nullptr;
    DemeLab::ResistanceFn Resistance = nullptr;
    DemeLab::AdvanceFn Advance = nullptr;
    DemeLab::DestroyFn Destroy = nullptr;

    ~FDEMETrayState() { Unload(); }

    void Unload()
    {
        if (Context && Destroy)
            Destroy(Context);
        Context = nullptr;
        Resistance = nullptr;
        Advance = nullptr;
        Destroy = nullptr;
        if (Library)
            FPlatformProcess::FreeDllHandle(Library);
        Library = nullptr;
    }

    bool TryLoad(const TCHAR* Filename)
    {
#if PLATFORM_WINDOWS
        const auto Plugin = IPluginManager::Get().FindPlugin(TEXT("DEMEBridge"));
        if (!Plugin.IsValid())
            return false;
        const FString Path = FPaths::ConvertRelativePathToFull(
            FPaths::Combine(Plugin->GetBaseDir(), TEXT("Binaries/Win64"), Filename));
        if (!FPaths::FileExists(Path))
            return false;
        Library = FPlatformProcess::GetDllHandle(*Path);
        if (!Library)
            return false;
        const auto Create = reinterpret_cast<DemeLab::CreateFn>(
            FPlatformProcess::GetDllExport(Library, TEXT("DemeCreate")));
        Advance = reinterpret_cast<DemeLab::AdvanceFn>(FPlatformProcess::GetDllExport(Library, TEXT("DemeAdvance")));
        Destroy = reinterpret_cast<DemeLab::DestroyFn>(FPlatformProcess::GetDllExport(Library, TEXT("DemeDestroy")));
        Resistance = reinterpret_cast<DemeLab::ResistanceFn>(
            FPlatformProcess::GetDllExport(Library, TEXT("DemeResistance")));
        if (Create && Advance && Destroy && Resistance)
            Context = Create(DemeLab::Abi, DemeLab::Count, static_cast<int>(sizeof(DemeLab::Grain)));
        if (!Context)
            Unload();
#endif
        return Context != nullptr;
    }
};

ADEMETray::ADEMETray()
{
    PrimaryActorTick.bCanEverTick = true;
    SetRootComponent(CreateDefaultSubobject<USceneComponent>(TEXT("TrayRoot")));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> Cube(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> Material(
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    BaseMaterial = Material.Object;

    Grains = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Particles"));
    Grains->SetupAttachment(GetRootComponent());
    Grains->SetStaticMesh(Sphere.Object);
    Grains->SetMobility(EComponentMobility::Movable);
    Grains->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Grains->SetCanEverAffectNavigation(false);

    // Unreal's basic cube is one metre across. Locations and sizes below are in metres.
    auto AddBox = [this](const TCHAR* Name, FVector Location, FVector Size)
    {
        auto* Box = CreateDefaultSubobject<UStaticMeshComponent>(FName(Name));
        Box->SetupAttachment(GetRootComponent());
        Box->SetMobility(EComponentMobility::Movable);
        Box->SetStaticMesh(Cube.Object);
        Box->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Box->SetRelativeLocation(Location * 100.0);
        Box->SetRelativeScale3D(Size);
        return Box;
    };
    AddBox(TEXT("Base"), FVector(0, 0, -0.035), FVector(2.98, 1.20, 0.07));
    AddBox(TEXT("FarRail"), FVector(0, -0.58, 0.12), FVector(2.98, 0.04, 0.24));
    AddBox(TEXT("NearRail"), FVector(0, 0.58, 0.035), FVector(2.98, 0.04, 0.07));
    AddBox(TEXT("LeftRail"), FVector(-1.47, 0, 0.12), FVector(0.04, 1.12, 0.24));
    AddBox(TEXT("RightRail"), FVector(1.47, 0, 0.22), FVector(0.04, 1.12, 0.44));
    Blade = AddBox(TEXT("Blade"), FVector(DemeLab::Start - 0.025, 0, 0.32), FVector(0.05, 1.12, 0.64));
}

void ADEMETray::BeginPlay()
{
    Super::BeginPlay();
    if (BaseMaterial)
    {
        TInlineComponentArray<UStaticMeshComponent*> Meshes;
        GetComponents(Meshes);
        for (auto* Mesh : Meshes)
        {
            auto* Tint = UMaterialInstanceDynamic::Create(BaseMaterial, this);
            const FLinearColor Color = Mesh == Grains.Get() ? FLinearColor(0.78f, 0.38f, 0.105f) :
                                       Mesh == Blade.Get() ? FLinearColor(0.01f, 0.48f, 0.54f) :
                                                             FLinearColor(0.09f, 0.135f, 0.18f);
            Tint->SetVectorParameterValue(TEXT("Color"), Color);
            Mesh->SetMaterial(0, Tint);
        }
    }
    ResetSimulation();
}

void ADEMETray::EndPlay(const EEndPlayReason::Type Reason)
{
    State.Reset();
    Super::EndPlay(Reason);
}

void ADEMETray::ResetSimulation()
{
    State.Reset();
    State = MakeShared<FDEMETrayState>();
    DemeLab::Seed(State->Buffers[0]);
    ResistanceN = 0.f;
    ManualInput = 0.f;
    ActiveBackend = TEXT("CPU");
    if (Backend == EDEMEBackend::Recording)
    {
        const FString Path = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("DEME.bin"));
        if (IFileManager::Get().FileSize(*Path) == DemeLab::FileBytes &&
            FFileHelper::LoadFileToArray(State->Recording, *Path) &&
            DemeLab::ReadFrame(State->Recording.GetData(), State->Recording.Num(), 0, State->Buffers[0]))
        {
            ActiveBackend = TEXT("DEMSolver replay");
        }
        else
        {
            DemeLab::Seed(State->Buffers[0]);
            State->Recording.Reset();
            ActiveBackend = TEXT("CPU (invalid or missing DEME.bin)");
        }
    }
    else if (Backend == EDEMEBackend::ChronoDEM)
    {
        ActiveBackend = State->TryLoad(TEXT("DemeChrono.dll")) ? TEXT("Chrono DEM") :
                                                                TEXT("CPU (Chrono DEM unavailable)");
    }
    else if (Backend == EDEMEBackend::Solver)
    {
        ActiveBackend = State->TryLoad(TEXT("DemeSolver.dll")) ? TEXT("DEMSolver (CUDA)") :
                                                                TEXT("CPU (DEMSolver unavailable)");
    }
    else if (Backend == EDEMEBackend::CUDA || Backend == EDEMEBackend::HIP)
    {
        const bool bCuda = Backend == EDEMEBackend::CUDA;
        if (State->TryLoad(bCuda ? TEXT("DemeCuda.dll") : TEXT("DemeHip.dll")))
            ActiveBackend = bCuda ? TEXT("CUDA") : TEXT("HIP");
        else
            ActiveBackend = bCuda ? TEXT("CPU (CUDA unavailable)") : TEXT("CPU (HIP unavailable)");
    }
    UE_LOG(LogDEMETray, Display, TEXT("DEM backend: %s"), *ActiveBackend);
    Blade->SetVisibility(State->Recording.IsEmpty());
    RefreshInstances();
}

void ADEMETray::SetBladeInput(float Axis)
{
    bAutomaticBlade = false;
    ManualInput = FMath::IsFinite(Axis) ? FMath::Clamp(Axis, -1.f, 1.f) : 0.f;
}

float ADEMETray::GetBladeCentimetres() const
{
    return State ? State->BladeX * 100.f : DemeLab::Start * 100.f;
}

int32 ADEMETray::GetGrainCount() const
{
    return DemeLab::Count;
}

void ADEMETray::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!State || bSimulationPaused || DeltaSeconds <= 0.f || !FMath::IsFinite(DeltaSeconds))
        return;

    // Limit catch-up to 50 ms. Long editor hitches slow simulation instead of enlarging the time step.
    auto& S = *State;
    S.Remainder += FMath::Min(DeltaSeconds, DemeLab::MaxSteps * DemeLab::Dt);
    const int32 Steps = FMath::Min(DemeLab::MaxSteps, FMath::FloorToInt(S.Remainder / DemeLab::Dt));
    if (Steps < 1)
        return;
    const float Duration = Steps * DemeLab::Dt;
    S.Remainder -= Duration;
    S.Elapsed += Duration;
    auto* Input = S.Buffers[S.Current];
    auto* Output = S.Buffers[1 - S.Current];
    if (!S.Recording.IsEmpty())
    {
        const int32 Frame = FMath::FloorToInt(FMath::Fmod(S.Elapsed, 4.f) * DemeLab::Hertz) % DemeLab::Frames;
        if (!DemeLab::ReadFrame(S.Recording.GetData(), S.Recording.Num(), Frame, Output))
        {
            bSimulationPaused = true;
            ActiveBackend = TEXT("Invalid replay frame");
            return;
        }
    }
    else
    {
        const float Command = bAutomaticBlade ? (S.Elapsed < 0.8f ? 0.f : static_cast<float>(S.Direction)) : ManualInput;
        const float Axis = FMath::Clamp(DriveAxis(Command, S.BladeX, Duration), -1.f, 1.f);
        const float Target = FMath::Clamp(S.BladeX + Axis * DemeLab::Speed * Duration, DemeLab::Start, DemeLab::Stop);
        const float Velocity = (Target - S.BladeX) / Duration;
        if (Target >= DemeLab::Stop)
            S.Direction = -1;
        else if (Target <= DemeLab::Start)
            S.Direction = 1;
        if (S.Context)
        {
            const int Result = S.Advance(S.Context, Input, Output, Steps, S.BladeX, Velocity);
            ResistanceN = Result == 0 ? S.Resistance(S.Context) : 0.f;
            if (Result != 0 || !DemeLab::Valid(Output) || !FMath::IsFinite(ResistanceN) || ResistanceN < 0.f)
            {
                UE_LOG(LogDEMETray, Warning, TEXT("GPU batch failed (%d), switching to CPU"), Result);
                S.Unload();
                ActiveBackend = TEXT("CPU (GPU step failed)");
            }
        }
        if (!S.Context)
            ResistanceN = DemeLab::AdvanceCpu(Input, Output, Steps, S.BladeX, Velocity);
        if (!DemeLab::Valid(Output))
        {
            bSimulationPaused = true;
            ActiveBackend = TEXT("Invalid simulation state");
            return;
        }
        S.BladeX = Target;
        OnBatchComplete(Target, Duration);
    }
    S.Current = 1 - S.Current;
    RefreshInstances();
}

void ADEMETray::RefreshInstances()
{
    const FVector Scale(2.0 * DemeLab::Radius);
    Transforms.SetNumUninitialized(DemeLab::Count);
    for (int32 Index = 0; Index < DemeLab::Count; ++Index)
    {
        const auto& P = State->Buffers[State->Current][Index];
        Transforms[Index] = FTransform(FQuat::Identity, FVector(P.x, -P.y, P.z) * 100.0, Scale);
    }
    if (Grains->GetInstanceCount() != DemeLab::Count)
    {
        Grains->ClearInstances();
        Grains->AddInstances(Transforms, false, false, false);
    }
    else
        Grains->BatchUpdateInstancesTransforms(0, Transforms, false, true, true);
    Blade->SetRelativeLocation(FVector(GetBladeCentimetres() - 2.5, 0, 32));
}
