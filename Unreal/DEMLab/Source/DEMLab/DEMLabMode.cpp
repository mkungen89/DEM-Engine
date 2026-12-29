#include "DEMLabMode.h"

#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/PointLightComponent.h"
#include "DEMETray.h"
#include "Engine/Canvas.h"
#include "Engine/World.h"
#include "InputCoreTypes.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

ADEMLabMode::ADEMLabMode()
{
    DefaultPawnClass = nullptr;
    PlayerControllerClass = ADEMLabController::StaticClass();
    HUDClass = ADEMLabHUD::StaticClass();
}

ADEMLabController::ADEMLabController()
{
    bAutoManageActiveCameraTarget = false;
}

void ADEMLabController::BeginPlay()
{
    Super::BeginPlay();
    if (!IsLocalController())
        return;

    // The sample uses only engine shapes. No sample content or map creation is required.
    const FVector Eye(155, 425, 330);
    auto* Camera = GetWorld()->SpawnActor<ACameraActor>(Eye, (FVector(0, 0, 21) - Eye).Rotation());
    if (!Camera)
        return;
    Camera->GetCameraComponent()->SetFieldOfView(46.f);
    Camera->GetCameraComponent()->bConstrainAspectRatio = false;
    SetViewTarget(Camera);

    auto Light = [Camera](FVector Position, float Intensity, FColor Color)
    {
        auto* Lamp = NewObject<UPointLightComponent>(Camera);
        Lamp->SetMobility(EComponentMobility::Movable);
        Lamp->SetWorldLocation(Position);
        Lamp->SetAttenuationRadius(1150.f);
        Lamp->SetIntensity(Intensity);
        Lamp->SetLightColor(FLinearColor::FromSRGBColor(Color));
        Lamp->RegisterComponent();
    };
    Light(FVector(-180, 95, 335), 5200.f, FColor(255, 228, 193));
    Light(FVector(230, -160, 240), 3200.f, FColor(185, 222, 255));

    // Apply the requested backend before BeginPlay so an optional library is loaded only once.
    Tray = GetWorld()->SpawnActorDeferred<ADEMETray>(ADEMETray::StaticClass(), FTransform::Identity);
    if (!Tray)
        return;
    FString Mode;
    FParse::Value(FCommandLine::Get(), TEXT("DemeBackend="), Mode);
    if (Mode.Equals(TEXT("CUDA"), ESearchCase::IgnoreCase))
        Tray->Backend = EDEMEBackend::CUDA;
    else if (Mode.Equals(TEXT("HIP"), ESearchCase::IgnoreCase))
        Tray->Backend = EDEMEBackend::HIP;
    else if (Mode.Equals(TEXT("ChronoDEM"), ESearchCase::IgnoreCase))
        Tray->Backend = EDEMEBackend::ChronoDEM;
    else if (Mode.Equals(TEXT("Solver"), ESearchCase::IgnoreCase))
        Tray->Backend = EDEMEBackend::Solver;
    else if (Mode.Equals(TEXT("Recording"), ESearchCase::IgnoreCase))
        Tray->Backend = EDEMEBackend::Recording;
    Tray->FinishSpawning(FTransform::Identity);
    SetInputMode(FInputModeGameOnly());
    bShowMouseCursor = false;
}

void ADEMLabController::PlayerTick(float DeltaSeconds)
{
    Super::PlayerTick(DeltaSeconds);
    if (!IsValid(Tray.Get()))
        return;
    if (WasInputKeyJustPressed(EKeys::R))
    {
        Tray->bSimulationPaused = false;
        Tray->bAutomaticBlade = true;
        Tray->ResetSimulation();
    }
    if (WasInputKeyJustPressed(EKeys::SpaceBar))
        Tray->bSimulationPaused = !Tray->bSimulationPaused;
    if (WasInputKeyJustPressed(EKeys::T))
        Tray->bAutomaticBlade = !Tray->bAutomaticBlade;
    const bool bRight = IsInputKeyDown(EKeys::Right) || IsInputKeyDown(EKeys::D);
    const bool bLeft = IsInputKeyDown(EKeys::Left) || IsInputKeyDown(EKeys::A);
    if (bLeft || bRight || !Tray->bAutomaticBlade)
        Tray->SetBladeInput((bRight ? 1.f : 0.f) - (bLeft ? 1.f : 0.f));
}

void ADEMLabHUD::DrawHUD()
{
    Super::DrawHUD();
    const auto* PC = Cast<ADEMLabController>(GetOwningPlayerController());
    if (!Canvas || !PC || !IsValid(PC->Tray.Get()))
        return;

    const auto* Sim = PC->Tray.Get();
    const float W = static_cast<float>(Canvas->SizeX);
    const float H = static_cast<float>(Canvas->SizeY);
    const float Scale = FMath::Clamp(W / 1100.f, 0.75f, 1.65f);
    const FLinearColor Panel(0.012f, 0.026f, 0.042f, 0.96f);
    const FLinearColor Accent(0.12f, 0.86f, 0.77f);
    DrawRect(Panel, 0.f, 0.f, W, 76.f * Scale);
    DrawRect(Accent, 20.f * Scale, 16.f * Scale, 4.f * Scale, 44.f * Scale);
    DrawText(TEXT("DEM LAB    /    01     PARTICLE TRAY"), Accent, 36.f * Scale, 14.f * Scale, nullptr, 1.4f * Scale);
    const bool bReplay = Sim->ActiveBackend == TEXT("DEMSolver replay");
    const TCHAR* Status = Sim->bSimulationPaused ? TEXT("PAUSED") :
                          bReplay ? TEXT("REPLAY") : Sim->bAutomaticBlade ? TEXT("AUTO") : TEXT("MANUAL");
    const FString Stats = FString::Printf(TEXT("%s    |    %d particles    |    %s    |    X  %.1f cm"),
        *Sim->ActiveBackend, Sim->GetGrainCount(), Status, Sim->GetBladeCentimetres());
    DrawText(Stats, FLinearColor::White, 36.f * Scale, 43.f * Scale, nullptr, 1.1f * Scale);
    DrawRect(Panel, 0.f, H - 50.f * Scale, W, 50.f * Scale);
    DrawText(bReplay ? TEXT("SPACE   Pause          R   Restart recording") :
             TEXT("A / D   Move blade          T   Auto          SPACE   Pause          R   Reset"),
             FLinearColor::White, 24.f * Scale, H - 34.f * Scale, nullptr, 1.15f * Scale);
}
