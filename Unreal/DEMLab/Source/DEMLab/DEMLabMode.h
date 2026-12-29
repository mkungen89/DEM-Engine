#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "DEMLabMode.generated.h"

class ADEMETray;

UCLASS()
class ADEMLabMode : public AGameModeBase
{
    GENERATED_BODY()

public:
    ADEMLabMode();
};

UCLASS()
class ADEMLabController : public APlayerController
{
    GENERATED_BODY()

public:
    ADEMLabController();
    virtual void BeginPlay() override;
    virtual void PlayerTick(float DeltaSeconds) override;

    UPROPERTY()
    TObjectPtr<ADEMETray> Tray;
};

UCLASS()
class ADEMLabHUD : public AHUD
{
    GENERATED_BODY()

public:
    virtual void DrawHUD() override;
};
