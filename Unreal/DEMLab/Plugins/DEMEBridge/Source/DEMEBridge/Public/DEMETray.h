// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DEMETray.generated.h"

class UInstancedStaticMeshComponent;
class UStaticMeshComponent;
class UMaterialInterface;
struct FDEMETrayState;

UENUM(BlueprintType)
enum class EDEMEBackend : uint8
{
    CPU,
    CUDA,
    HIP,
    Solver,
    Recording
};

/** Small local-space, fixed-step DEM test. X runs along the tray and Z points up. */
UCLASS(Blueprintable)
class DEMEBRIDGE_API ADEMETray : public AActor
{
    GENERATED_BODY()

public:
    ADEMETray();
    virtual void Tick(float DeltaSeconds) override;
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

    /** ResetSimulation applies changes to this field. CPU requires no external runtime. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DEM")
    EDEMEBackend Backend = EDEMEBackend::CPU;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="DEM")
    FString ActiveBackend;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DEM")
    bool bSimulationPaused = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DEM")
    bool bAutomaticBlade = true;

    UFUNCTION(BlueprintCallable, Category="DEM")
    void ResetSimulation();

    /** Set manual speed from -1 to 1. Calling this stops automatic motion. */
    UFUNCTION(BlueprintCallable, Category="DEM")
    void SetBladeInput(float Axis);

    UFUNCTION(BlueprintPure, Category="DEM")
    float GetBladeCentimetres() const;

    UFUNCTION(BlueprintPure, Category="DEM")
    int32 GetGrainCount() const;

private:
    void RefreshInstances();

    UPROPERTY(VisibleAnywhere, Category="DEM")
    TObjectPtr<UInstancedStaticMeshComponent> Grains;

    UPROPERTY(VisibleAnywhere, Category="DEM")
    TObjectPtr<UStaticMeshComponent> Blade;

    UPROPERTY()
    TObjectPtr<UMaterialInterface> BaseMaterial;

    TSharedPtr<FDEMETrayState> State;
    TArray<FTransform> Transforms;
    float ManualInput = 0.f;
};
