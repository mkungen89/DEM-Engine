# DEM Lab för Unreal Engine 5.9

Det här är ett C++-plugin med ett litet Windows-projekt för att provköra partikelfysik.
Börja i DEM Lab innan du kopierar pluginet till ett spel. Version 0.1 är en källkodsleverans.
Windows, Unreal Editor och körning på fysiska grafikkort behöver verifieras lokalt.

## Första körningen på Windows

1. Hämta [hela grenen som ZIP](https://github.com/mkungen89/DEM-Engine/archive/refs/heads/feature/amd-hip.zip)
   och packa upp den i en kort lokal sökväg, exempelvis `C:\Dev\DEM`. Behåll hela katalogstrukturen.
2. Installera UE 5.9 och Visual Studio med **Game development with C++**, MSVC och Windows SDK.
   Se [Epics installationsguide](https://dev.epicgames.com/documentation/en-us/unreal-engine/setting-up-visual-studio-development-environment-for-cplusplus-projects-in-unreal-engine).
3. Dubbelklicka på **Unreal\Start_DEMLab.cmd**. Första starten bygger editormodulerna och kan ta tid.
   Standardläget kör partikelfysiken på CPU. Det kräver varken CUDA, HIP, CMake eller färdigbyggda DLL-filer.
4. Kontrollera att skärmen visar **CPU** och **288 particles**. Partiklarna ska falla ned i lådan.
   Efter 0,8 simulerade sekunder börjar bladet skjuta dem åt höger och går sedan tillbaka.
   Prova att pausa, styra bladet och återställa scenen. Stäng fönstret med Alt+F4.

| Tangent | Funktion |
| --- | --- |
| A / D eller vänster / höger | Ta över och kör bladet manuellt |
| T | Växla mellan manuell och automatisk körning |
| Mellanslag | Pausa eller fortsätt |
| R | Återställ partiklarna och starta om |
| Alt+F4 | Avsluta testfönstret |

Om din installation ligger på annan plats kan du öppna Kommandotolken i mappen `Unreal` och ange sökvägen.

```bat
set "UE_ROOT=D:\Epic Games\UE_5.9"
Start_DEMLab.cmd
```

Byggloggen ligger i `DEMLab\Saved\DEMLab-build.log`. Vid körfel finns loggen i
`DEMLab\Saved\Logs\DEMLab.log`. Leta efter `LogDEMETray` och kontrollera den aktiva beräkningen på skärmen.
Om det står **CPU** följt av en förklaring har det valda läget inte startat eller avbrutits.

## Vilket läge kör jag?

| Startkommando i Unreal-mappen | Innehåll |
| --- | --- |
| `Start_DEMLab.cmd` | Liten lokal CPU-modell |
| `Start_DEMLab.cmd CUDA` | Samma modell i DemeCuda.dll på NVIDIA |
| `Start_DEMLab.cmd HIP` | Samma modell i DemeHip.dll på kompatibla AMD-kort |
| `Start_DEMLab.cmd Solver` | Experimentell direktkoppling till riktiga DEMSolver i DemeSolver.dll. CUDA krävs |
| `Start_DEMLab.cmd Recording` | Uppspelning av en separat beräkning ur DEME.bin, utan GPU-krav för fysiken |
| `Start_DEMLab.cmd Editor` | Öppna Unreal Editor och tryck Play för testscenen |
| `Start_DEMLab.cmd Package` | Kör Epics BuildPlugin för Win64 i en ny build-package-mapp |

CPU, CUDA och HIP använder en avgränsad modell för lika stora sfärer. Modellen bygger på kontaktgeometrin
i DEM-Engine och den friktionsfria Hertzmodellen. Den har fasta tidssteg, förenklade väggar och ett
rörligt vertikalt plan. Beräkningskostnaden växer kvadratiskt med antalet partiklar.
Testet är avsett för 288 korn, inte ett helt landskap. Visualiseringen använder instanser av Unreal-meshar.
En komplett grävskopa, permanenta terrängändringar, fordonskoppling och nätverkssynk saknas i version 0.1.

## Valfria GPU-bibliotek

Stäng testprojektet och öppna **x64 Native Tools Command Prompt for VS** i `Unreal`.
Du behöver CMake 3.24 eller senare, NMake och en kompilator som stöds av din GPU-verktygslåda.
Kör bara kommandona för ditt kort. Skriptet bygger ett bibliotek och testar den faktiska DLL-filen mot
CPU-beräkningen innan det installerar den i pluginet. Kontrollera att både cpu och gpu passerar.
Vid fel kan en gammal installerad DLL finnas kvar. Testloggen finns under `build-*/Testing/Temporary`.

### NVIDIA RTX 3060 Ti

Installera kompatibel NVIDIA-drivrutin och CUDA Toolkit med nvcc. Starta från utvecklarprompten.

```bat
Build_GPU.cmd CUDA sm_86
Start_DEMLab.cmd CUDA
```

### AMD Radeon

Använd AMD HIP SDK och kompatibel drivrutin. Kontrollera din modell i
[AMD:s Windows-tabell](https://rocm.docs.amd.com/projects/install-on-windows/en/latest/reference/system-requirements.html).
Exemplet gäller RX 7900 XT/XTX. RX 9070 XT använder gfx1201.

```bat
Build_GPU.cmd HIP gfx1100
Start_DEMLab.cmd HIP
```

### Full DEM-Engine på NVIDIA

Det här är ett separat utvecklingsläge. Det bygger den ursprungliga CUDA-motorn och en DLL som anropar
`DEMSolver` med en spårad analytisk vägg, 288 sfärer och synkroniserad avläsning av positioner och hastigheter.
Det kräver kompatibla CUDA-, CUB-, NVRTC-, CMake-, Ninja- och MSVC-installationer. Använd en fullständig
[källkodskopia med submoduler](https://github.com/mkungen89/DEM-Engine/tree/feature/amd-hip) om ditt bygge
behöver dem. Kör i samma utvecklarprompt och behåll källkod, byggmapp och CUDA på samma plats.
Initiering och synkronisering körs på speltråden. Uppstarten kan därför dröja och bildfrekvensen sjunka.

```bat
Build_Solver.cmd
Start_DEMLab.cmd Solver
```

Valfri inspelning av fyra sekunders fritt fall och sättning med originalmotorn, utan schaktblad.
Det går att flytta den färdiga filen till motsvarande Saved-mapp på en annan dator.

```bat
if not exist DEMLab\Saved mkdir DEMLab\Saved
..\build-deme-ue\bin\DEMdemo_UECapture.exe DEMLab\Saved\DEME.bin
Start_DEMLab.cmd Recording
```

## Använd i ett eget UE 5.9-projekt

1. Stäng editorn. Kopiera `DEMLab\Plugins\DEMEBridge` till ditt C++-projekts `Plugins`.
   Utelämna genererade `Intermediate`- och `Binaries`-mappar vid första CPU-testet.
2. Aktivera **DEM-Engine Bridge** och bygg projektets Editor-mål. Sök efter **DEME Tray**
   under Place Actors. Placera aktorn i en upplyst nivå, behåll skala 1 och tryck Play.
3. I Blueprint kan du välja `Backend`, anropa `Reset Simulation`, styra med `Set Blade Input`
   i intervallet −1 till 1 och läsa `Active Backend`. Skicka 0 när du släpper reglaget.
   Kameran, knapparna och informationsraden tillhör bara exempelprojektet.
4. För ett rent pluginpaket kan du köra `Start_DEMLab.cmd Package` innan du installerar några
   externa bibliotek. Distribution av utvecklarversionen av Solver kräver separat hantering av
   kerneldata, verktygslådor och licenser. Det här är ingen färdig distributionsversion.

## Fristående test av CPU-koden

Från `Unreal` kan CMake bygga och köra det portabla testet utan Unreal, även på Linux.

```sh
cmake -S Native -B build-cpu -DCMAKE_BUILD_TYPE=Release
cmake --build build-cpu --config Release
ctest --test-dir build-cpu -C Release --output-on-failure
```

See [native coupling and comparison](Chrono/README.md) for the Chrono drive, GPU DEM and measured blade reaction.
