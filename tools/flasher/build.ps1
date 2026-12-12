<#
Builds the DS5Dongle flasher EXE for one board around that board's merged
production image, runs the unit tests (both boards' back ends) and the EXE's
--self-test, and copies the EXE to -Output.

  powershell -ExecutionPolicy Bypass -File tools\flasher\build.ps1 -Board haute `
      [-Image ports\bl616_haute\build\ds5-bridge-haute-merged.bin] `
      [-Version <string>] [-Commit <sha>] [-BuildLabel <text>] [-Output <exe path>]

  powershell -ExecutionPolicy Bypass -File tools\flasher\build.ps1 -Board alef `
      [-Image ports\esp32s31\build\ds5-bridge-esp32s31-alef-merged.bin] ...

Needs Visual Studio 2022 or later (or its Build Tools) with the C++ workload;
CMake is taken from PATH or from that Visual Studio installation.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][ValidateSet('haute', 'alef')][string]$Board,
    [string]$Image,
    [string]$Version = 'dev',
    [string]$Commit,
    [string]$BuildLabel = 'production build',
    [string]$Output
)
$ErrorActionPreference = 'Stop'

$Here = Split-Path -Parent $PSCommandPath
$Repo = Split-Path -Parent (Split-Path -Parent $Here)
$Defaults = @{
    haute = @{ Image = 'ports\bl616_haute\build\ds5-bridge-haute-merged.bin'; Out = 'ports\bl616_haute\build' }
    alef  = @{ Image = 'ports\esp32s31\build\ds5-bridge-esp32s31-alef-merged.bin'; Out = 'ports\esp32s31\build' }
}
$Exe = "ds5-bridge-$Board-flasher.exe"
if (-not $Image) { $Image = Join-Path $Repo $Defaults[$Board].Image }
if (-not $Output) { $Output = Join-Path (Join-Path $Repo $Defaults[$Board].Out) $Exe }
$Image = (Resolve-Path -LiteralPath $Image).Path
if (-not $Commit) {
    $Commit = (& git -C $Here rev-parse HEAD 2>$null)
    if (-not $Commit) { $Commit = 'unknown' }
}

$cmake = (Get-Command cmake -ErrorAction SilentlyContinue).Source
if (-not $cmake) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) {
        $vs = & $vswhere -products '*' -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        $c = Join-Path $vs 'Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
        if (Test-Path -LiteralPath $c) { $cmake = $c }
    }
}
if (-not $cmake) { throw 'cmake not found (install Visual Studio with C++ and CMake, or put cmake on PATH)' }
$ctest = Join-Path (Split-Path -Parent $cmake) 'ctest.exe'

$Build = Join-Path (Join-Path $Here 'build') $Board
& $cmake -S $Here -B $Build -A x64 "-DFLASHER_BOARD=$Board" "-DFLASHER_IMAGE=$Image" "-DFLASHER_FW_VERSION=$Version" "-DFLASHER_FW_COMMIT=$Commit" "-DFLASHER_FW_BUILD=$BuildLabel"
if ($LASTEXITCODE -ne 0) { throw "flasher configure failed ($LASTEXITCODE)" }
& $cmake --build $Build --config Release --parallel
if ($LASTEXITCODE -ne 0) { throw "flasher build failed ($LASTEXITCODE)" }
& $ctest --test-dir $Build -C Release --output-on-failure
if ($LASTEXITCODE -ne 0) { throw "flasher tests failed ($LASTEXITCODE)" }

$built = Join-Path $Build "Release\$Exe"
New-Item -ItemType Directory -Force (Split-Path -Parent $Output) | Out-Null
Copy-Item -LiteralPath $built -Destination $Output -Force
$hash = (Get-FileHash -LiteralPath $Output -Algorithm SHA256).Hash
"flasher ($Board): $Output"
"  $((Get-Item -LiteralPath $Output).Length) bytes, SHA-256 $hash"
"  embeds $Image ($((Get-FileHash -LiteralPath $Image -Algorithm SHA256).Hash))"
