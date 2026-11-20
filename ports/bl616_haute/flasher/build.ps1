<#
Builds the Haute42 Adapter 4DS flasher EXE around a merged production image,
runs its unit tests and its --self-test, and copies the EXE to -Output.

  powershell -ExecutionPolicy Bypass -File ports\bl616_haute\flasher\build.ps1 `
      [-Image ports\bl616_haute\build\ds5-bridge-haute-merged.bin] `
      [-Version <string>] [-Commit <sha>] [-Output <exe path>]

Needs Visual Studio 2022 or later (or its Build Tools) with the C++ workload;
CMake is taken from PATH or from that Visual Studio installation.
#>
[CmdletBinding()]
param(
    [string]$Image,
    [string]$Version = 'dev',
    [string]$Commit,
    [string]$Output
)
$ErrorActionPreference = 'Stop'

$Here = Split-Path -Parent $PSCommandPath
$PortDir = Split-Path -Parent $Here
if (-not $Image) { $Image = Join-Path $PortDir 'build\ds5-bridge-haute-merged.bin' }
if (-not $Output) { $Output = Join-Path $PortDir 'build\ds5-bridge-haute-flasher.exe' }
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

$Build = Join-Path $Here 'build'
& $cmake -S $Here -B $Build -A x64 "-DFLASHER_IMAGE=$Image" "-DFLASHER_FW_VERSION=$Version" "-DFLASHER_FW_COMMIT=$Commit"
if ($LASTEXITCODE -ne 0) { throw "flasher configure failed ($LASTEXITCODE)" }
& $cmake --build $Build --config Release --parallel
if ($LASTEXITCODE -ne 0) { throw "flasher build failed ($LASTEXITCODE)" }
& $ctest --test-dir $Build -C Release --output-on-failure
if ($LASTEXITCODE -ne 0) { throw "flasher tests failed ($LASTEXITCODE)" }

$exe = Join-Path $Build 'Release\ds5-bridge-haute-flasher.exe'
New-Item -ItemType Directory -Force (Split-Path -Parent $Output) | Out-Null
Copy-Item -LiteralPath $exe -Destination $Output -Force
$hash = (Get-FileHash -LiteralPath $Output -Algorithm SHA256).Hash
"flasher: $Output"
"  $((Get-Item -LiteralPath $Output).Length) bytes, SHA-256 $hash"
"  embeds $Image ($((Get-FileHash -LiteralPath $Image -Algorithm SHA256).Hash))"
