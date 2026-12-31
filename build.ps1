<#
.SYNOPSIS
    XQUGUI quick incremental build script (CMake + Ninja + MinGW).

.EXAMPLE
    .\build.ps1
    .\build.ps1 -Config Debug -Target dx11 -Run
    .\build.ps1 -Target opengl3 -Run
    .\build.ps1 -Clean
#>
[CmdletBinding()]
param(
    [ValidateSet("Release", "Debug")]
    [string]$Config = "Release",

    [ValidateSet("all", "dx11", "opengl3", "vulkan")]
    [string]$Target = "all",

    [switch]$Clean,
    [switch]$Run
)

$ErrorActionPreference = "Stop"
$sw = [System.Diagnostics.Stopwatch]::StartNew()

$RootDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $RootDir ("build\" + $Config.ToLower())

if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "[XQUGUI] Cleaning $BuildDir ..." -ForegroundColor Yellow
    Remove-Item -Recurse -Force $BuildDir
}

$NinjaFile = Join-Path $BuildDir "build.ninja"
if (-not (Test-Path $NinjaFile)) {
    Write-Host "[XQUGUI] Configuring ($Config, Ninja) ..." -ForegroundColor Cyan
    & cmake -S $RootDir -B $BuildDir -G Ninja "-DCMAKE_BUILD_TYPE=$Config"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

$BuildArgs = @("--build", $BuildDir, "--parallel")
switch ($Target) {
    "dx11"    { $BuildArgs += @("--target", "example_win32_directx11") }
    "opengl3" { $BuildArgs += @("--target", "example_win32_opengl3") }
    "vulkan"  { $BuildArgs += @("--target", "example_win32_vulkan") }
    "all"     { }
}

Write-Host "[XQUGUI] Building ($Config, target: $Target) ..." -ForegroundColor Cyan
& cmake @BuildArgs
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$sw.Stop()
$BinDir = Join-Path $BuildDir "bin"
Write-Host ("[XQUGUI] Build succeeded in {0:F2}s -> {1}" -f $sw.Elapsed.TotalSeconds, $BinDir) -ForegroundColor Green

if ($Run) {
    $ExeName = switch ($Target) {
        "opengl3" { "example_win32_opengl3.exe" }
        "vulkan"  { "example_win32_vulkan.exe" }
        default   { "example_win32_directx11.exe" }
    }
    $ExePath = Join-Path $BinDir $ExeName
    if (Test-Path $ExePath) {
        Write-Host "[XQUGUI] Launching $ExePath ..." -ForegroundColor Cyan
        Start-Process -FilePath $ExePath -WorkingDirectory $BinDir
    } else {
        Write-Error "Executable not found: $ExePath"
        exit 1
    }
}
