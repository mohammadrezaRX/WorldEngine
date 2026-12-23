[CmdletBinding()]
param(
    [ValidateSet("Debug", "Release")]
    [string]$Configuration = "Release",
    [switch]$Test,
    [switch]$Clean
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $Root "Build"

if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
    throw "CMake 3.26+ is required and must be available in PATH."
}

if (-not $env:VULKAN_SDK) {
    throw "VULKAN_SDK is not set. Install the Vulkan SDK and set VULKAN_SDK."
}

$Glslc = Join-Path $env:VULKAN_SDK "Bin/glslc.exe"
if (-not (Test-Path $Glslc)) {
    throw "glslc was not found at $Glslc"
}

if ($Clean -and (Test-Path $BuildDir)) {
    Remove-Item -LiteralPath $BuildDir -Recurse -Force
}

cmake -S $Root -B $BuildDir -A x64 -DBUILD_TESTING=ON "-DYW_GLSLC_EXECUTABLE=$Glslc"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

cmake --build $BuildDir --config $Configuration --parallel 2
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if ($Test) {
    ctest --test-dir $BuildDir -C $Configuration --output-on-failure
    exit $LASTEXITCODE
}
