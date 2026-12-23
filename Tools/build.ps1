[CmdletBinding()]
param(
    [ValidateSet("Debug", "Release")]
    [string]$Configuration = "Release",
    [switch]$Test,
    [switch]$Clean
)
Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $Root "Build"

if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
    throw "CMake 3.26 or newer is required and must be available in PATH."
}
if (-not $env:VULKAN_SDK) {
    throw "VULKAN_SDK is not set. Install the Vulkan SDK and set VULKAN_SDK."
}
$Glslc = Join-Path $env:VULKAN_SDK "Bin/glslc.exe"
if (-not (Test-Path -LiteralPath $Glslc)) {
    throw "Vulkan shader compiler was not found: $Glslc"
}

$Capabilities = (& cmake -E capabilities | ConvertFrom-Json)
$AvailableGenerators = @($Capabilities.generators | ForEach-Object { $_.name })
$Candidates = @("Visual Studio 18 2026", "Visual Studio 17 2022")
$Generator = $Candidates | Where-Object { $AvailableGenerators -contains $_ } | Select-Object -First 1
if (-not $Generator) {
    throw "No supported Visual Studio CMake generator was found. Install Visual Studio with Desktop development with C++."
}

if ($Clean -and (Test-Path -LiteralPath $BuildDir)) {
    Remove-Item -LiteralPath $BuildDir -Recurse -Force
}

cmake -S $Root -B $BuildDir -G $Generator -A x64 -DBUILD_TESTING=ON -DWORLDENGINE_BUILD_TESTS=ON "-DYW_GLSLC_EXECUTABLE=$Glslc"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
cmake --build $BuildDir --config $Configuration --parallel 2
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
if ($Test) {
    ctest --test-dir $BuildDir -C $Configuration --output-on-failure
    exit $LASTEXITCODE
}
