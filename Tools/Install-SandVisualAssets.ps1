$ErrorActionPreference = "Stop"
$ProjectRoot = "E:\World Engine"
$AssetsRoot = Join-Path $ProjectRoot "Assets\Materials\Sand"
$PolyRoot = Join-Path $AssetsRoot "PolyHaven"
$AmbientRoot = Join-Path $AssetsRoot "ambientCG"
$ParticleRoot = Join-Path $ProjectRoot "Assets\Particles"
$HeaderPath = Join-Path $ProjectRoot "Engine\src\Simulation\stb_image.h"

function Ensure-Directory([string]$Path) {
    if (-not (Test-Path -LiteralPath $Path)) {
        New-Item -ItemType Directory -Path $Path -Force | Out-Null
    }
}
function Download-File([string]$Url, [string]$Path) {
    Ensure-Directory (Split-Path -Parent $Path)
    if ((Test-Path -LiteralPath $Path) -and (Get-Item -LiteralPath $Path).Length -gt 1024) {
        Write-Host "[SKIP] Existing: $Path"
        return
    }
    Write-Host "[DOWNLOAD] $Url"
    if (Get-Command curl.exe -ErrorAction SilentlyContinue) {
        & curl.exe --location --fail --retry 3 --retry-delay 2 --connect-timeout 30 --progress-bar --output $Path $Url
        if ($LASTEXITCODE -ne 0) { throw "Download failed with curl exit code $LASTEXITCODE : $Url" }
    }
    else {
        Invoke-WebRequest -Uri $Url -OutFile $Path -TimeoutSec 900
    }
    if (-not (Test-Path -LiteralPath $Path) -or (Get-Item -LiteralPath $Path).Length -lt 1024) {
        throw "Downloaded file is missing or unexpectedly small: $Path"
    }
}
function Install-PolyHavenSet([string]$AssetId, [string]$FolderName) {
    $destination = Join-Path $PolyRoot $FolderName
    Ensure-Directory $destination
    $manifest = Invoke-RestMethod -Uri ("https://api.polyhaven.com/files/" + $AssetId) -TimeoutSec 45
    $maps = @(
        @{ Key = "Diffuse"; File = "albedo" },
        @{ Key = "nor_gl"; File = "normal_gl" },
        @{ Key = "Rough"; File = "roughness" },
        @{ Key = "Displacement"; File = "height" },
        @{ Key = "AO"; File = "ambient_occlusion" }
    )
    foreach ($map in $maps) {
        $property = $manifest.PSObject.Properties[$map.Key]
        if ($null -eq $property) { Write-Host "[INFO] $AssetId has no $($map.Key) map."; continue }
        $resolution = $property.Value.PSObject.Properties["8k"]
        if ($null -eq $resolution) { Write-Host "[INFO] $AssetId has no 8K $($map.Key) map."; continue }
        $jpg = $resolution.Value.PSObject.Properties["jpg"]
        if ($null -eq $jpg) { Write-Host "[INFO] $AssetId has no JPG version of $($map.Key)."; continue }
        $entry = $jpg.Value
        $fileName = $AssetId + "_" + $map.File + "_8k.jpg"
        Download-File -Url $entry.url -Path (Join-Path $destination $fileName)
    }
}
Ensure-Directory $AssetsRoot
Ensure-Directory $PolyRoot
Ensure-Directory $AmbientRoot
Ensure-Directory $ParticleRoot

Write-Host "Installing Poly Haven 8K PBR maps (CC0)..."
Install-PolyHavenSet -AssetId "sand_01" -FolderName "Sand01"
Install-PolyHavenSet -AssetId "dense_sand" -FolderName "DenseSand"

$ambientSets = @(
    @{ Id = "Ground061"; File = "Ground061_8K-JPG.zip"; Folder = "Ground061" },
    @{ Id = "Ground090"; File = "Ground090_8K-JPG.zip"; Folder = "Ground090" }
)
Write-Host "Downloading ambientCG 8K PBR bundles (CC0)..."
foreach ($asset in $ambientSets) {
    $zipPath = Join-Path $AmbientRoot $asset.File
    $url = "https://ambientcg.com/get?file=" + $asset.File
    Download-File -Url $url -Path $zipPath
    $extractPath = Join-Path $AmbientRoot $asset.Folder
    Ensure-Directory $extractPath
    $marker = Join-Path $extractPath ".installed"
    if (-not (Test-Path -LiteralPath $marker)) {
        Write-Host "[EXTRACT] $($asset.File)"
        & tar.exe -xf $zipPath -C $extractPath
        if ($LASTEXITCODE -ne 0) { throw "Archive extraction failed: $zipPath" }
        Set-Content -LiteralPath $marker -Value ("Extracted from " + $asset.File) -Encoding UTF8
    }
    else { Write-Host "[SKIP] Already extracted: $($asset.Id)" }
}

Write-Host "Downloading stb_image single-header decoder..."
Download-File -Url "https://raw.githubusercontent.com/nothings/stb/master/stb_image.h" -Path $HeaderPath

$license = @'
# Sand visual assets

## Poly Haven
- Sand 01: https://polyhaven.com/a/sand_01
- Dense Sand: https://polyhaven.com/a/dense_sand
- License: CC0 1.0. No attribution required.

## ambientCG
- Ground 061 (Lightly Wet Sand): https://ambientcg.com/view?id=Ground061
- Ground 090 (Yellow Sandy Ground): https://ambientcg.com/view?id=Ground090
- License: CC0 1.0. No attribution required.

## Image decoder
- stb_image.h: https://github.com/nothings/stb
- Public domain / MIT dual license; see the header's license section.

The Footsteps 002 set was intentionally not downloaded.
'@
Set-Content -LiteralPath (Join-Path $AssetsRoot "ASSET_LICENSES.md") -Value $license -Encoding UTF8
Write-Host "Asset installation completed." -ForegroundColor Green
Write-Host "No game build or launch was performed by this installer."
