$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$root = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/Textures'
New-Item -ItemType Directory -Force -Path $root | Out-Null

$packs = @(
    @{ Id = 'Asphalt033'; Url = 'https://ambientcg.com/get?file=Asphalt033_1K-JPG.zip' },
    @{ Id = 'RoadLines033A'; Url = 'https://ambientcg.com/get?file=RoadLines033A_1K-JPG.zip' },
    @{ Id = 'Grass001'; Url = 'https://ambientcg.com/get?file=Grass001_1K-JPG.zip' },
    @{ Id = 'Plaster001'; Url = 'https://ambientcg.com/get?file=Plaster001_1K-JPG.zip' },
    @{ Id = 'Concrete034'; Url = 'https://ambientcg.com/get?file=Concrete034_1K-JPG.zip' },
    @{ Id = 'PaintedMetal004'; Url = 'https://ambientcg.com/get?file=PaintedMetal004_1K-JPG.zip' }
)

foreach ($pack in $packs) {
    $zip = Join-Path $env:RUNNER_TEMP ($pack.Id + '.zip')
    $expanded = Join-Path $env:RUNNER_TEMP ($pack.Id + '-expanded')
    if (Test-Path $expanded) { Remove-Item $expanded -Recurse -Force }
    Invoke-WebRequest -Uri $pack.Url -OutFile $zip
    if (-not (Test-Path $zip) -or (Get-Item $zip).Length -lt 10000) {
        throw "The ambientCG archive for $($pack.Id) was missing or unexpectedly small."
    }

    $signature = [System.IO.File]::ReadAllBytes($zip)
    if ($signature.Length -lt 4 -or [System.Text.Encoding]::ASCII.GetString($signature, 0, 2) -ne 'PK') {
        throw "The ambientCG response for $($pack.Id) was not a ZIP archive."
    }

    Expand-Archive -LiteralPath $zip -DestinationPath $expanded -Force
    $maps = @(Get-ChildItem -LiteralPath $expanded -Recurse -File |
        Where-Object { $_.Extension -in @('.jpg', '.jpeg') })
    if ($maps.Count -eq 0) { throw "No JPG maps were found in $($pack.Id)." }

    $destination = Join-Path $root $pack.Id
    New-Item -ItemType Directory -Force -Path $destination | Out-Null
    foreach ($map in $maps) {
        Copy-Item -LiteralPath $map.FullName -Destination $destination -Force
    }
    Write-Host "Installed $($maps.Count) maps for $($pack.Id)."
}

@'
Imported from ambientCG, all licensed CC0 1.0 Universal:
- Asphalt 033: https://ambientcg.com/view?id=Asphalt033
- Road Lines 033 A: https://ambientcg.com/view?id=RoadLines033A
- Grass 001: https://ambientcg.com/view?id=Grass001
- Plaster 001: https://ambientcg.com/view?id=Plaster001
- Concrete 034: https://ambientcg.com/view?id=Concrete034
- Painted Metal 004: https://ambientcg.com/view?id=PaintedMetal004
Resolution: 1K JPG. The Android build packages the maps used by the runtime renderer.
'@ | Set-Content -LiteralPath (Join-Path $root 'LICENSES.txt') -Encoding UTF8

# Kenney's official UI Pack (CC0 1.0).
# Prefer the checked-in LFS assets so CI does not depend on a volatile download URL.
$uiDestination = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/UI/Kenney'
$requiredUiFiles = @(
    'PNG/Blue/Default/button_round_depth_flat.png',
    'PNG/Blue/Default/button_round_depth_gloss.png',
    'PNG/Blue/Default/button_rectangle_depth_flat.png',
    'PNG/Blue/Default/button_rectangle_depth_gloss.png',
    'PNG/Blue/Default/arrow_basic_w.png',
    'PNG/Blue/Default/arrow_basic_e.png',
    'PNG/Extra/Default/icon_arrow_down_light.png',
    'PNG/Extra/Default/icon_arrow_up_light.png'
)
$uiAlreadyInstalled = (Test-Path -LiteralPath (Join-Path $uiDestination 'License.txt')) -or
    (Test-Path -LiteralPath (Join-Path $uiDestination 'LICENSES.txt'))
foreach ($relativePath in $requiredUiFiles) {
    $requiredPath = Join-Path $uiDestination $relativePath
    if (-not (Test-Path -LiteralPath $requiredPath) -or
        (Get-Item -LiteralPath $requiredPath).Length -lt 100) {
        $uiAlreadyInstalled = $false
        break
    }
}

if ($uiAlreadyInstalled) {
    Write-Host 'Kenney UI Pack already present and validated after Git LFS checkout; download skipped.'
} else {
    $uiZip = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack.zip'
    $uiExpanded = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack'
    if (Test-Path $uiExpanded) { Remove-Item $uiExpanded -Recurse -Force }

    $uiUrls = [System.Collections.Generic.List[string]]::new()
    try {
        $assetPage = Invoke-WebRequest -Uri 'https://kenney.nl/assets/ui-pack' -Headers @{
            'User-Agent' = 'Mozilla/5.0 (compatible; PishtazAssetInstaller/1.0)'
        } -MaximumRedirection 10
        $archiveMatches = [regex]::Matches(
            $assetPage.Content,
            'https://kenney\.nl/media/pages/assets/ui-pack/[^"''\s<>]+/kenney_ui-pack\.zip'
        )
        foreach ($match in $archiveMatches) {
            if (-not $uiUrls.Contains($match.Value)) { $uiUrls.Add($match.Value) }
        }
    } catch {
        Write-Warning "Could not resolve the current Kenney archive URL from its asset page: $($_.Exception.Message)"
    }
    $legacyUiUrl = 'https://kenney.nl/media/pages/assets/ui-pack/f651646eab-1718203990/kenney_ui-pack.zip'
    if (-not $uiUrls.Contains($legacyUiUrl)) { $uiUrls.Add($legacyUiUrl) }

    $uiDownloaded = $false
    foreach ($uiUrl in $uiUrls) {
        if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
        Write-Host "Trying Kenney UI Pack source: $uiUrl"
        & curl.exe --location --fail --silent --show-error --retry 4 --retry-all-errors --retry-delay 2 --user-agent 'Mozilla/5.0 (compatible; PishtazAssetInstaller/1.0)' --output $uiZip $uiUrl
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path $uiZip)) {
            Write-Warning "Download attempt failed for $uiUrl"
            continue
        }
        $uiInfo = Get-Item -LiteralPath $uiZip
        $signature = [System.IO.File]::ReadAllBytes($uiZip)
        if ($uiInfo.Length -lt 50000 -or $signature.Length -lt 4 -or
            [System.Text.Encoding]::ASCII.GetString($signature, 0, 2) -ne 'PK') {
            Write-Warning "The response from $uiUrl was not a valid Kenney ZIP archive."
            Remove-Item $uiZip -Force
            continue
        }
        $uiDownloaded = $true
        break
    }
    if (-not $uiDownloaded) {
        throw 'Kenney UI Pack is absent or invalid, and no valid official ZIP download was available.'
    }

    Expand-Archive -LiteralPath $uiZip -DestinationPath $uiExpanded -Force
    $uiFiles = Get-ChildItem -LiteralPath $uiExpanded -Recurse -File |
        Where-Object { $_.Extension.ToLowerInvariant() -in @('.png', '.svg', '.ttf', '.txt') }
    if (-not $uiFiles) { throw 'No PNG/SVG/font/license files were found in Kenney UI Pack.' }
    New-Item -ItemType Directory -Force -Path $uiDestination | Out-Null
    foreach ($file in $uiFiles) {
        $relative = $file.FullName.Substring($uiExpanded.Length).TrimStart('\\', '/')
        $target = Join-Path $uiDestination $relative
        $targetDirectory = Split-Path -Parent $target
        New-Item -ItemType Directory -Force -Path $targetDirectory | Out-Null
        Copy-Item -LiteralPath $file.FullName -Destination $target -Force
    }
    @'
Kenney UI Pack.
Source: https://kenney.nl/assets/ui-pack
Official download mirror: https://kenney-assets.itch.io/ui-pack
License: CC0 1.0 Universal.
'@ | Set-Content -LiteralPath (Join-Path $uiDestination 'LICENSES.txt') -Encoding UTF8

    foreach ($relativePath in $requiredUiFiles) {
        $requiredPath = Join-Path $uiDestination $relativePath
        if (-not (Test-Path -LiteralPath $requiredPath) -or
            (Get-Item -LiteralPath $requiredPath).Length -lt 100) {
            throw "Required Kenney UI asset is missing or invalid after extraction: $relativePath"
        }
    }
    Write-Host "Installed and validated $($uiFiles.Count) Kenney UI files."
}
