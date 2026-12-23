$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$root = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/Textures'
New-Item -ItemType Directory -Force -Path $root | Out-Null

$packs = @(
    @{ Id = 'Asphalt033'; Url = 'https://ambientcg.com/get?file=Asphalt033_1K-JPG.zip' },
    @{ Id = 'RoadLines033A'; Url = 'https://ambientcg.com/get?file=RoadLines033A_1K-JPG.zip' }
)

foreach ($pack in $packs) {
    $zip = Join-Path $env:RUNNER_TEMP ($pack.Id + '.zip')
    $expanded = Join-Path $env:RUNNER_TEMP ($pack.Id + '-expanded')
    if (Test-Path $expanded) { Remove-Item $expanded -Recurse -Force }
    Invoke-WebRequest -Uri $pack.Url -OutFile $zip
    if (-not (Test-Path $zip) -or (Get-Item $zip).Length -lt 10000) {
        throw "The ambientCG archive for $($pack.Id) was missing or unexpectedly small."
    }
    Expand-Archive -LiteralPath $zip -DestinationPath $expanded -Force
    $maps = Get-ChildItem -LiteralPath $expanded -Recurse -File |
        Where-Object { $_.Extension -in @('.jpg', '.jpeg') }
    if (-not $maps) { throw "No JPG maps were found in $($pack.Id)." }
    $destination = Join-Path $root $pack.Id
    New-Item -ItemType Directory -Force -Path $destination | Out-Null
    foreach ($map in $maps) { Copy-Item -LiteralPath $map.FullName -Destination $destination -Force }
    Write-Host "Installed $($maps.Count) maps for $($pack.Id)."
}

@'
Imported from ambientCG, licensed CC0 1.0 Universal:
- Asphalt 033: https://ambientcg.com/view?id=Asphalt033
- Road Lines 033 A: https://ambientcg.com/view?id=RoadLines033A
Resolution: 1K JPG. Source archives are downloaded by the Pishtaz asset workflow.
'@ | Set-Content -LiteralPath (Join-Path $root 'LICENSES.txt') -Encoding UTF8

# Kenney's official UI Pack (CC0 1.0).
# Kenney's media URLs are versioned and can change. Resolve the free download
# through the creator's official itch.io page instead of hard-coding a media URL.
$uiZip = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack.zip'
$uiExpanded = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack'
if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
if (Test-Path $uiExpanded) { Remove-Item $uiExpanded -Recurse -Force }

$uiUrls = [System.Collections.Generic.List[string]]::new()
$itchPurchaseUrl = 'https://kenney-assets.itch.io/ui-pack/purchase'
$webHeaders = @{
    'User-Agent' = 'Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 Chrome/131.0 Safari/537.36'
}

try {
    $purchasePage = Invoke-WebRequest -Uri $itchPurchaseUrl -Headers $webHeaders -MaximumRedirection 10
    $anchorPattern = '(?is)<a\b[^>]*href\s*=\s*["''](?<href>[^"'']+)["''][^>]*>(?<text>.*?)</a>'
    $downloadPageUri = $null

    # itch.io can render the free action without a descriptive anchor label.
    # Resolve any explicit download link rather than relying on its visible text.
    foreach ($match in [regex]::Matches($purchasePage.Content, $anchorPattern)) {
        $href = [System.Net.WebUtility]::HtmlDecode($match.Groups['href'].Value)
        $anchorText = [System.Net.WebUtility]::HtmlDecode(($match.Groups['text'].Value -replace '<[^>]+>', ' ')).Trim()
        if ($href -match '(?i)(/download|download\?)' -or $anchorText -match '(?i)no\s+thanks') {
            $downloadPageUri = [Uri]::new([Uri]$itchPurchaseUrl, $href)
            break
        }
    }

    # Some itch.io pages expose the free action as a form instead.
    # Only follow an explicit download endpoint, never a checkout/payment form.
    if (-not $downloadPageUri) {
        $formPattern = '(?is)<form\b[^>]*action\s*=\s*["''](?<action>[^"'']+)["'']'
        foreach ($match in [regex]::Matches($purchasePage.Content, $formPattern)) {
            $action = [System.Net.WebUtility]::HtmlDecode($match.Groups['action'].Value)
            if ($action -match '(?i)(/download|download\?)') {
                $downloadPageUri = [Uri]::new([Uri]$itchPurchaseUrl, $action)
                break
            }
        }
    }

    if (-not $downloadPageUri) {
        throw 'The official itch.io page did not expose a download endpoint in its HTML.'
    }

    Write-Host "Resolved official Kenney free-download page: $downloadPageUri"
    $downloadPage = Invoke-WebRequest -Uri $downloadPageUri.AbsoluteUri -Headers $webHeaders -MaximumRedirection 10

    foreach ($match in [regex]::Matches($downloadPage.Content, $anchorPattern)) {
        $href = [System.Net.WebUtility]::HtmlDecode($match.Groups['href'].Value)
        if ($href -match '(?i)\.zip(?:[?#]|$)|itch\.zone/.+/(?:download|file)') {
            $candidate = [Uri]::new($downloadPageUri, $href).AbsoluteUri
            if (-not $uiUrls.Contains($candidate)) { $uiUrls.Add($candidate) }
        }
    }

    # Some itch.io download pages expose the file as a form action rather than
    # an anchor. Include only download/file actions, never payment actions.
    $formPattern = '(?is)<form\b[^>]*action\s*=\s*["''](?<action>[^"'']+)["'']'
    foreach ($match in [regex]::Matches($downloadPage.Content, $formPattern)) {
        $action = [System.Net.WebUtility]::HtmlDecode($match.Groups['action'].Value)
        if ($action -match '(?i)download|file') {
            $candidate = [Uri]::new($downloadPageUri, $action).AbsoluteUri
            if (-not $uiUrls.Contains($candidate)) { $uiUrls.Add($candidate) }
        }
    }
} catch {
    Write-Warning "Could not resolve Kenney's official itch.io download page: $($_.Exception.Message)"
}

# Keep the current official Kenney page as a final source of versioned URLs.
try {
    $assetPage = Invoke-WebRequest -Uri 'https://kenney.nl/assets/ui-pack' -Headers $webHeaders -MaximumRedirection 10
    $archiveMatches = [regex]::Matches(
        $assetPage.Content,
        'https://kenney\.nl/media/pages/assets/ui-pack/[^"''\s<>]+/kenney_ui-pack\.zip'
    )
    foreach ($match in $archiveMatches) {
        if (-not $uiUrls.Contains($match.Value)) { $uiUrls.Add($match.Value) }
    }
} catch {
    Write-Warning "Could not inspect Kenney's asset page: $($_.Exception.Message)"
}

$uiDownloaded = $false
foreach ($uiUrl in $uiUrls) {
    if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
    Write-Host "Trying Kenney UI Pack source: $uiUrl"
    try {
        Invoke-WebRequest -Uri $uiUrl -Headers $webHeaders -OutFile $uiZip -MaximumRedirection 10
    } catch {
        Write-Warning "Download attempt failed for $uiUrl : $($_.Exception.Message)"
        continue
    }

    if (-not (Test-Path $uiZip)) { continue }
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
    throw "Kenney UI Pack download failed. Resolved $($uiUrls.Count) candidate URL(s) from the official Kenney/itch.io pages, but none returned a valid ZIP."
}

Expand-Archive -LiteralPath $uiZip -DestinationPath $uiExpanded -Force
$uiFiles = Get-ChildItem -LiteralPath $uiExpanded -Recurse -File |
    Where-Object { $_.Extension.ToLowerInvariant() -in @('.png', '.svg', '.ttf', '.txt') }
if (-not $uiFiles) { throw 'No PNG/SVG/font/license files were found in Kenney UI Pack.' }
$uiDestination = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/UI/Kenney'
New-Item -ItemType Directory -Force -Path $uiDestination | Out-Null
foreach ($file in $uiFiles) {
    $relative = $file.FullName.Substring($uiExpanded.Length).TrimStart([char[]]@(92, 47))
    $target = Join-Path $uiDestination $relative
    $targetDirectory = Split-Path -Parent $target
    New-Item -ItemType Directory -Force -Path $targetDirectory | Out-Null
    Copy-Item -LiteralPath $file.FullName -Destination $target -Force
}
@'
Kenney UI Pack.
Source: https://kenney.nl/assets/ui-pack
Official creator download page: https://kenney-assets.itch.io/ui-pack
License: CC0 1.0 Universal.
'@ | Set-Content -LiteralPath (Join-Path $uiDestination 'LICENSES.txt') -Encoding UTF8
Write-Host "Installed $($uiFiles.Count) Kenney UI files."
