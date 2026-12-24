$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

# Stable archive uploaded by Kenney to OpenGameArt, with official Kenney
# download URLs retained as fallbacks. Every candidate must match the pinned
# archive length and SHA-256, so an HTML error page or a changed asset is rejected.
$downloadUrls = @(
    'https://opengameart.org/sites/default/files/kenney_ui-pack.zip',
    'https://kenney.nl/media/pages/assets/ui-pack/af874291da-1718203990/kenney_ui-pack.zip',
    'https://kenney.nl/media/pages/assets/ui-pack/f651646eab-1718203990/kenney_ui-pack.zip'
)
$expectedBytes = 1229750
$expectedSha256 = 'a8a14a234911eb648c062622915c93e79e94e97cb7f9f375a70f6617f1174318'

$uiZip = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack.zip'
$uiExpanded = Join-Path $env:RUNNER_TEMP 'kenney_ui-pack-expanded'
if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
if (Test-Path $uiExpanded) { Remove-Item $uiExpanded -Recurse -Force }

$headers = @{
    'User-Agent' = 'Pishtaz-Asset-Installer/1.0 (+https://github.com/mohammadrezaRX/WorldEngine)'
}
$downloaded = $false

foreach ($url in $downloadUrls) {
    if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
    Write-Host "Downloading Kenney UI Pack from: $url"

    try {
        Invoke-WebRequest -Uri $url -Headers $headers -OutFile $uiZip -MaximumRedirection 10

        if (-not (Test-Path $uiZip)) {
            throw 'The server did not create an archive file.'
        }

        $actualBytes = (Get-Item -LiteralPath $uiZip).Length
        if ($actualBytes -ne $expectedBytes) {
            throw "Unexpected archive size: $actualBytes bytes (expected $expectedBytes)."
        }

        $actualSha256 = (Get-FileHash -LiteralPath $uiZip -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($actualSha256 -ne $expectedSha256) {
            throw "Archive SHA-256 mismatch: $actualSha256."
        }

        $signature = [System.IO.File]::ReadAllBytes($uiZip)
        if ($signature.Length -lt 4 -or [System.Text.Encoding]::ASCII.GetString($signature, 0, 2) -ne 'PK') {
            throw 'The downloaded response is not a ZIP archive.'
        }

        Write-Host "Verified Kenney UI Pack: $actualBytes bytes, SHA-256 $actualSha256."
        $downloaded = $true
        break
    }
    catch {
        Write-Warning "Rejected download from $url : $($_.Exception.Message)"
        if (Test-Path $uiZip) { Remove-Item $uiZip -Force }
    }
}

if (-not $downloaded) {
    throw 'Kenney UI Pack could not be downloaded from any pinned source with the expected SHA-256.'
}

Expand-Archive -LiteralPath $uiZip -DestinationPath $uiExpanded -Force
$licenseFiles = @(Get-ChildItem -LiteralPath $uiExpanded -Recurse -File |
    Where-Object { $_.Name -match '^(license|licence)(\.txt)?$' })
if ($licenseFiles.Count -eq 0) {
    throw 'The verified archive does not contain its license file.'
}

$licenseText = ($licenseFiles | ForEach-Object { Get-Content -LiteralPath $_.FullName -Raw }) -join [Environment]::NewLine
if ($licenseText -notmatch '(?i)Creative Commons Zero|\bCC0\b') {
    throw 'The archive license file does not identify CC0.'
}

$uiFiles = @(Get-ChildItem -LiteralPath $uiExpanded -Recurse -File |
    Where-Object { $_.Extension.ToLowerInvariant() -in @('.png', '.svg', '.ttf', '.txt') })
$pngCount = @($uiFiles | Where-Object { $_.Extension -ieq '.png' }).Count
if ($pngCount -lt 100) {
    throw "The archive contained only $pngCount PNG files; expected a complete UI pack."
}

$uiDestination = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/UI/Kenney'
if (Test-Path $uiDestination) {
    Remove-Item -LiteralPath $uiDestination -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $uiDestination | Out-Null

foreach ($file in $uiFiles) {
    $relative = $file.FullName.Substring($uiExpanded.Length).TrimStart([char[]]@(92, 47))
    $target = Join-Path $uiDestination $relative
    $targetDirectory = Split-Path -Parent $target
    New-Item -ItemType Directory -Force -Path $targetDirectory | Out-Null
    Copy-Item -LiteralPath $file.FullName -Destination $target -Force
}

@'
Kenney UI Pack (UI Pack 2.0).
Creator: Kenney (Kenney.nl).
Original asset page: https://kenney.nl/assets/ui-pack
Stable creator-uploaded archive: https://opengameart.org/content/ui-pack
Archive download: https://opengameart.org/sites/default/files/kenney_ui-pack.zip
License: CC0 1.0 Universal. The archive's own License.txt is preserved.
Verified archive size: 1,229,750 bytes.
Verified archive SHA-256: a8a14a234911eb648c062622915c93e79e94e97cb7f9f375a70f6617f1174318
'@ | Set-Content -LiteralPath (Join-Path $uiDestination 'SOURCE.txt') -Encoding UTF8

Write-Host "Installed $($uiFiles.Count) Kenney UI files ($pngCount PNG sprites)."
