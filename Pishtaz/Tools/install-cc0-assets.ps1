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
