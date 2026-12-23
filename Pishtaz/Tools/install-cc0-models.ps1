$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$root = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/Models'
$models = @(
    @{ RelativePath = 'Vehicles/race-car-red.glb'; Url = 'https://3d.verdagris.com/assets/race-car-red/model.glb'; Source = 'Kenney Racing Kit - Race Car Red' },
    @{ RelativePath = 'Environment/tree-large.glb'; Url = 'https://3d.verdagris.com/assets/tree-large-racing-kit/model.glb'; Source = 'Kenney Racing Kit - Tree Large' },
    @{ RelativePath = 'Environment/light-post-modern.glb'; Url = 'https://3d.verdagris.com/assets/light-post-modern/model.glb'; Source = 'Kenney Racing Kit - Light Post Modern' },
    @{ RelativePath = 'Environment/billboard-low.glb'; Url = 'https://3d.verdagris.com/assets/billboard-low/model.glb'; Source = 'Kenney Racing Kit - Billboard Low' },
    @{ RelativePath = 'Environment/grand-stand.glb'; Url = 'https://3d.verdagris.com/assets/grand-stand/model.glb'; Source = 'Kenney Racing Kit - Grand Stand' },
    @{ RelativePath = 'Environment/pits-garage.glb'; Url = 'https://3d.verdagris.com/assets/pits-garage/model.glb'; Source = 'Kenney Racing Kit - Pits Garage' }
)

foreach ($model in $models) {
    $destination = Join-Path $root $model.RelativePath
    $directory = Split-Path -Parent $destination
    New-Item -ItemType Directory -Force -Path $directory | Out-Null
    Invoke-WebRequest -Uri $model.Url -OutFile $destination -Headers @{ 'User-Agent' = 'Pishtaz-Asset-Installer/1.0' }
    $bytes = [System.IO.File]::ReadAllBytes($destination)
    if ($bytes.Length -lt 20 -or
        [System.Text.Encoding]::ASCII.GetString($bytes, 0, 4) -ne 'glTF') {
        throw "Downloaded model is not a valid GLB: $($model.RelativePath)"
    }
    $version = [BitConverter]::ToUInt32($bytes, 4)
    if ($version -ne 2) { throw "Unsupported GLB version $version for $($model.RelativePath)" }
    Write-Host "Installed $($model.RelativePath) ($($bytes.Length) bytes) from $($model.Source)"
}

@'
All models below are from Kenney Racing Kit and are licensed CC0 1.0.
The model files are redistributed in their original GLB format.
- Vehicles/race-car-red.glb — Race Car Red
- Environment/tree-large.glb — Tree Large
- Environment/light-post-modern.glb — Light Post Modern
- Environment/billboard-low.glb — Billboard Low
- Environment/grand-stand.glb — Grand Stand
- Environment/pits-garage.glb — Pits Garage
Source catalogue: https://3d.verdagris.com/
Original pack: https://kenney.nl/assets/racing-kit
License: https://creativecommons.org/publicdomain/zero/1.0/
'@ | Set-Content -LiteralPath (Join-Path $root 'LICENSES.txt') -Encoding UTF8
