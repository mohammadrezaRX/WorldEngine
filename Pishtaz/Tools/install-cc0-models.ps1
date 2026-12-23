$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$root = Join-Path $env:GITHUB_WORKSPACE 'Pishtaz/Assets/Imported/Models'
$models = @(
    @{ RelativePath = 'Vehicles/race-car-red.glb'; Url = 'https://3d.verdagris.com/assets/race-car-red/model.glb'; Source = 'Kenney Racing Kit - Race Car Red' },
    @{ RelativePath = 'Environment/tree-large.glb'; Url = 'https://3d.verdagris.com/assets/tree-large-racing-kit/model.glb'; Source = 'Kenney Racing Kit - Tree Large' },
    @{ RelativePath = 'Environment/light-post-modern.glb'; Url = 'https://3d.verdagris.com/assets/light-post-modern/model.glb'; Source = 'Kenney Racing Kit - Light Post Modern' },
    @{ RelativePath = 'Environment/billboard-low.glb'; Url = 'https://3d.verdagris.com/assets/billboard-low/model.glb'; Source = 'Kenney Racing Kit - Billboard Low' },
    @{ RelativePath = 'Environment/grand-stand.glb'; Url = 'https://3d.verdagris.com/assets/grand-stand/model.glb'; Source = 'Kenney Racing Kit - Grand Stand' },
    @{ RelativePath = 'Environment/pits-garage.glb'; Url = 'https://3d.verdagris.com/assets/pits-garage/model.glb'; Source = 'Kenney Racing Kit - Pits Garage' },
    @{ RelativePath = 'Environment/banner-tower-green.glb'; Url = 'https://3d.verdagris.com/assets/banner-tower-green/model.glb'; Source = 'Kenney Racing Kit - Banner Tower Green' },
    @{ RelativePath = 'Environment/banner-tower-red.glb'; Url = 'https://3d.verdagris.com/assets/banner-tower-red/model.glb'; Source = 'Kenney Racing Kit - Banner Tower Red' },
    @{ RelativePath = 'Environment/barrier-wall.glb'; Url = 'https://3d.verdagris.com/assets/barrier-wall/model.glb'; Source = 'Kenney Racing Kit - Barrier Wall' },
    @{ RelativePath = 'Environment/fence-straight.glb'; Url = 'https://3d.verdagris.com/assets/fence-straight/model.glb'; Source = 'Kenney Racing Kit - Fence Straight' },
    @{ RelativePath = 'Environment/grand-stand-awning.glb'; Url = 'https://3d.verdagris.com/assets/grand-stand-awning/model.glb'; Source = 'Kenney Racing Kit - Grand Stand Awning' },
    @{ RelativePath = 'Environment/grand-stand-covered.glb'; Url = 'https://3d.verdagris.com/assets/grand-stand-covered/model.glb'; Source = 'Kenney Racing Kit - Grand Stand Covered' },
    @{ RelativePath = 'Environment/pits-office-roof.glb'; Url = 'https://3d.verdagris.com/assets/pits-office-roof/model.glb'; Source = 'Kenney Racing Kit - Pits Office Roof' },
    @{ RelativePath = 'Environment/tent-long.glb'; Url = 'https://3d.verdagris.com/assets/tent-long/model.glb'; Source = 'Kenney Racing Kit - Tent Long' },
    @{ RelativePath = 'Environment/tent.glb'; Url = 'https://3d.verdagris.com/assets/tent-racing-kit/model.glb'; Source = 'Kenney Racing Kit - Tent' },
    @{ RelativePath = 'Environment/tree-pine.glb'; Url = 'https://3d.verdagris.com/assets/tree-pine/model.glb'; Source = 'Kenney Toy Car Kit - Tree Pine' },
    @{ RelativePath = 'Environment/tree-small.glb'; Url = 'https://3d.verdagris.com/assets/tree-small-racing-kit/model.glb'; Source = 'Kenney Racing Kit - Tree Small' }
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
The imported models below are redistributed in their original GLB format.
All listed assets are CC0 1.0 and may be used in the game without attribution.
- Vehicles/race-car-red.glb — Race Car Red (Kenney Racing Kit)
- Environment/tree-large.glb — Tree Large (Kenney Racing Kit)
- Environment/light-post-modern.glb — Light Post Modern (Kenney Racing Kit)
- Environment/billboard-low.glb — Billboard Low (Kenney Racing Kit)
- Environment/grand-stand.glb — Grand Stand (Kenney Racing Kit)
- Environment/pits-garage.glb — Pits Garage (Kenney Racing Kit)
- Environment/banner-tower-green.glb — Banner Tower Green (Kenney Racing Kit)
- Environment/banner-tower-red.glb — Banner Tower Red (Kenney Racing Kit)
- Environment/barrier-wall.glb — Barrier Wall (Kenney Racing Kit)
- Environment/fence-straight.glb — Fence Straight (Kenney Racing Kit)
- Environment/grand-stand-awning.glb — Grand Stand Awning (Kenney Racing Kit)
- Environment/grand-stand-covered.glb — Grand Stand Covered (Kenney Racing Kit)
- Environment/pits-office-roof.glb — Pits Office Roof (Kenney Racing Kit)
- Environment/tent-long.glb — Tent Long (Kenney Racing Kit)
- Environment/tent.glb — Tent (Kenney Racing Kit)
- Environment/tree-pine.glb — Tree Pine (Kenney Toy Car Kit)
- Environment/tree-small.glb — Tree Small (Kenney Racing Kit)
Source catalogue: https://3d.verdagris.com/
License: https://creativecommons.org/publicdomain/zero/1.0/
'@ | Set-Content -LiteralPath (Join-Path $root 'LICENSES.txt') -Encoding UTF8
