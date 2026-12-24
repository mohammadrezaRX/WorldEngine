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
    @{ RelativePath = 'Environment/tree-small.glb'; Url = 'https://3d.verdagris.com/assets/tree-small-racing-kit/model.glb'; Source = 'Kenney Racing Kit - Tree Small' },

    # Generic CC0 stand-ins: these are NOT exact Peugeot/IKCO/Saipa production models.
    @{ RelativePath = 'Vehicles/GenericCC0/white-sedan.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/56957640d078894edc7f75d9aa624ad19cdc2917ba0b2634a60c157ec0c35884'; Source = 'Mint - White Car (CC0 1.0)' },
    @{ RelativePath = 'Vehicles/GenericCC0/beige-sedan.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/87f2d52aeb9a6faae090e6f7262484f90f7bb3572e90dfbfe8fb4d60b31fd77d'; Source = 'Mint - Beige Sedan Car (CC0 1.0)' },
    @{ RelativePath = 'Vehicles/GenericCC0/gray-station-wagon.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/a59d09a355b4f8795de2553823af69845332dc06c9949f6e5d52093811ecf702'; Source = 'Mint - Gray Station Wagon (CC0 1.0)' },
    @{ RelativePath = 'Vehicles/GenericCC0/red-sedan.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/b3129206b0b55c25897905177871f56214f4cbbfef4bfd059ea48ee2820ef6ce'; Source = 'Mint - Red Sedan Car (CC0 1.0)' },
    @{ RelativePath = 'Vehicles/GenericCC0/yellow-sedan.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/90463f87d15abc1a8e7ff3ea481628ffe7874cf767db20fead9026de8da26ee3'; Source = 'Mint - Yellow Sedan Car (CC0 1.0)' },
    @{ RelativePath = 'Vehicles/GenericCC0/orange-sedan.glb'; Url = 'https://cdn.mint.gg/owned-artifacts/d210d7d4b9da95c10ca6a9920d4c39f07fec19948acdf397dbb04a48fb282532'; Source = 'Mint - Orange Sedan Car (CC0 1.0)' }
)

foreach ($model in $models) {
    $destination = Join-Path $root $model.RelativePath
    $directory = Split-Path -Parent $destination
    New-Item -ItemType Directory -Force -Path $directory | Out-Null
    Invoke-WebRequest -Uri $model.Url -OutFile $destination -Headers @{ 'User-Agent' = 'Pishtaz-Asset-Installer/1.0' }

    $bytes = [System.IO.File]::ReadAllBytes($destination)
    if ($bytes.Length -lt 24 -or
        [System.Text.Encoding]::ASCII.GetString($bytes, 0, 4) -ne 'glTF') {
        throw "Downloaded model is not a valid GLB: $($model.RelativePath)"
    }
    $version = [BitConverter]::ToUInt32($bytes, 4)
    $declaredLength = [BitConverter]::ToUInt32($bytes, 8)
    $jsonLength = [BitConverter]::ToUInt32($bytes, 12)
    $jsonType = [BitConverter]::ToUInt32($bytes, 16)
    if ($version -ne 2 -or $declaredLength -ne $bytes.Length -or
        $jsonType -ne 0x4E4F534A -or $jsonLength -lt 2 -or
        20 + $jsonLength -gt $bytes.Length) {
        throw "Invalid GLB 2.0 header or JSON chunk: $($model.RelativePath)"
    }
    $jsonText = [System.Text.Encoding]::UTF8.GetString($bytes, 20, $jsonLength).TrimEnd([char]0, [char]32)
    $document = $jsonText | ConvertFrom-Json
    if ($document.asset.version -ne '2.0' -or $null -eq $document.meshes -or $document.meshes.Count -lt 1) {
        throw "GLB has no valid glTF 2.0 mesh document: $($model.RelativePath)"
    }
    Write-Host "Validated $($model.RelativePath) ($($bytes.Length) bytes) from $($model.Source)"
}

@'
Kenney Racing Kit models are licensed CC0 1.0.
- Vehicles/race-car-red.glb — Race Car Red
- Environment/tree-large.glb — Tree Large
- Environment/light-post-modern.glb — Light Post Modern
- Environment/billboard-low.glb — Billboard Low
- Environment/grand-stand.glb — Grand Stand
- Environment/pits-garage.glb — Pits Garage
Source: https://kenney.nl/assets/racing-kit
Catalogue: https://3d.verdagris.com/

Generic vehicle alternatives below are original Mint models dedicated under CC0 1.0.
They are generic vehicle designs, NOT accurate reproductions of the named Iranian cars.
- Vehicles/GenericCC0/white-sedan.glb — White Car; https://mint.gg/free-3d-models/white-car
- Vehicles/GenericCC0/beige-sedan.glb — Beige Sedan Car; https://mint.gg/free-3d-models/beige-sedan-car
- Vehicles/GenericCC0/gray-station-wagon.glb — Gray Station Wagon; https://mint.gg/free-3d-models/gray-station-wagon
- Vehicles/GenericCC0/red-sedan.glb — Red Sedan Car; https://mint.gg/free-3d-models/red-sedan-car
- Vehicles/GenericCC0/yellow-sedan.glb — Yellow Sedan Car; https://mint.gg/free-3d-models/yellow-sedan-car
- Vehicles/GenericCC0/orange-sedan.glb — Orange Sedan Car; https://mint.gg/free-3d-models/orange-sedan-car
License for all Mint models: CC0 1.0 Universal; commercial use, modification and redistribution permitted.
License text: https://creativecommons.org/publicdomain/zero/1.0/

Note: the Mint vehicles are static single-mesh GLBs with embedded textures. Their wheels are not separate animated nodes; separate wheel visuals/rigging are still required for the game's independently simulated wheel physics.
'@ | Set-Content -LiteralPath (Join-Path $root 'LICENSES.txt') -Encoding UTF8
