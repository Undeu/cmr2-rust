[CmdletBinding()]
param(
    [string] $Game = $env:CMR2_GAME,
    [string] $FFmpeg = $env:CMR2_FFMPEG
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$target = 'x86_64-pc-windows-msvc'
$build = Join-Path $project 'target/demo-build'
$release = Join-Path $project 'release-demo'
$name = 'Colin McRae Rally 2 - Demo.exe'
$zipName = 'Colin McRae Rally 2 - Demo.zip'

if (!$Game) {
    $Game = Join-Path ${env:ProgramFiles(x86)} 'Codemasters/Colin McRae Rally 2'
}
$Game = (Resolve-Path -LiteralPath $Game).Path
if (!$FFmpeg) {
    $FFmpeg = (Get-Command ffmpeg.exe -ErrorAction SilentlyContinue).Source
}
if (!$FFmpeg) {
    $FFmpeg = (Get-ChildItem "$project/target/frontend-tools/imageio_ffmpeg/binaries/ffmpeg-*.exe" -ErrorAction SilentlyContinue |
        Select-Object -First 1 -ExpandProperty FullName)
}
if (!$FFmpeg) {
    throw 'Indiquer le chemin de FFmpeg avec -FFmpeg ou CMR2_FFMPEG.'
}

$files = [ordered]@{}
foreach ($file in @(
    'FrontEnd/common.bfl'
    'FrontEnd/exittexture.tga'
    'FrontEnd/res1024.bfl'
    'CountrySpecific/Europe/FEres1024E.bfl'
    'Game/Bigfiles/com1024.bfl'
    'Game/Bigfiles/common.bfl'
    'Game/Tracks/Aus/aus01hi.bfl'
    'Game/Tracks/Aus/aushit.bfl'
    'Game/Tracks/Finland/finhit.bfl'
    'Game/Tracks/France/fra01hi.bfl'
    'Game/Tracks/France/frahit.bfl'
    'Game/Tracks/Greece/grehit.bfl'
    'Game/Tracks/Italy/ita01hi.bfl'
    'Game/Tracks/Italy/itahit.bfl'
    'Game/Tracks/Kenya/ken01hi.bfl'
    'Game/Tracks/Kenya/kenhit.bfl'
    'Game/Tracks/Sweden/swe01hi.bfl'
    'Game/Tracks/Sweden/swehit.bfl'
    'Game/Tracks/Uk/uk01hi.bfl'
    'Game/Tracks/Uk/ukhit.bfl'
    'SetupRep/1024/common.bfl'
    'SetupRep/640/common.bfl'
    'Sounds/surface.bfl'
)) {
    $files[$file] = Join-Path $Game $file
}
for ($stage = 1; $stage -le 10; $stage++) {
    $num = '{0:D2}' -f $stage
    $entry = "Game/Tracks/Finland/fin${num}hi.bfl"
    $files[$entry] = Join-Path $Game $entry
}
for ($stage = 1; $stage -le 11; $stage++) {
    $num = '{0:D2}' -f $stage
    $entry = "Game/Tracks/Greece/gre${num}hi.bfl"
    $files[$entry] = Join-Path $Game $entry
}
foreach ($code in 'aus', 'fin', 'fra', 'gre', 'ita', 'ken', 'swe', 'uk') {
    for ($day = 1; $day -le 3; $day++) {
        $entry = "SetupRep/1024/${code}Day${day}.bfl"
        $files[$entry] = Join-Path $Game $entry
    }
}

$sdk206 = Join-Path $project 'target/exports/car-sdk/206'
if (!(Test-Path -LiteralPath (Join-Path $sdk206 'car.json') -PathType Leaf)) {
    Write-Host "Profil SDK 206 absent : export automatique vers $sdk206"
    $exporter = Join-Path $project 'target/release/cmr2-import.exe'
    if (Test-Path -LiteralPath $exporter -PathType Leaf) {
        & $exporter --export-206-sdk-profile $sdk206
    } else {
        $syncBuild = Join-Path $PSScriptRoot 'Sync-Build.ps1'
        & $syncBuild run --release --locked -- --export-206-sdk-profile $sdk206
    }
    if ($LASTEXITCODE -ne 0 -or !(Test-Path -LiteralPath (Join-Path $sdk206 'car.json') -PathType Leaf)) {
        throw "Export automatique du profil SDK 206 impossible vers $sdk206."
    }
}

$sdkCars = [ordered]@{
    '205'     = Join-Path $project 'cars/205'
    '206'     = $sdk206
    'escort'  = Join-Path $project 'cars/escort'
    'focus'   = Join-Path $project 'cars/focus'
    'focus99' = Join-Path $project 'cars/focus99'
    'impreza' = Join-Path $project 'cars/impreza'
    'lancer'  = Join-Path $project 'cars/lancer'
    'metro'   = Join-Path $project 'cars/metro'
    'mini'    = Join-Path $project 'cars/mini'
    'puma'    = Join-Path $project 'cars/puma'
    'sierra'  = Join-Path $project 'cars/sierra'
    'stratos' = Join-Path $project 'cars/stratos'
}
foreach ($carEntry in $sdkCars.GetEnumerator()) {
    $id = $carEntry.Key
    $sdkCar = (Resolve-Path -LiteralPath $carEntry.Value).Path
    $car = Get-Content -LiteralPath (Join-Path $sdkCar 'car.json') -Raw | ConvertFrom-Json
    foreach ($file in Get-ChildItem -LiteralPath $sdkCar -File -Recurse) {
        if ($file.Extension -ieq '.md') {
            continue
        }
        $relative = $file.FullName.Substring($sdkCar.Length + 1).Replace('\', '/')
        $files["SdkCars/$id/$relative"] = $file.FullName
    }
    if ($car.model -and $car.model.type -eq 'installed') {
        $stem = $car.model.stem
        foreach ($file in "Game/Cars/${stem}N.c3d", "Game/Cars/$stem.bfl") {
            $files[$file] = Join-Path $Game $file
        }
    }
    if ($car.installed_sound -and !(Test-Path -LiteralPath (Join-Path $sdkCar 'sound') -PathType Container)) {
        $file = "Sounds/Car/$($car.installed_sound).bfl"
        $files[$file] = Join-Path $Game $file
    }
    if ($car.installed_exhaust) {
        $file = "Game/Cars/$($car.installed_exhaust).cin"
        $files[$file] = Join-Path $Game $file
    }
    if ($car.wheel_variants) {
        $file = "Game/Cars/$($car.wheel_variants.texture_stem).bfl"
        $files[$file] = Join-Path $Game $file
        foreach ($stem in $car.wheel_variants.models) {
            $file = "Game/Cars/$stem.c3d"
            $files[$file] = Join-Path $Game $file
        }
    }
}

foreach ($language in 'english', 'french', 'german', 'italian', 'spanish') {
    foreach ($file in "${language}text.bfl", "${language}speech.bfl", "credits_$language.txt") {
        $entry = "CountrySpecific/Europe/$file"
        $files[$entry] = Join-Path $Game $entry
    }
}
foreach ($source in $files.Values) {
    if (!(Test-Path -LiteralPath $source -PathType Leaf)) {
        throw "Ressource originale introuvable : $source"
    }
}

$null = New-Item -ItemType Directory -Path $build -Force
$music = Join-Path $build 'select1.ogg'
& $FFmpeg -nostdin -v error -y -i (Join-Path $Game 'Sounds/Music/select1.adp') -map_metadata -1 -fflags +bitexact -c:a libvorbis -q:a 5 $music
if ($LASTEXITCODE -ne 0) {
    throw 'Conversion de la musique impossible.'
}
$files['Sounds/Music/select1.ogg'] = $music

# Même répertoire de fin de fichier que les BFL lus par le jeu.
$bundle = Join-Path $build 'assets.bfl'
$stream = [IO.File]::Create($bundle)
$writer = [IO.BinaryWriter]::new($stream)
try {
    $entries = foreach ($entry in $files.GetEnumerator()) {
        $offset = [uint32]$stream.Position
        $bytes = [IO.File]::ReadAllBytes($entry.Value)
        $writer.Write($bytes)
        @{ Name = $entry.Key; Offset = $offset; Size = [uint32]$bytes.Length }
    }
    $directory = [uint32]$stream.Position
    foreach ($entry in $entries) {
        $bytes = [Text.Encoding]::UTF8.GetBytes($entry.Name)
        $writer.Write($entry.Size)
        $writer.Write($entry.Offset)
        $writer.Write([uint32]$bytes.Length)
        $writer.Write($bytes)
        $padding = (4 - ($bytes.Length % 4)) % 4
        $writer.Write([byte[]]::new($padding))
    }
    $writer.Write($directory)
} finally {
    $writer.Dispose()
}

$previousAssets = $env:CMR2_DEMO_ASSETS
$previousVersion = $env:CMR2_DEMO_ASSET_VERSION
$previousFlags = $env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS
$previousPath = $env:PATH
$previousLibclang = $env:LIBCLANG_PATH
$env:CMR2_DEMO_ASSETS = $bundle
$env:CMR2_DEMO_ASSET_VERSION = (Get-FileHash -LiteralPath $bundle).Hash.Substring(0, 16).ToLowerInvariant()
$env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS = '-C target-feature=+crt-static'
if (!$env:LIBCLANG_PATH) {
    $localClang = Join-Path $project 'target/acoustics-tools/clang/native'
    if (Test-Path -LiteralPath (Join-Path $localClang 'libclang.dll') -PathType Leaf) {
        $env:LIBCLANG_PATH = $localClang
    }
}
try {
    if (!(Get-Command cmake.exe -ErrorAction SilentlyContinue)) {
        $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
        if (Test-Path -LiteralPath $vswhere) {
            $cmake = & $vswhere -latest -products '*' -find 'Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe' |
                Select-Object -First 1
            if ($cmake) {
                $env:PATH = "$(Split-Path -Parent $cmake);$env:PATH"
            }
        }
    }
    cargo build --locked --release --features demo --target $target --target-dir $build --manifest-path (Join-Path $project 'Cargo.toml')
    if ($LASTEXITCODE -ne 0) {
        throw 'Compilation de la démo impossible.'
    }
} finally {
    $env:CMR2_DEMO_ASSETS = $previousAssets
    $env:CMR2_DEMO_ASSET_VERSION = $previousVersion
    $env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS = $previousFlags
    $env:PATH = $previousPath
    $env:LIBCLANG_PATH = $previousLibclang
}

$null = New-Item -ItemType Directory -Path $release -Force
$exe = Join-Path $release $name
$temporary = Join-Path $release "demo-$PID.tmp"
try {
    Copy-Item -LiteralPath (Join-Path $build "$target/release/cmr2-import.exe") -Destination $temporary
    Move-Item -LiteralPath $temporary -Destination $exe -Force
} finally {
    if (Test-Path -LiteralPath $temporary) {
        Remove-Item -LiteralPath $temporary
    }
}

$phononSource = Join-Path $build "$target/release/phonon.dll"
if (!(Test-Path -LiteralPath $phononSource -PathType Leaf)) {
    $phononSource = Join-Path $project 'target/release/phonon.dll'
}
if (!(Test-Path -LiteralPath $phononSource -PathType Leaf)) {
    throw 'phonon.dll introuvable après compilation.'
}
$phonon = Join-Path $release 'phonon.dll'
Copy-Item -LiteralPath $phononSource -Destination $phonon -Force

$zip = Join-Path $release $zipName
Compress-Archive -LiteralPath @($exe, $phonon) -DestinationPath $zip -CompressionLevel Optimal -Force

Get-Item -LiteralPath @($exe, $phonon, $zip)
