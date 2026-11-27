#requires -Version 7.0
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
    'Game/Cars/206.cin'
    'Game/Cars/206a1.bfl'
    'Game/Cars/206a1L.c3d'
    'Game/Cars/206a1N.c3d'
    'Game/Cars/206a1S.c3d'
    'Game/Tracks/Finland/fin01hi.bfl'
    'Game/Tracks/Finland/finhit.bfl'
    'SetupRep/1024/common.bfl'
    'SetupRep/1024/finDay1.bfl'
    'SetupRep/640/common.bfl'
    'Sounds/Car/206.bfl'
    'Sounds/surface.bfl'
)) {
    $files[$file] = Join-Path $Game $file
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
$env:CMR2_DEMO_ASSETS = $bundle
$env:CMR2_DEMO_ASSET_VERSION = (Get-FileHash -LiteralPath $bundle).Hash.Substring(0, 16).ToLowerInvariant()
$env:CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS = '-C target-feature=+crt-static'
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
}

$null = New-Item -ItemType Directory -Path $release -Force
$exe = Join-Path $release $name
$temporary = Join-Path $release "demo-$PID.tmp"
try {
    Copy-Item -LiteralPath (Join-Path $build "$target/release/cmr2-import.exe") -Destination $temporary
    [IO.File]::Move($temporary, $exe, $true)
} finally {
    if (Test-Path -LiteralPath $temporary) {
        Remove-Item -LiteralPath $temporary
    }
}
Get-Item -LiteralPath $exe
