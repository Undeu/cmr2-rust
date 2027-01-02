<#
.SYNOPSIS
    Enchaîne les contrôles qualité du dépôt cmr2-rust (Rust, Clippy, Python, assets célestes, SDK voitures).
.PARAMETER BuildRelease
    Recompile aussi l'exécutable release (--locked) avant les vérifications --check-car.
.PARAMETER StrictClippy
    Active -D warnings sur cargo clippy.
#>
[CmdletBinding()]
param(
    [switch] $BuildRelease,
    [switch] $StrictClippy
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
Push-Location $project

$previousLibclang = $env:LIBCLANG_PATH
if (-not $env:LIBCLANG_PATH) {
    $localClang = Join-Path $project 'target/acoustics-tools/clang/native'
    if (Test-Path -LiteralPath (Join-Path $localClang 'libclang.dll') -PathType Leaf) {
        $env:LIBCLANG_PATH = $localClang
    }
}

function Invoke-Step {
    param(
        [string] $Title,
        [scriptblock] $Action
    )
    Write-Host "`n=== $Title ===" -ForegroundColor Cyan
    & $Action
    if ($LASTEXITCODE -ne 0) {
        throw "Échec à l'étape : $Title (code $LASTEXITCODE)"
    }
}

try {
    Invoke-Step '1. Tests Rust (workspace)' {
        cargo test --workspace
    }

    Invoke-Step '2. Cargo Clippy (workspace)' {
        if ($StrictClippy) {
            cargo clippy --workspace -- -D warnings
        } else {
            cargo clippy --workspace
        }
    }

    Invoke-Step '3. Tests Python SDK & outils (unittest)' {
        python -m unittest discover -s tools/tests -p "test_*.py" -v
    }

    Invoke-Step '4. Vérification SHA-256 des assets célestes' {
        python tools/prepare_celestial_assets.py --verify-only
    }

    if ($BuildRelease) {
        Invoke-Step '5. Build release (--locked)' {
            cargo build --release --locked
        }
    }

    $exe = Join-Path $project 'target/release/cmr2-import.exe'
    if (Test-Path -LiteralPath $exe -PathType Leaf) {
        $phonon = Join-Path $project 'target/release/phonon.dll'
        if (-not (Test-Path -LiteralPath $phonon -PathType Leaf)) {
            throw "phonon.dll introuvable à côté de $exe"
        }
        Invoke-Step '6. Validation SDK voitures (--check-car 205, 206, escort, focus, focus99, impreza, lancer, metro, mini, puma, sierra, stratos)' {
            foreach ($car in @('205', '206', 'escort', 'focus', 'focus99', 'impreza', 'lancer', 'metro', 'mini', 'puma', 'sierra', 'stratos')) {
                & $exe --check-car $car
                if ($LASTEXITCODE -ne 0) {
                    throw "--check-car $car a échoué (code $LASTEXITCODE)"
                }
            }
        }
    } else {
        Write-Host "`n[Info] $exe absent : --check-car ignoré (passer -BuildRelease pour compiler)." -ForegroundColor Yellow
    }

    Write-Host "`n[OK] Tous les contrôles du dépôt ont réussi." -ForegroundColor Green
} finally {
    $env:LIBCLANG_PATH = $previousLibclang
    Pop-Location
}
