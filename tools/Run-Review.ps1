<#
.SYNOPSIS
    Lance une revue visuelle automatisee CMR2 avec timeout et verification des PNG produits.
.PARAMETER EnvVar
    Variable d'environnement du harnais de revue (ex. CMR2_FINISH_REVIEW).
.PARAMETER OutDir
    Dossier de sortie des captures (relatif a la racine du depot ou absolu).
.PARAMETER GameArgs
    Arguments passes a cmr2-import.exe (par defaut : --drive --stage finland-1).
.PARAMETER TimeoutSec
    Delai maximal d'attente en secondes avant arret force du processus (par defaut : 180).
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [string] $EnvVar,

    [Parameter(Mandatory)]
    [string] $OutDir,

    [string[]] $GameArgs = @('--drive', '--stage', 'finland-1'),

    [int] $TimeoutSec = 180
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$exe = Join-Path $repoRoot 'target/release/cmr2-import.exe'

if (-not (Test-Path -LiteralPath $exe -PathType Leaf)) {
    Write-Error "Executable introuvable : $exe (lancer .\tools\Sync-Build.ps1 build --release --locked d'abord)."
    exit 1
}

if ([System.IO.Path]::IsPathRooted($OutDir)) {
    $resolvedOutDir = $OutDir
} else {
    $resolvedOutDir = Join-Path $repoRoot $OutDir
}
$resolvedOutDir = [System.IO.Path]::GetFullPath($resolvedOutDir)

if (-not (Test-Path -LiteralPath $resolvedOutDir -PathType Container)) {
    New-Item -ItemType Directory -Path $resolvedOutDir -Force | Out-Null
}

$stdoutLog = Join-Path $resolvedOutDir '_stdout.log'
$stderrLog = Join-Path $resolvedOutDir '_stderr.log'
if (Test-Path -LiteralPath $stdoutLog) { Remove-Item -LiteralPath $stdoutLog -Force }
if (Test-Path -LiteralPath $stderrLog) { Remove-Item -LiteralPath $stderrLog -Force }

function Format-WindowsArgument {
    param([string] $Arg)
    if ($Arg.Length -eq 0) { return '""' }
    if ($Arg -notmatch '[\s"]') { return $Arg }
    $escaped = $Arg -replace '(\\*)"', '$1$1\"'
    $escaped = $escaped -replace '(\\+)$', '$1$1'
    return '"' + $escaped + '"'
}

$argLine = ($GameArgs | ForEach-Object { Format-WindowsArgument $_ }) -join ' '

$psi = New-Object System.Diagnostics.ProcessStartInfo
$psi.FileName = $exe
$psi.Arguments = $argLine
$psi.WorkingDirectory = $repoRoot
$psi.UseShellExecute = $false
$psi.CreateNoWindow = $true
$psi.RedirectStandardOutput = $true
$psi.RedirectStandardError = $true
$psi.EnvironmentVariables[$EnvVar] = $resolvedOutDir

$stdoutWriter = New-Object System.IO.StreamWriter($stdoutLog, $false, [System.Text.UTF8Encoding]::new($false))
$stderrWriter = New-Object System.IO.StreamWriter($stderrLog, $false, [System.Text.UTF8Encoding]::new($false))
$stdoutWriter.AutoFlush = $true
$stderrWriter.AutoFlush = $true

$proc = New-Object System.Diagnostics.Process
$proc.StartInfo = $psi

$stdoutHandler = [System.Diagnostics.DataReceivedEventHandler]{
    param($s, $e)
    if ($null -ne $e.Data) {
        $stdoutWriter.WriteLine($e.Data)
    }
}
$stderrHandler = [System.Diagnostics.DataReceivedEventHandler]{
    param($s, $e)
    if ($null -ne $e.Data) {
        $stderrWriter.WriteLine($e.Data)
    }
}

$proc.add_OutputDataReceived($stdoutHandler)
$proc.add_ErrorDataReceived($stderrHandler)

function Show-LogTail {
    param([string] $Label, [string] $Path, [int] $Lines = 30)
    if (Test-Path -LiteralPath $Path -PathType Leaf) {
        $content = Get-Content -LiteralPath $Path -Tail $Lines -ErrorAction SilentlyContinue
        if ($content) {
            Write-Host "--- $Label (last $Lines lines) ---" -ForegroundColor Yellow
            $content | ForEach-Object { Write-Host $_ }
        }
    }
}

try {
    Write-Host "[Run-Review] $EnvVar=$resolvedOutDir" -ForegroundColor Cyan
    Write-Host "[Run-Review] $exe $argLine (timeout ${TimeoutSec}s)" -ForegroundColor DarkGray

    if (-not $proc.Start()) {
        throw "Impossible de demarrer $exe"
    }
    $proc.BeginOutputReadLine()
    $proc.BeginErrorReadLine()

    $exited = $proc.WaitForExit($TimeoutSec * 1000)
    if (-not $exited) {
        Write-Host "[Run-Review] TIMEOUT apres ${TimeoutSec}s : arret force du processus." -ForegroundColor Red
        try { $proc.Kill() } catch {}
        try { $proc.WaitForExit(5000) | Out-Null } catch {}
        $stdoutWriter.Flush(); $stdoutWriter.Close()
        $stderrWriter.Flush(); $stderrWriter.Close()
        Show-LogTail 'STDOUT' $stdoutLog 30
        Show-LogTail 'STDERR' $stderrLog 30
        exit 124
    }

    # Flush async output readers after process exit
    $proc.WaitForExit()
    $stdoutWriter.Flush(); $stdoutWriter.Close()
    $stderrWriter.Flush(); $stderrWriter.Close()

    $exitCode = $proc.ExitCode
    if ($exitCode -ne 0) {
        Write-Host "[Run-Review] ECHEC (code $exitCode)." -ForegroundColor Red
        Show-LogTail 'STDOUT' $stdoutLog 30
        Show-LogTail 'STDERR' $stderrLog 30
        exit $exitCode
    }
} finally {
    if ($null -ne $stdoutWriter) { try { $stdoutWriter.Dispose() } catch {} }
    if ($null -ne $stderrWriter) { try { $stderrWriter.Dispose() } catch {} }
    if ($null -ne $proc) { try { $proc.Dispose() } catch {} }
}

$pngs = @(Get-ChildItem -LiteralPath $resolvedOutDir -Filter '*.png' -File -Recurse | Sort-Object FullName)
$hasIndex = Test-Path -LiteralPath (Join-Path $resolvedOutDir 'index.html') -PathType Leaf
$hasManifest = Test-Path -LiteralPath (Join-Path $resolvedOutDir 'manifest.json') -PathType Leaf

if ($pngs.Count -eq 0 -and -not ($hasIndex -or $hasManifest)) {
    Write-Host "[Run-Review] AVERTISSEMENT : aucun fichier .png (ni index.html/manifest.json) genere dans $resolvedOutDir" -ForegroundColor Yellow
    Show-LogTail 'STDOUT' $stdoutLog 20
    Show-LogTail 'STDERR' $stderrLog 20
    exit 2
}

Write-Host "[Run-Review] OK : $($pngs.Count) capture(s) PNG generee(s) dans $resolvedOutDir" -ForegroundColor Green
foreach ($png in $pngs) {
    Write-Host "  $($png.FullName)"
}
exit 0
