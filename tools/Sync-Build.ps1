# tools/Sync-Build.ps1
# Cargo wrapper that auto-commits and asynchronously pushes changes to GitHub on wip/live.

$repoRoot = Split-Path -Parent $PSScriptRoot
$lockFile = Join-Path $repoRoot ".git\sync-build-push.lock"
$againFile = Join-Path $repoRoot ".git\sync-build-push.again"
$errFile = Join-Path $repoRoot ".git\sync-build-push.err"
$logFile = Join-Path $repoRoot ".sync-build.log"
$maxFileBytes = 10MB

$env:GIT_TERMINAL_PROMPT = "0"
$env:GCM_INTERACTIVE = "never"

# --- Internal background push worker ---
if ($args.Count -ge 2 -and $args[0] -eq "--internal-push") {
    $targetBranch = $args[1]

    if (Test-Path $lockFile) {
        $existingPid = (Get-Content $lockFile -ErrorAction SilentlyContinue | Select-Object -First 1)
        if ($existingPid -match '^\d+$' -and (Get-Process -Id ([int]$existingPid) -ErrorAction SilentlyContinue)) {
            Set-Content -Path $againFile -Value "1" -Encoding Ascii -ErrorAction SilentlyContinue
            exit 0
        }
    }

    try {
        Set-Content -Path $lockFile -Value $PID -Encoding Ascii -ErrorAction Stop
        do {
            if (Test-Path $againFile) {
                Remove-Item $againFile -Force -ErrorAction SilentlyContinue
            }
            $pushOut = & git -C $repoRoot push -u origin $targetBranch 2>&1
            if ($LASTEXITCODE -ne 0) {
                $ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
                $msg = "[$ts] push failed (exit $LASTEXITCODE): $($pushOut -join ' | ')"
                Add-Content -Path $logFile -Value $msg -Encoding UTF8
                Set-Content -Path $errFile -Value $msg -Encoding UTF8 -ErrorAction SilentlyContinue
                break
            } else {
                if (Test-Path $errFile) {
                    Remove-Item $errFile -Force -ErrorAction SilentlyContinue
                }
            }
        } while (Test-Path $againFile)
    } catch {
        $ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
        $msg = "[$ts] worker exception: $($_.Exception.Message)"
        Add-Content -Path $logFile -Value $msg -Encoding UTF8
        Set-Content -Path $errFile -Value $msg -Encoding UTF8 -ErrorAction SilentlyContinue
    } finally {
        Remove-Item $lockFile -Force -ErrorAction SilentlyContinue
    }
    exit 0
}

# --- Main Cargo execution ---
if ($args.Count -eq 0) {
    Write-Host "Usage: .\tools\Sync-Build.ps1 <cargo args...>" -ForegroundColor Yellow
    exit 1
}

& cargo @args
$cargoExit = $LASTEXITCODE

# --- Git sync (never alters $cargoExit) ---
try {
    if (Test-Path $errFile) {
        $lastErr = (Get-Content $errFile -ErrorAction SilentlyContinue | Select-Object -First 1)
        if (-not [string]::IsNullOrWhiteSpace($lastErr)) {
            Write-Host "[Sync-Build] WARNING: previous background push failed -> $lastErr" -ForegroundColor Red
        }
    }

    $branch = (& git -C $repoRoot rev-parse --abbrev-ref HEAD 2>$null)
    if ($null -ne $branch) { $branch = $branch.Trim() }

    if ([string]::IsNullOrWhiteSpace($branch) -or $branch -eq "HEAD" -or $branch -eq "master" -or $branch -eq "main") {
        Write-Host "[Sync-Build] Auto-sync skipped on branch '$branch' (switch to 'wip/live')." -ForegroundColor DarkYellow
        exit $cargoExit
    }

    $gitOpMarkers = @(
        ".git\MERGE_HEAD",
        ".git\REBASE_HEAD",
        ".git\CHERRY_PICK_HEAD",
        ".git\rebase-merge",
        ".git\rebase-apply"
    )
    foreach ($marker in $gitOpMarkers) {
        if (Test-Path (Join-Path $repoRoot $marker)) {
            Write-Host "[Sync-Build] Auto-sync skipped: git operation in progress ($marker)." -ForegroundColor DarkYellow
            exit $cargoExit
        }
    }

    $indexLock = Join-Path $repoRoot ".git\index.lock"
    if (Test-Path $indexLock) {
        Write-Host "[Sync-Build] Skipped: .git/index.lock is active." -ForegroundColor DarkYellow
        exit $cargoExit
    }

    $dirty = & git -C $repoRoot status --porcelain 2>$null
    if ($dirty) {
        $candidates = & git -C $repoRoot -c core.quotepath=false ls-files --others --modified --exclude-standard 2>$null
        $oversized = @()
        foreach ($rel in $candidates) {
            if ([string]::IsNullOrWhiteSpace($rel)) { continue }
            $full = Join-Path $repoRoot $rel
            if (Test-Path -LiteralPath $full -PathType Leaf) {
                $len = (Get-Item -LiteralPath $full).Length
                if ($len -gt $maxFileBytes) {
                    $mb = [math]::Round($len / 1MB, 1)
                    $oversized += "$rel ($mb MB)"
                }
            }
        }

        if ($oversized.Count -gt 0) {
            Write-Host "[Sync-Build] Blocked commit: file(s) > 10 MB detected -> $($oversized -join ', ')" -ForegroundColor Red
            exit $cargoExit
        }

        & git -C $repoRoot add -A 2>$null
        & git -C $repoRoot diff --cached --quiet 2>$null
        if ($LASTEXITCODE -ne 0) {
            $tag = if ($cargoExit -eq 0) { "[BUILD OK]" } else { "[BUILD FAIL]" }
            $ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
            $cmdLine = ($args -join " ")
            $subject = "$tag cargo $cmdLine ($ts)"
            $shortStat = (& git -C $repoRoot status --short 2>$null) -join "`n"

            if ([string]::IsNullOrWhiteSpace($shortStat)) {
                & git -C $repoRoot commit -m $subject --quiet 2>$null
            } else {
                & git -C $repoRoot commit -m $subject -m $shortStat --quiet 2>$null
            }

            if ($LASTEXITCODE -eq 0) {
                Write-Host "[Sync-Build] Committed on '$branch': $subject" -ForegroundColor DarkCyan
            }
        }
    }

    $needsPush = $false
    & git -C $repoRoot rev-parse --verify "origin/$branch" 2>$null | Out-Null
    if ($LASTEXITCODE -ne 0) {
        $needsPush = $true
    } else {
        $ahead = (& git -C $repoRoot rev-list --count "origin/$branch..HEAD" 2>$null)
        if ($ahead -match '^\d+$' -and [int]$ahead -gt 0) {
            $needsPush = $true
        }
    }

    if ($needsPush) {
        Start-Process -FilePath "powershell.exe" -ArgumentList @(
            "-NoProfile",
            "-NonInteractive",
            "-ExecutionPolicy", "Bypass",
            "-File", "`"$PSCommandPath`"",
            "--internal-push", $branch
        ) -WindowStyle Hidden
        Write-Host "[Sync-Build] Background push triggered -> origin/$branch" -ForegroundColor DarkGray
    }
} catch {
    $ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
    Add-Content -Path $logFile -Value "[$ts] sync exception: $($_.Exception.Message)" -Encoding UTF8 -ErrorAction SilentlyContinue
}

exit $cargoExit