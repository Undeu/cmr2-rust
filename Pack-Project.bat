@echo off
setlocal
chcp 65001 >nul
set "PACK_SELF=%~f0"
set "PACK_ARG=%~1"
set "PACK_DIR=%~dp0"
powershell -NoProfile -STA -ExecutionPolicy Bypass -Command "$c = ([IO.File]::ReadAllText($env:PACK_SELF, [Text.Encoding]::UTF8) -split '(?m)^#===POWERSHELL===\r?$', 2)[1]; & ([ScriptBlock]::Create($c))"
if errorlevel 1 (
    echo.
    pause
)
exit /b %errorlevel%

#===POWERSHELL===
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Add-Type -AssemblyName System.Windows.Forms

# ==============================================================================
# CONFIGURATION (modifiable facilement)
# ==============================================================================
$EnableSkeleton       = $true    # Passe 1 : extrait les signatures/structs/fonctions (vue rayons X)
$MaxSymbolsPerFile    = 28       # Nombre max de symboles extraits par fichier en Passe 1
$MaxManifestKB        = 10       # Taille max d'un manifeste (Cargo.toml, package.json...) inclus en Passe 1
$MaxDocFullKB         = 6        # Au-dela, seuls les titres + debut des docs .md racine sont inclus en Passe 1
$MaxFileSizeFullKB    = 250      # Taille max par fichier pour le mode Full (touche F)
$MaxFileSizeDeepKB    = 1024     # Taille max par fichier en Passe 2 (si explicitement demande par l'IA)
$IncludeLineNumbers   = $true    # Numerote les lignes en Passe 2 (pratique pour cibler les bugs)
$OpenExplorerAfter    = $true    # Ouvre l'Explorateur sur le fichier genere
$OutputFolder         = [Environment]::GetFolderPath('Desktop')

# Dossiers techniques / build / caches toujours ignores (multi-langages)
$ExcludedDirNames = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    '.git', '.svn', '.hg', '.vs', '.vscode', '.idea', '.fleet', '.zed',
    'target', 'node_modules', 'bower_components', 'jspm_packages',
    'dist', 'build', 'out', 'bin', 'obj', 'cmake-build-debug', 'cmake-build-release',
    '__pycache__', '.venv', 'venv', 'env', '.tox', '.pytest_cache', '.mypy_cache', '.ruff_cache',
    '.next', '.nuxt', '.svelte-kit', '.astro', '.turbo', '.parcel-cache', '.cache',
    'coverage', '.nyc_output', 'htmlcov', 'vendor', 'Pods', 'DerivedData',
    '.gradle', '.mvn', 'Library', 'Temp', 'Logs', 'UserSettings', '.godot', '.import'
) | ForEach-Object { [void]$ExcludedDirNames.Add($_) }

# Fichiers lock / bruit toujours ignores en scan auto
$ExcludedFileNames = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    'Cargo.lock', 'package-lock.json', 'yarn.lock', 'pnpm-lock.yaml', 'bun.lockb', 'bun.lock',
    'poetry.lock', 'Pipfile.lock', 'uv.lock', 'composer.lock', 'Gemfile.lock', 'go.sum',
    'flake.lock', 'packages.lock.json', 'paket.lock', 'Podfile.lock', 'pubspec.lock',
    '.DS_Store', 'Thumbs.db', 'desktop.ini'
) | ForEach-Object { [void]$ExcludedFileNames.Add($_) }

# Extensions binaires / assets connues (en plus de la detection binaire par octets)
$BinaryExtensions = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    '.png', '.jpg', '.jpeg', '.gif', '.webp', '.bmp', '.ico', '.tif', '.tiff', '.psd',
    '.tga', '.dds', '.ktx', '.ktx2', '.hdr', '.exr', '.avif', '.heic', '.raw', '.cur',
    '.mp3', '.wav', '.ogg', '.flac', '.aac', '.m4a', '.wma', '.opus', '.mid', '.midi',
    '.mp4', '.mkv', '.avi', '.mov', '.webm', '.wmv', '.flv', '.m4v',
    '.fbx', '.glb', '.blend', '.blend1', '.dae', '.3ds', '.max', '.stl', '.ply', '.uasset',
    '.pak', '.wad', '.vpk', '.bsa', '.ba2', '.big', '.bfl', '.car', '.trk', '.c3d',
    '.ttf', '.otf', '.woff', '.woff2', '.eot',
    '.zip', '.7z', '.rar', '.tar', '.gz', '.bz2', '.xz', '.zst', '.cab', '.iso', '.img',
    '.exe', '.dll', '.so', '.dylib', '.pdb', '.lib', '.a', '.o', '.obj', '.class', '.jar',
    '.war', '.ear', '.pyc', '.pyo', '.pyd', '.wasm', '.node', '.msi', '.apk', '.ipa',
    '.db', '.sqlite', '.sqlite3', '.mdb', '.accdb', '.parquet', '.feather', '.arrow',
    '.pdf', '.doc', '.docx', '.xls', '.xlsx', '.ppt', '.pptx', '.odt', '.ods', '.odp',
    '.onnx', '.pt', '.pth', '.safetensors', '.gguf', '.ckpt', '.h5', '.pb', '.tflite'
) | ForEach-Object { [void]$BinaryExtensions.Add($_) }

# Manifestes d'architecture inclus en Passe 1
$ManifestFileNames = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    'Cargo.toml', 'package.json', 'pyproject.toml', 'requirements.txt',
    'go.mod', 'CMakeLists.txt', 'Makefile', 'justfile', 'Dockerfile',
    'docker-compose.yml', 'docker-compose.yaml', 'tsconfig.json',
    'composer.json', 'pom.xml', 'build.gradle', 'build.gradle.kts',
    'project.godot', 'build.zig'
) | ForEach-Object { [void]$ManifestFileNames.Add($_) }

# Docs racine resumées/incluses en Passe 1
$RootDocNames = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    'README.md', 'AGENTS.md', 'CLAUDE.md', 'ARCHITECTURE.md', 'DESIGN.md', 'CONTRIBUTING.md'
) | ForEach-Object { [void]$RootDocNames.Add($_) }

# ==============================================================================
# UTILITAIRES SYSTEME / PRESSE-PAPIERS / GIT
# ==============================================================================
function Test-IsProjectDir([string]$Path) {
    $markers = @(
        '.git', 'Cargo.toml', 'package.json', 'pyproject.toml', 'requirements.txt',
        'go.mod', 'CMakeLists.txt', 'Makefile', 'pom.xml', 'build.gradle',
        'composer.json', 'project.godot', 'build.zig', 'src'
    )
    foreach ($m in $markers) {
        if (Test-Path -LiteralPath (Join-Path $Path $m)) { return $true }
    }
    if (@(Get-ChildItem -LiteralPath $Path -Filter '*.sln' -File -ErrorAction SilentlyContinue).Count -gt 0) { return $true }
    if (@(Get-ChildItem -LiteralPath $Path -Filter '*.csproj' -File -ErrorAction SilentlyContinue).Count -gt 0) { return $true }
    return $false
}

function Select-ProjectFolder([string]$InitialDir) {
    $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
    $dialog.Description = 'Choisis le dossier du projet a analyser'
    $dialog.ShowNewFolderButton = $false
    if ($InitialDir -and (Test-Path -LiteralPath $InitialDir)) {
        $dialog.SelectedPath = $InitialDir
    }
    $owner = New-Object System.Windows.Forms.Form
    $owner.TopMost = $true
    $result = $dialog.ShowDialog($owner)
    $owner.Dispose()
    if ($result -eq [System.Windows.Forms.DialogResult]::OK) {
        return $dialog.SelectedPath
    }
    return $null
}

function Copy-FileToClipboard([string]$FilePath) {
    try {
        $col = New-Object System.Collections.Specialized.StringCollection
        [void]$col.Add($FilePath)
        [System.Windows.Forms.Clipboard]::SetFileDropList($col)
    } catch {}
}

function Get-ClipboardTextSafe {
    try {
        if ([System.Windows.Forms.Clipboard]::ContainsText()) {
            return [System.Windows.Forms.Clipboard]::GetText()
        }
    } catch {}
    return ''
}

function Invoke-GitCapture([string]$WorkDir, [string[]]$GitArgs) {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = 'git'
    $psi.WorkingDirectory = $WorkDir
    $psi.Arguments = ($GitArgs -join ' ')
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.UseShellExecute = $false
    $psi.CreateNoWindow = $true
    $psi.StandardOutputEncoding = [System.Text.Encoding]::UTF8
    $psi.StandardErrorEncoding = [System.Text.Encoding]::UTF8
    $proc = [System.Diagnostics.Process]::Start($psi)
    $stdout = $proc.StandardOutput.ReadToEnd()
    $proc.WaitForExit()
    return @{ ExitCode = $proc.ExitCode; Output = $stdout }
}

function Test-IsBinaryFile([string]$FilePath) {
    $fs = $null
    try {
        $fs = [System.IO.File]::Open($FilePath, [System.IO.FileMode]::Open, [System.IO.FileAccess]::Read, [System.IO.FileShare]::ReadWrite)
        $len = [int][Math]::Min(8192L, $fs.Length)
        if ($len -eq 0) { return $false }
        $buf = New-Object byte[] $len
        $read = $fs.Read($buf, 0, $len)
        if ($read -eq 0) { return $false }

        if ($read -ge 2) {
            if (($buf[0] -eq 0xFF -and $buf[1] -eq 0xFE) -or ($buf[0] -eq 0xFE -and $buf[1] -eq 0xFF)) {
                return $false
            }
        }

        $controlCount = 0
        for ($i = 0; $i -lt $read; $i++) {
            $b = $buf[$i]
            if ($b -eq 0) { return $true }
            if ($b -lt 32 -and $b -ne 9 -and $b -ne 10 -and $b -ne 13 -and $b -ne 12 -and $b -ne 27) {
                $controlCount++
            }
        }
        return (($controlCount / [double]$read) -gt 0.10)
    } catch {
        return $true
    } finally {
        if ($null -ne $fs) { $fs.Dispose() }
    }
}

function Get-FilesWalk([string]$RootDir) {
    $results = [System.Collections.Generic.List[string]]::new()
    $stack = [System.Collections.Generic.Stack[string]]::new()
    $stack.Push($RootDir)

    while ($stack.Count -gt 0) {
        $current = $stack.Pop()
        try {
            foreach ($dir in [System.IO.Directory]::GetDirectories($current)) {
                $name = [System.IO.Path]::GetFileName($dir)
                if (-not $ExcludedDirNames.Contains($name)) {
                    $stack.Push($dir)
                }
            }
            foreach ($file in [System.IO.Directory]::GetFiles($current)) {
                $rel = $file.Substring($RootDir.Length).TrimStart('\', '/')
                $results.Add($rel)
            }
        } catch {}
    }
    return $results
}

function Test-HasExcludedDirSegment([string]$RelPath) {
    $parts = $RelPath -split '[\\/]'
    if ($parts.Length -le 1) { return $false }
    for ($i = 0; $i -lt ($parts.Length - 1); $i++) {
        if ($ExcludedDirNames.Contains($parts[$i])) { return $true }
    }
    return $false
}

function Test-IsNoiseFileName([string]$FileName) {
    if ($ExcludedFileNames.Contains($FileName)) { return $true }
    if ($FileName -like '*.min.js' -or $FileName -like '*.min.css' -or $FileName -like '*.map') { return $true }
    if ($FileName -like '*_MAP.txt' -or $FileName -like '*_DEEP*.txt' -or $FileName -like '*_FULL.txt' -or $FileName -like '*_context.txt') { return $true }
    return $false
}

function Format-CompactLine([string]$Text, [int]$MaxLen = 110) {
    $clean = ($Text.Trim() -replace '\s+', ' ')
    if ($clean.Length -gt $MaxLen) {
        return ($clean.Substring(0, $MaxLen - 3) + '...')
    }
    return $clean
}

# ==============================================================================
# EXTRACTION DE SQUELETTE (SIGNATURES + NUMEROS DE LIGNES)
# ==============================================================================
function Get-FileSkeleton([string]$FilePath, [string]$Ext, [int]$MaxSymbols) {
    $extLow = $Ext.ToLower()
    $lines = $null
    try {
        $lines = [System.IO.File]::ReadAllLines($FilePath, [System.Text.Encoding]::UTF8)
    } catch {
        return @{ LineCount = 0; Symbols = @(); ExtraCount = 0 }
    }

    $lineCount = $lines.Length
    if (-not $EnableSkeleton -or $lineCount -eq 0) {
        return @{ LineCount = $lineCount; Symbols = @(); ExtraCount = 0 }
    }

    $symbols = [System.Collections.Generic.List[string]]::new()
    $extra = 0
    $docLinesKept = 0

    for ($i = 0; $i -lt $lineCount; $i++) {
        $raw = $lines[$i]
        $trimmed = $raw.Trim()
        if ($trimmed.Length -eq 0) { continue }

        $matched = $false

        switch -Exact ($extLow) {
            '.rs' {
                if ($trimmed.StartsWith('//!') -and $docLinesKept -lt 2) {
                    $matched = $true
                    $docLinesKept++
                } elseif ($raw -match '^\s*((pub(\([^)]+\))?\s+)?(async\s+|unsafe\s+|const\s+)?(fn|struct|enum|trait|type|mod|impl)\b|macro_rules!\s+\w+)') {
                    if ($trimmed -notmatch '^use\s') { $matched = $true }
                }
            }
            { $_ -in @('.wgsl', '.glsl', '.hlsl', '.vert', '.frag', '.comp', '.shader') } {
                if ($raw -match '^\s*(@vertex|@fragment|@compute|struct\s+\w+|fn\s+\w+|cbuffer\s+\w+|void\s+\w+\s*\(|layout\s*\()') {
                    $matched = $true
                }
            }
            { $_ -in @('.ts', '.tsx', '.js', '.jsx', '.mjs', '.cjs', '.vue', '.svelte') } {
                if ($raw -match '^\s*(export\s+(default\s+)?)?(async\s+)?(class|interface|type|enum|function)\s+\w+' -or
                    $raw -match '^\s*export\s+(const|let|var)\s+\w+\s*=\s*(async\s*)?(\(|function\b)') {
                    $matched = $true
                }
            }
            '.py' {
                if ($raw -match '^(\s{0,4})(async\s+def|def|class)\s+\w+') {
                    $matched = $true
                }
            }
            { $_ -in @('.c', '.h', '.cpp', '.hpp', '.cc', '.hh', '.cxx') } {
                if ($raw -match '^\s*(class|struct|enum|namespace|template\s*<)\b' -or
                    $raw -match '^[A-Za-z_][\w:*&<>\s]+\s+[A-Za-z_]\w*(::[A-Za-z_~]\w*)?\s*\([^;]*\)\s*(const)?\s*\{?$') {
                    if ($trimmed -notmatch '^(if|for|while|switch|return|else)\b') { $matched = $true }
                }
            }
            { $_ -in @('.cs', '.java', '.kt', '.swift') } {
                if ($raw -match '^\s*(namespace|package)\s+' -or
                    $raw -match '^\s*(public|private|protected|internal|open|final|abstract|sealed|static|override|virtual|async|export|data|\s)*(class|struct|interface|enum|record|protocol|func|fun)\s+\w+') {
                    $matched = $true
                }
            }
            '.go' {
                if ($raw -match '^(package\s+\w+|type\s+\w+\s+(struct|interface)|func\s+)') {
                    $matched = $true
                }
            }
            '.zig' {
                if ($raw -match '^\s*(pub\s+)?fn\s+\w+' -or $raw -match '^\s*(pub\s+)?const\s+\w+\s*=\s*(struct|enum|union)\b') {
                    $matched = $true
                }
            }
            { $_ -in @('.ps1', '.psm1') } {
                if ($raw -match '^\s*(function|filter|class|enum)\s+[\w-]+') {
                    $matched = $true
                }
            }
            { $_ -in @('.sh', '.bash', '.zsh') } {
                if ($raw -match '^\s*(function\s+\w+|\w+\s*\(\)\s*\{)') {
                    $matched = $true
                }
            }
            { $_ -in @('.lua', '.gd') } {
                if ($raw -match '^\s*(local\s+)?function\s+[\w.:]+' -or $raw -match '^\s*(class_name|extends|signal|func|static\s+func)\s+\w+') {
                    $matched = $true
                }
            }
            '.md' {
                if ($raw -match '^#{1,2}\s+\S') {
                    $matched = $true
                }
            }
        }

        if ($matched) {
            if ($symbols.Count -lt $MaxSymbols) {
                $lineNum = $i + 1
                $symbols.Add("L${lineNum}: $(Format-CompactLine $trimmed 105)")
            } else {
                $extra++
            }
        }
    }

    return @{
        LineCount  = $lineCount
        Symbols    = $symbols.ToArray()
        ExtraCount = $extra
    }
}

function Get-DetectedStack([System.Collections.Generic.List[object]]$Files) {
    $langMap = @{
        '.rs' = 'Rust'; '.wgsl' = 'WGSL'; '.glsl' = 'GLSL'; '.hlsl' = 'HLSL'
        '.ts' = 'TypeScript'; '.tsx' = 'TSX'; '.js' = 'JavaScript'; '.jsx' = 'JSX'
        '.py' = 'Python'; '.cs' = 'C#'; '.cpp' = 'C++'; '.cc' = 'C++'; '.c' = 'C'; '.h' = 'C/C++ Headers'; '.hpp' = 'C++ Headers'
        '.go' = 'Go'; '.java' = 'Java'; '.kt' = 'Kotlin'; '.swift' = 'Swift'; '.zig' = 'Zig'
        '.html' = 'HTML'; '.css' = 'CSS'; '.scss' = 'SCSS'; '.vue' = 'Vue'; '.svelte' = 'Svelte'
        '.ps1' = 'PowerShell'; '.sh' = 'Shell'; '.lua' = 'Lua'; '.gd' = 'GDScript'; '.sql' = 'SQL'
    }
    $langTotals = @{}
    foreach ($f in $Files) {
        $ext = $f.Ext.ToLower()
        if ($langMap.ContainsKey($ext)) {
            $lang = $langMap[$ext]
            if ($langTotals.ContainsKey($lang)) { $langTotals[$lang]++ } else { $langTotals[$lang] = 1 }
        }
    }
    $top = $langTotals.GetEnumerator() | Sort-Object Value -Descending | Select-Object -First 6
    if (-not $top) { return 'Generique' }
    return (($top | ForEach-Object { "$($_.Key) ($($_.Value))" }) -join ', ')
}

# ==============================================================================
# SCAN COMPLET DU PROJET
# ==============================================================================
function Scan-Project([string]$TargetDir, [string]$SelfPath) {
    $useGit = $false
    $gitBranch = ''
    $gitCommits = @()
    $gitStatusLines = @()
    $allRelPaths = $null

    $gitCmd = Get-Command git -ErrorAction SilentlyContinue
    if ($null -ne $gitCmd) {
        $check = Invoke-GitCapture $TargetDir @('rev-parse', '--is-inside-work-tree')
        if ($check.ExitCode -eq 0 -and $check.Output.Trim() -eq 'true') {
            $useGit = $true
            $gitBranch = (Invoke-GitCapture $TargetDir @('rev-parse', '--abbrev-ref', 'HEAD')).Output.Trim()
            $logOut = (Invoke-GitCapture $TargetDir @('log', '-n', '8', '--date=short', '--format=%h | %ad | %s')).Output
            $gitCommits = @($logOut -split "`r?`n" | Where-Object { -not [string]::IsNullOrWhiteSpace($_) })
            $stOut = (Invoke-GitCapture $TargetDir @('-c', 'core.quotepath=false', 'status', '-s')).Output
            $gitStatusLines = @($stOut -split "`r?`n" | Where-Object { -not [string]::IsNullOrWhiteSpace($_) })

            $ls = Invoke-GitCapture $TargetDir @('-c', 'core.quotepath=false', 'ls-files', '--cached', '--others', '--exclude-standard')
            if ($ls.ExitCode -eq 0) {
                $allRelPaths = [System.Collections.Generic.List[string]]::new()
                foreach ($line in ($ls.Output -split "`r?`n")) {
                    if (-not [string]::IsNullOrWhiteSpace($line)) {
                        $allRelPaths.Add(($line.Trim() -replace '/', '\'))
                    }
                }
            }
        }
    }

    if ($null -eq $allRelPaths) {
        $useGit = $false
        $allRelPaths = Get-FilesWalk $TargetDir
    }

    $textFiles = [System.Collections.Generic.List[object]]::new()
    $noiseFiles = [System.Collections.Generic.List[string]]::new()
    $binaryByTopDir = @{}
    $binaryTotalCount = 0
    $totalLines = 0
    $totalBytes = 0L

    foreach ($rel in $allRelPaths) {
        $full = Join-Path $TargetDir $rel
        if ([string]::Equals($full, $SelfPath, [System.StringComparison]::OrdinalIgnoreCase)) { continue }
        if (-not (Test-Path -LiteralPath $full -PathType Leaf)) { continue }
        if (Test-HasExcludedDirSegment $rel) { continue }

        $fi = Get-Item -LiteralPath $full -ErrorAction SilentlyContinue
        if ($null -eq $fi) { continue }

        $fileName = $fi.Name
        $ext = $fi.Extension
        $topDir = if ($rel.Contains('\')) { ($rel -split '\\')[0] } else { '(racine)' }

        if (Test-IsNoiseFileName $fileName) {
            $noiseFiles.Add(($rel -replace '\\', '/'))
            continue
        }

        if ($BinaryExtensions.Contains($ext) -or (Test-IsBinaryFile $full)) {
            $binaryTotalCount++
            if ($binaryByTopDir.ContainsKey($topDir)) { $binaryByTopDir[$topDir]++ } else { $binaryByTopDir[$topDir] = 1 }
            continue
        }

        $relSlash = $rel -replace '\\', '/'
        $skel = $null
        if ($fi.Length -le ($MaxFileSizeDeepKB * 1024L)) {
            $skel = Get-FileSkeleton $full $ext $MaxSymbolsPerFile
        } else {
            $skel = @{ LineCount = -1; Symbols = @(); ExtraCount = 0 }
        }

        if ($skel.LineCount -gt 0) { $totalLines += $skel.LineCount }
        $totalBytes += $fi.Length

        $textFiles.Add([PSCustomObject]@{
            Rel        = $relSlash
            RelWin     = $rel
            Full       = $full
            Name       = $fileName
            Ext        = $ext
            Size       = $fi.Length
            SizeKB     = [math]::Round($fi.Length / 1KB, 1)
            LineCount  = $skel.LineCount
            Symbols    = $skel.Symbols
            ExtraCount = $skel.ExtraCount
        })
    }

    return [PSCustomObject]@{
        TargetDir        = $TargetDir
        UseGit           = $useGit
        GitBranch        = $gitBranch
        GitCommits       = $gitCommits
        GitStatusLines   = $gitStatusLines
        TextFiles        = $textFiles
        NoiseFiles       = $noiseFiles
        BinaryByTopDir   = $binaryByTopDir
        BinaryTotalCount = $binaryTotalCount
        TotalLines       = $totalLines
        TotalBytes       = $totalBytes
        StackSummary     = (Get-DetectedStack $textFiles)
    }
}

# ==============================================================================
# PASSE 1 : GENERATION DE LA CARTE D'ENSEMBLE (_MAP.txt)
# ==============================================================================
function Write-Pass1Map([object]$Scan, [string]$ProjectName, [string]$OutFile) {
    $sb = [System.Text.StringBuilder]::new(262144)

    $estFullTokens = [math]::Round($Scan.TotalBytes / 4)
    [void]$sb.AppendLine('================================================================================')
    [void]$sb.AppendLine("PASSE 1 : CARTE D'ENSEMBLE (VUE RAYONS X)")
    [void]$sb.AppendLine("PROJET      : $ProjectName")
    [void]$sb.AppendLine("GENERE LE   : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
    [void]$sb.AppendLine("STACK       : $($Scan.StackSummary)")
    [void]$sb.AppendLine("VOLUME CODE : $($Scan.TextFiles.Count) fichiers texte | $($Scan.TotalLines) lignes | ~$([math]::Round($Scan.TotalBytes / 1KB, 1)) Ko (~$estFullTokens tokens si tout etait dumpe)")
    [void]$sb.AppendLine("IGNORES     : $($Scan.BinaryTotalCount) binaires/assets | $($Scan.NoiseFiles.Count) lockfiles/minifies")
    if ($Scan.UseGit) {
        [void]$sb.AppendLine("GIT         : branche $($Scan.GitBranch) | $($Scan.GitStatusLines.Count) fichier(s) modifies/non suivis")
    }
    [void]$sb.AppendLine('================================================================================')

    # Historique Git recent
    if ($Scan.UseGit -and $Scan.GitCommits.Count -gt 0) {
        [void]$sb.AppendLine("`n=== DERNIERS COMMITS GIT ===")
        foreach ($c in $Scan.GitCommits) {
            [void]$sb.AppendLine("  $c")
        }
        if ($Scan.GitStatusLines.Count -gt 0) {
            [void]$sb.AppendLine("`n=== ETAT GIT LOCAL (modifications en cours) ===")
            $limit = [Math]::Min(25, $Scan.GitStatusLines.Count)
            for ($i = 0; $i -lt $limit; $i++) {
                [void]$sb.AppendLine("  $($Scan.GitStatusLines[$i])")
            }
            if ($Scan.GitStatusLines.Count -gt 25) {
                [void]$sb.AppendLine("  ... (+$($Scan.GitStatusLines.Count - 25) autres)")
            }
        }
    }

    # Manifestes & Docs racine
    $manifests = @($Scan.TextFiles | Where-Object {
        $ManifestFileNames.Contains($_.Name) -or $_.Ext -in @('.sln', '.csproj')
    } | Sort-Object Rel)

    if ($manifests.Count -gt 0) {
        [void]$sb.AppendLine("`n=== MANIFESTES D'ARCHITECTURE ===")
        foreach ($m in $manifests) {
            [void]$sb.AppendLine("`n--- MANIFEST: $($m.Rel) ($($m.SizeKB) Ko) ---")
            try {
                $txt = [System.IO.File]::ReadAllText($m.Full, [System.Text.Encoding]::UTF8)
                $maxChars = $MaxManifestKB * 1024
                if ($txt.Length -gt $maxChars) {
                    [void]$sb.AppendLine($txt.Substring(0, $maxChars))
                    [void]$sb.AppendLine("... [TRONQUE a $MaxManifestKB Ko - demander $($m.Rel) en Passe 2 si besoin]")
                } else {
                    [void]$sb.AppendLine($txt)
                }
            } catch {}
        }
    }

    $rootDocs = @($Scan.TextFiles | Where-Object {
        (-not $_.Rel.Contains('/')) -and $RootDocNames.Contains($_.Name)
    } | Sort-Object Rel)

    if ($rootDocs.Count -gt 0) {
        [void]$sb.AppendLine("`n=== DOCUMENTATION RACINE ===")
        foreach ($d in $rootDocs) {
            if ($d.Size -le ($MaxDocFullKB * 1024L)) {
                [void]$sb.AppendLine("`n--- DOC (complet): $($d.Rel) ($($d.SizeKB) Ko) ---")
                try {
                    [void]$sb.AppendLine([System.IO.File]::ReadAllText($d.Full, [System.Text.Encoding]::UTF8))
                } catch {}
            } else {
                [void]$sb.AppendLine("`n--- DOC (apercu - demander $($d.Rel) en Passe 2 pour l'integralite): $($d.Rel) ($($d.LineCount) lignes | $($d.SizeKB) Ko) ---")
                try {
                    $allLines = [System.IO.File]::ReadAllLines($d.Full, [System.Text.Encoding]::UTF8)
                    $previewCount = [Math]::Min(30, $allLines.Length)
                    for ($i = 0; $i -lt $previewCount; $i++) {
                        [void]$sb.AppendLine($allLines[$i])
                    }
                    $headings = @()
                    for ($i = $previewCount; $i -lt $allLines.Length; $i++) {
                        if ($allLines[$i] -match '^#{1,3}\s+\S') {
                            $headings += "L$($i + 1): $($allLines[$i].Trim())"
                        }
                    }
                    if ($headings.Count -gt 0) {
                        [void]$sb.AppendLine("`n[Sommaire de la suite de $($d.Rel) :]")
                        foreach ($h in $headings) { [void]$sb.AppendLine("  $h") }
                    }
                } catch {}
            }
        }
    }

    # Carte complete des fichiers + squelettes
    [void]$sb.AppendLine("`n=== CARTE COMPLETE DES FICHIERS & SQUELETTE ===")
    foreach ($f in ($Scan.TextFiles | Sort-Object Rel)) {
        $lineLabel = if ($f.LineCount -ge 0) { "$($f.LineCount) lignes" } else { "volumineux" }
        [void]$sb.AppendLine("`n$($f.Rel)  [$lineLabel | $($f.SizeKB) Ko]")
        if ($f.Symbols.Count -gt 0) {
            foreach ($sym in $f.Symbols) {
                [void]$sb.AppendLine("    $sym")
            }
            if ($f.ExtraCount -gt 0) {
                [void]$sb.AppendLine("    ... (+$($f.ExtraCount) autres symboles)")
            }
        }
    }

    # Resume des binaires/assets et noise
    if ($Scan.BinaryTotalCount -gt 0) {
        [void]$sb.AppendLine("`n=== RESUME BINAIRES / ASSETS IGNORES (par dossier) ===")
        foreach ($entry in ($Scan.BinaryByTopDir.GetEnumerator() | Sort-Object Value -Descending)) {
            [void]$sb.AppendLine("  $($entry.Key)/ : $($entry.Value) fichier(s)")
        }
    }

    if ($Scan.NoiseFiles.Count -gt 0) {
        [void]$sb.AppendLine("`n=== LOCKFILES / MINIFIES IGNORES ===")
        foreach ($n in ($Scan.NoiseFiles | Sort-Object)) {
            [void]$sb.AppendLine("  $n")
        }
    }

    # Contrat de reponse pour la Passe 2
    [void]$sb.AppendLine(@'

================================================================================
INSTRUCTIONS POUR L'IA (PROTOCOLE PASSE 2 AUTOMATIQUE)
================================================================================
Ce fichier est la PASSE 1 (vue d'ensemble). Tu ne vois pas encore le corps du code.
1. Analyse l'architecture globale et identifie les fichiers pertinents pour l'objectif de l'utilisateur.
2. Termine ta reponse par UN SEUL bloc de code contenant exactement les balises ci-dessous,
   avec un chemin par ligne (chemins relatifs exacts tels qu'affiches dans la carte) :

```text
===PACK_REQUEST===
# Exemples de syntaxes supportees (supprimer ces commentaires dans ta vraie requete) :
src/main.rs
src/gros_fichier.rs:120-340
crates/mon-crate/src/
src/shaders/*.wgsl
===END_PACK_REQUEST===
```

Regles pour optimiser la Passe 2 :
- Ne demande que ce qui est reellement utile a l'analyse demandee.
- Pour un fichier tres long (>500 lignes), utilise la syntaxe `chemin:ligneDebut-ligneFin`
  en t'appuyant sur les numeros `Lxxx:` du squelette ci-dessus.
- L'utilisateur n'aura qu'a copier ce bloc et appuyer sur Entree pour generer le contexte cible.
================================================================================
'@)

    [System.IO.File]::WriteAllText($OutFile, $sb.ToString(), [System.Text.UTF8Encoding]::new($false))
}

# ==============================================================================
# PASSE 2 : PARSING PRESSE-PAPIERS & GENERATION DU CONTEXTE CIBLE (_DEEP)
# ==============================================================================
function Convert-GlobToRegex([string]$Pattern) {
    $p = ($Pattern -replace '\\', '/').TrimStart('/')
    if ($p.StartsWith('./')) { $p = $p.Substring(2) }
    $sb = [System.Text.StringBuilder]::new('^')
    $i = 0
    while ($i -lt $p.Length) {
        $ch = $p[$i]
        if ($ch -eq '*') {
            if (($i + 1) -lt $p.Length -and $p[$i + 1] -eq '*') {
                if (($i + 2) -lt $p.Length -and $p[$i + 2] -eq '/') {
                    [void]$sb.Append('(?:.*/)?')
                    $i += 3
                    continue
                } else {
                    [void]$sb.Append('.*')
                    $i += 2
                    continue
                }
            } else {
                [void]$sb.Append('[^/]*')
                $i++
                continue
            }
        } elseif ($ch -eq '?') {
            [void]$sb.Append('[^/]')
            $i++
            continue
        } else {
            [void]$sb.Append([regex]::Escape($ch.ToString()))
            $i++
            continue
        }
    }
    [void]$sb.Append('$')
    return $sb.ToString()
}

function Parse-PackRequest([string]$ClipboardText) {
    if ([string]::IsNullOrWhiteSpace($ClipboardText)) { return @() }

    $rawLines = [System.Collections.Generic.List[string]]::new()

    # 1. Extraction prioritaire entre ===PACK_REQUEST=== et ===END_PACK_REQUEST===
    $blockMatches = [regex]::Matches($ClipboardText, '(?s)===PACK_REQUEST===(.*?)===END_PACK_REQUEST===')
    if ($blockMatches.Count -gt 0) {
        foreach ($m in $blockMatches) {
            foreach ($l in ($m.Groups[1].Value -split "`r?`n")) {
                $rawLines.Add($l)
            }
        }
    } else {
        # 2. Mode tolerant si l'IA a omis les balises
        foreach ($l in ($ClipboardText -split "`r?`n")) {
            $rawLines.Add($l)
        }
    }

    $entries = [System.Collections.Generic.List[object]]::new()
    foreach ($line in $rawLines) {
        $s = $line.Trim()
        if ($s.Length -eq 0) { continue }
        if ($s.StartsWith('#') -or $s.StartsWith('//') -or $s.StartsWith('```') -or $s.StartsWith('===')) { continue }

        # Retire puces Markdown (- , * , 1. ) et backticks/guillemets
        $s = $s -replace '^(\s*[-*+]\s+|\s*\d+\.\s+)', ''
        # Retire commentaire inline " # ..." ou stats copiees depuis _MAP.txt
        $s = $s -replace '\s+\[(\d+\s+lignes|volumineux)\s*\|[^\]]+\]\s*$', ''
        $s = $s -replace '\s+#.*$', ''
        $s = $s.Trim(' ', '`', '"', "'")
        if ($s.Length -eq 0) { continue }

        # Detecte plage de lignes : chemin:120-340, chemin:L120-L340, chemin:120-, chemin:120
        $pathPart = $s
        $startLine = $null
        $endLine = $null

        if ($s -match '^(?<p>.+?):L?(?<s1>\d+)(?:\s*-\s*L?(?<s2>\d*))?$') {
            $pathPart = $Matches['p'].Trim(' ', '`', '"', "'")
            $startLine = [int]$Matches['s1']
            if ($Matches.ContainsKey('s2') -and -not [string]::IsNullOrEmpty($Matches['s2'])) {
                $endLine = [int]$Matches['s2']
            } elseif ($s -match '-\s*$') {
                $endLine = [int]::MaxValue
            } else {
                $endLine = $startLine
            }
        }

        $pathPart = ($pathPart -replace '\\', '/').Trim()
        if ($pathPart.StartsWith('./')) { $pathPart = $pathPart.Substring(2) }
        if ($pathPart.Length -eq 0) { continue }

        $entries.Add([PSCustomObject]@{
            Raw       = $s
            Path      = $pathPart
            StartLine = $startLine
            EndLine   = $endLine
        })
    }

    return $entries.ToArray()
}

function Resolve-SafeProjectFile([string]$TargetDir, [string]$RelPath) {
    $normTarget = $TargetDir.TrimEnd('\') + '\'
    $candidate = Join-Path $TargetDir ($RelPath -replace '/', '\')
    if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) { return $null }
    $resolved = (Resolve-Path -LiteralPath $candidate).Path
    if (-not $resolved.StartsWith($normTarget, [System.StringComparison]::OrdinalIgnoreCase)) { return $null }
    return $resolved
}

function Write-Pass2Deep([object]$Scan, [string]$ProjectName, [object[]]$Requests, [string]$OutFile, [bool]$ShowLineNumbers) {
    # Index rapide des fichiers connus (insensible a la casse)
    $byRel = @{}
    foreach ($f in $Scan.TextFiles) {
        $byRel[$f.Rel.ToLower()] = $f
    }

    # Liste des items a inclure : { Rel, Full, StartLine, EndLine }
    $selectedItems = [System.Collections.Generic.List[object]]::new()
    $fullFilesIncluded = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
    $sliceDedup = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
    $notFound = [System.Collections.Generic.List[string]]::new()
    $skippedBinOrHuge = [System.Collections.Generic.List[string]]::new()

    $maxDeepBytes = $MaxFileSizeDeepKB * 1024L

    foreach ($req in $Requests) {
        $p = $req.Path
        $pTrim = $p.TrimEnd('/')
        $matchedAny = $false

        # Cas 1 : Plage de lignes sur un fichier precis
        if ($null -ne $req.StartLine) {
            $full = $null
            $relFound = $pTrim
            if ($byRel.ContainsKey($pTrim.ToLower())) {
                $fObj = $byRel[$pTrim.ToLower()]
                $full = $fObj.Full
                $relFound = $fObj.Rel
            } else {
                $full = Resolve-SafeProjectFile $Scan.TargetDir $pTrim
            }

            if ($null -ne $full) {
                $matchedAny = $true
                if (Test-IsBinaryFile $full) {
                    $skippedBinOrHuge.Add("$relFound (binaire)")
                } else {
                    $key = "$relFound|$($req.StartLine)|$($req.EndLine)"
                    if (-not $fullFilesIncluded.Contains($relFound) -and $sliceDedup.Add($key)) {
                        $selectedItems.Add([PSCustomObject]@{
                            Rel       = $relFound
                            Full      = $full
                            StartLine = $req.StartLine
                            EndLine   = $req.EndLine
                        })
                    }
                }
            }
        }
        # Cas 2 : Glob (* ou ?)
        elseif ($p.Contains('*') -or $p.Contains('?')) {
            $rx = Convert-GlobToRegex $p
            $hits = @($Scan.TextFiles | Where-Object { $_.Rel -imatch $rx } | Sort-Object Rel)

            # Fallback ergonomique : si "dossier/*" ne trouve rien en direct, on prend recursivement
            if ($hits.Count -eq 0 -and $p.EndsWith('/*')) {
                $prefix = $p.Substring(0, $p.Length - 1)
                $hits = @($Scan.TextFiles | Where-Object { $_.Rel.StartsWith($prefix, [System.StringComparison]::OrdinalIgnoreCase) } | Sort-Object Rel)
            }

            foreach ($h in $hits) {
                $matchedAny = $true
                if ($fullFilesIncluded.Add($h.Rel)) {
                    $selectedItems.Add([PSCustomObject]@{ Rel = $h.Rel; Full = $h.Full; StartLine = $null; EndLine = $null })
                }
            }
        }
        # Cas 3 : Fichier exact ou Dossier
        else {
            # 3a. Fichier exact dans l'index
            if ($byRel.ContainsKey($pTrim.ToLower())) {
                $h = $byRel[$pTrim.ToLower()]
                $matchedAny = $true
                if ($h.Size -gt $maxDeepBytes) {
                    $skippedBinOrHuge.Add("$($h.Rel) ($($h.SizeKB) Ko > ${MaxFileSizeDeepKB}Ko - demander une plage de lignes)")
                } elseif ($fullFilesIncluded.Add($h.Rel)) {
                    $selectedItems.Add([PSCustomObject]@{ Rel = $h.Rel; Full = $h.Full; StartLine = $null; EndLine = $null })
                }
            } else {
                # 3b. Dossier (ex: "crates/cmr2-formats/src" ou "src/")
                $dirPrefix = $pTrim + '/'
                $dirHits = @($Scan.TextFiles | Where-Object { $_.Rel.StartsWith($dirPrefix, [System.StringComparison]::OrdinalIgnoreCase) } | Sort-Object Rel)
                if ($dirHits.Count -gt 0) {
                    $matchedAny = $true
                    foreach ($h in $dirHits) {
                        if ($h.Size -gt $maxDeepBytes) {
                            $skippedBinOrHuge.Add("$($h.Rel) ($($h.SizeKB) Ko > ${MaxFileSizeDeepKB}Ko)")
                        } elseif ($fullFilesIncluded.Add($h.Rel)) {
                            $selectedItems.Add([PSCustomObject]@{ Rel = $h.Rel; Full = $h.Full; StartLine = $null; EndLine = $null })
                        }
                    }
                } else {
                    # 3c. Fichier non indexe mais present dans le projet (ex: lockfile explicitement demande)
                    $full = Resolve-SafeProjectFile $Scan.TargetDir $pTrim
                    if ($null -ne $full) {
                        $matchedAny = $true
                        $fi = Get-Item -LiteralPath $full
                        if (Test-IsBinaryFile $full) {
                            $skippedBinOrHuge.Add("$pTrim (binaire)")
                        } elseif ($fi.Length -gt $maxDeepBytes) {
                            $skippedBinOrHuge.Add("$pTrim ($([math]::Round($fi.Length / 1KB, 1)) Ko > ${MaxFileSizeDeepKB}Ko)")
                        } elseif ($fullFilesIncluded.Add($pTrim)) {
                            $selectedItems.Add([PSCustomObject]@{ Rel = $pTrim; Full = $full; StartLine = $null; EndLine = $null })
                        }
                    }
                }
            }
        }

        if (-not $matchedAny) {
            $notFound.Add($req.Raw)
        }
    }

    if ($selectedItems.Count -eq 0) {
        return @{ Success = $false; Count = 0; NotFound = $notFound.ToArray(); Skipped = $skippedBinOrHuge.ToArray() }
    }

    # Construction du fichier _DEEP
    $sb = [System.Text.StringBuilder]::new(524288)
    [void]$sb.AppendLine('================================================================================')
    [void]$sb.AppendLine("PASSE 2 : CONTEXTE CIBLE")
    [void]$sb.AppendLine("PROJET      : $ProjectName")
    [void]$sb.AppendLine("GENERE LE   : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
    [void]$sb.AppendLine("ELEMENTS    : $($selectedItems.Count) fichier(s)/extrait(s) inclus")
    [void]$sb.AppendLine('================================================================================')

    [void]$sb.AppendLine("`n=== SOMMAIRE DES ELEMENTS INCLUS ===")
    foreach ($it in $selectedItems) {
        if ($null -ne $it.StartLine) {
            $endLabel = if ($it.EndLine -eq [int]::MaxValue) { 'FIN' } else { $it.EndLine }
            [void]$sb.AppendLine("  $($it.Rel)  [lignes $($it.StartLine)-$endLabel]")
        } else {
            $kb = [math]::Round((Get-Item -LiteralPath $it.Full).Length / 1KB, 1)
            [void]$sb.AppendLine("  $($it.Rel)  [complet | $kb Ko]")
        }
    }

    if ($notFound.Count -gt 0) {
        [void]$sb.AppendLine("`n=== CHEMINS DEMANDES INTROUVABLES ===")
        foreach ($nf in $notFound) { [void]$sb.AppendLine("  $nf") }
    }

    if ($skippedBinOrHuge.Count -gt 0) {
        [void]$sb.AppendLine("`n=== ELEMENTS IGNORES (BINAIRE OU TROP VOLUMINEUX) ===")
        foreach ($sk in $skippedBinOrHuge) { [void]$sb.AppendLine("  $sk") }
    }

    [void]$sb.AppendLine("`n=== CONTENU DETAILLE ===")
    foreach ($it in $selectedItems) {
        try {
            $allLines = [System.IO.File]::ReadAllLines($it.Full, [System.Text.Encoding]::UTF8)
            $total = $allLines.Length

            if ($null -ne $it.StartLine) {
                $sIdx = [Math]::Max(1, $it.StartLine)
                $eIdx = [Math]::Min($total, $it.EndLine)
                [void]$sb.AppendLine("`n================================================================================")
                [void]$sb.AppendLine("FILE: $($it.Rel)  [LIGNES $sIdx-$eIdx sur $total]")
                [void]$sb.AppendLine('================================================================================')
                for ($ln = $sIdx; $ln -le $eIdx; $ln++) {
                    if ($ShowLineNumbers) {
                        [void]$sb.AppendLine(("{0,5} | {1}" -f $ln, $allLines[$ln - 1]))
                    } else {
                        [void]$sb.AppendLine($allLines[$ln - 1])
                    }
                }
            } else {
                [void]$sb.AppendLine("`n================================================================================")
                [void]$sb.AppendLine("FILE: $($it.Rel)  [$total lignes]")
                [void]$sb.AppendLine('================================================================================')
                if ($ShowLineNumbers) {
                    for ($ln = 1; $ln -le $total; $ln++) {
                        [void]$sb.AppendLine(("{0,5} | {1}" -f $ln, $allLines[$ln - 1]))
                    }
                } else {
                    [void]$sb.AppendLine([System.IO.File]::ReadAllText($it.Full, [System.Text.Encoding]::UTF8))
                }
            }
        } catch {
            [void]$sb.AppendLine("`n[Erreur de lecture sur $($it.Rel) : $($_.Exception.Message)]")
        }
    }

    [System.IO.File]::WriteAllText($OutFile, $sb.ToString(), [System.Text.UTF8Encoding]::new($false))

    return @{
        Success  = $true
        Count    = $selectedItems.Count
        NotFound = $notFound.ToArray()
        Skipped  = $skippedBinOrHuge.ToArray()
    }
}

# ==============================================================================
# MODE FULL OPTIONNEL (TOUCHE F)
# ==============================================================================
function Write-FullDump([object]$Scan, [string]$ProjectName, [string]$OutFile, [bool]$ShowLineNumbers) {
    $maxBytes = $MaxFileSizeFullKB * 1024L
    $included = @($Scan.TextFiles | Where-Object { $_.Size -le $maxBytes } | Sort-Object Rel)
    $skipped  = @($Scan.TextFiles | Where-Object { $_.Size -gt $maxBytes } | Sort-Object Size -Descending)

    $sb = [System.Text.StringBuilder]::new(1048576)
    [void]$sb.AppendLine('================================================================================')
    [void]$sb.AppendLine("DUMP COMPLET DU PROJET : $ProjectName")
    [void]$sb.AppendLine("GENERE LE   : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
    [void]$sb.AppendLine("STACK       : $($Scan.StackSummary)")
    [void]$sb.AppendLine("FICHIERS    : $($included.Count) inclus | $($skipped.Count) texte > ${MaxFileSizeFullKB}Ko ignores | $($Scan.BinaryTotalCount) binaires ignores")
    [void]$sb.AppendLine('================================================================================')

    [void]$sb.AppendLine("`n=== ARBORESCENCE ===")
    foreach ($f in $included) { [void]$sb.AppendLine("  $($f.Rel) ($($f.SizeKB) Ko)") }

    if ($skipped.Count -gt 0) {
        [void]$sb.AppendLine("`n=== FICHIERS TEXTE > ${MaxFileSizeFullKB} Ko IGNORES ===")
        foreach ($s in $skipped) { [void]$sb.AppendLine("  $($s.Rel) ($($s.SizeKB) Ko)") }
    }

    [void]$sb.AppendLine("`n=== CONTENU ===")
    foreach ($f in $included) {
        [void]$sb.AppendLine("`n================================================================================")
        [void]$sb.AppendLine("FILE: $($f.Rel) ($($f.SizeKB) Ko)")
        [void]$sb.AppendLine('================================================================================')
        try {
            if ($ShowLineNumbers) {
                $lines = [System.IO.File]::ReadAllLines($f.Full, [System.Text.Encoding]::UTF8)
                for ($ln = 1; $ln -le $lines.Length; $ln++) {
                    [void]$sb.AppendLine(("{0,5} | {1}" -f $ln, $lines[$ln - 1]))
                }
            } else {
                [void]$sb.AppendLine([System.IO.File]::ReadAllText($f.Full, [System.Text.Encoding]::UTF8))
            }
        } catch {}
    }

    [System.IO.File]::WriteAllText($OutFile, $sb.ToString(), [System.Text.UTF8Encoding]::new($false))
    return $included.Count
}

# ==============================================================================
# PROGRAMME PRINCIPAL (WORKFLOW 2 PASSES EN BOUCLE)
# ==============================================================================
Write-Host '====================================================================' -ForegroundColor Cyan
Write-Host '  PACK-PROJECT v2  |  Analyseur universel 2 passes (MAP -> DEEP)    ' -ForegroundColor Cyan
Write-Host '====================================================================' -ForegroundColor Cyan

$target = $null
$argRaw = $env:PACK_ARG
$scriptDir = ($env:PACK_DIR).TrimEnd('\')
$scriptSelf = $env:PACK_SELF

if (-not [string]::IsNullOrWhiteSpace($argRaw) -and (Test-Path -LiteralPath $argRaw)) {
    $item = Get-Item -LiteralPath $argRaw
    if ($item.PSIsContainer) { $target = $item.FullName } else { $target = $item.Directory.FullName }
} elseif (Test-IsProjectDir $scriptDir) {
    $target = $scriptDir
} else {
    Write-Host "Astuce : glisse-depose n'importe quel dossier directement sur ce .bat !" -ForegroundColor DarkGray
    Write-Host 'Ouverture du selecteur de dossier...' -ForegroundColor Yellow
    $target = Select-ProjectFolder $scriptDir
}

if ([string]::IsNullOrWhiteSpace($target) -or -not (Test-Path -LiteralPath $target)) {
    Write-Host 'Aucun dossier selectionne. Annulation.' -ForegroundColor Red
    exit 1
}

$target = (Resolve-Path -LiteralPath $target).Path.TrimEnd('\')
$projectName = Split-Path -Leaf $target
$safeName = ($projectName -replace '[<>:"/\\|?*]', '_')
$mapFile = Join-Path $OutputFolder "${safeName}_MAP.txt"

Write-Host "Projet : $projectName" -ForegroundColor White
Write-Host "Chemin : $target" -ForegroundColor DarkGray
Write-Host 'Scan et extraction du squelette en cours...' -ForegroundColor Yellow

$scan = Scan-Project $target $scriptSelf
Write-Pass1Map $scan $projectName $mapFile

$mapBytes = (Get-Item -LiteralPath $mapFile).Length
$mapKB    = [math]::Round($mapBytes / 1KB, 1)
$mapTok   = [math]::Round($mapBytes / 4)
$fullTok  = [math]::Round($scan.TotalBytes / 4)

Copy-FileToClipboard $mapFile
if ($OpenExplorerAfter) {
    Start-Process explorer.exe -ArgumentList "/select,`"$mapFile`""
}

Write-Host ''
Write-Host '[PASSE 1 PRETE] Carte d''ensemble generee !' -ForegroundColor Green
Write-Host "  Fichier : $mapFile" -ForegroundColor White
Write-Host "  Stack   : $($scan.StackSummary)" -ForegroundColor Cyan
Write-Host "  Projet  : $($scan.TextFiles.Count) fichiers texte ($($scan.TotalLines) lignes, ~$fullTok tokens au total)" -ForegroundColor Gray
Write-Host "  Carte   : $mapKB Ko (~$mapTok tokens)" -ForegroundColor Cyan
Write-Host "  Astuce  : Le fichier est pret dans le presse-papiers (Ctrl+V dans le chat) ET selectionne dans l'Explorateur." -ForegroundColor DarkGray

$passCounter = 1

while ($true) {
    $lnState = if ($IncludeLineNumbers) { 'ON' } else { 'OFF' }
    Write-Host ''
    Write-Host '--------------------------------------------------------------------' -ForegroundColor DarkGray
    Write-Host '  [ENTREE]  Passe 2 : lire la liste copiee depuis l''IA -> generer _DEEP' -ForegroundColor Yellow
    Write-Host "  [F]       Tout dumper en un seul fichier (_FULL.txt)" -ForegroundColor Gray
    Write-Host "  [M]       Re-scanner et regenerer la carte (_MAP.txt)" -ForegroundColor Gray
    Write-Host "  [L]       Basculer les numeros de lignes (actuel : $lnState)" -ForegroundColor Gray
    Write-Host '  [Q]       Quitter' -ForegroundColor DarkGray
    Write-Host '--------------------------------------------------------------------' -ForegroundColor DarkGray

    $choice = (Read-Host 'Action').Trim().ToUpper()

    if ($choice -eq 'Q' -or $choice -eq 'EXIT') {
        break
    }
    elseif ($choice -eq 'L') {
        $IncludeLineNumbers = -not $IncludeLineNumbers
        Write-Host "Numeros de lignes en Passe 2 : $(if ($IncludeLineNumbers) { 'ACTIVES' } else { 'DESACTIVES' })" -ForegroundColor Cyan
        continue
    }
    elseif ($choice -eq 'M') {
        Write-Host 'Re-scan du projet...' -ForegroundColor Yellow
        $scan = Scan-Project $target $scriptSelf
        Write-Pass1Map $scan $projectName $mapFile
        $mapKB = [math]::Round((Get-Item -LiteralPath $mapFile).Length / 1KB, 1)
        $mapTok = [math]::Round((Get-Item -LiteralPath $mapFile).Length / 4)
        Copy-FileToClipboard $mapFile
        if ($OpenExplorerAfter) { Start-Process explorer.exe -ArgumentList "/select,`"$mapFile`"" }
        Write-Host "[MAP MIS A JOUR] $mapFile ($mapKB Ko | ~$mapTok tokens)" -ForegroundColor Green
        continue
    }
    elseif ($choice -eq 'F') {
        $fullFile = Join-Path $OutputFolder "${safeName}_FULL.txt"
        Write-Host 'Generation du dump complet...' -ForegroundColor Yellow
        $cnt = Write-FullDump $scan $projectName $fullFile $IncludeLineNumbers
        $fBytes = (Get-Item -LiteralPath $fullFile).Length
        $fKB = [math]::Round($fBytes / 1KB, 1)
        $fTok = [math]::Round($fBytes / 4)
        Copy-FileToClipboard $fullFile
        if ($OpenExplorerAfter) { Start-Process explorer.exe -ArgumentList "/select,`"$fullFile`"" }
        Write-Host "[DUMP COMPLET PRET] $fullFile ($cnt fichiers | $fKB Ko | ~$fTok tokens)" -ForegroundColor Green
        continue
    }
    elseif ($choice -eq '') {
        $clip = Get-ClipboardTextSafe
        if ([string]::IsNullOrWhiteSpace($clip)) {
            Write-Host 'Presse-papiers vide (ou contient encore le fichier). Copie d''abord le bloc ===PACK_REQUEST=== de l''IA !' -ForegroundColor Red
            continue
        }

        $reqs = Parse-PackRequest $clip
        if ($reqs.Count -eq 0) {
            Write-Host 'Aucun chemin exploitable trouve dans le presse-papiers.' -ForegroundColor Red
            continue
        }

        # Re-scan rapide si le projet a pu bouger entre temps? Non, on garde l'index rapide + lecture disque en direct!
        $deepFile = Join-Path $OutputFolder "${safeName}_DEEP_${passCounter}.txt"
        $res = Write-Pass2Deep $scan $projectName $reqs $deepFile $IncludeLineNumbers

        if (-not $res.Success) {
            Write-Host 'Aucun des chemins demandes n''a ete trouve dans le projet.' -ForegroundColor Red
            if ($res.NotFound.Count -gt 0) {
                Write-Host 'Introuvables :' -ForegroundColor Yellow
                foreach ($nf in $res.NotFound) { Write-Host "  - $nf" -ForegroundColor DarkYellow }
            }
            continue
        }

        $dBytes = (Get-Item -LiteralPath $deepFile).Length
        $dKB    = [math]::Round($dBytes / 1KB, 1)
        $dTok   = [math]::Round($dBytes / 4)

        Copy-FileToClipboard $deepFile
        if ($OpenExplorerAfter) {
            Start-Process explorer.exe -ArgumentList "/select,`"$deepFile`""
        }

        Write-Host ''
        Write-Host "[PASSE 2 #$passCounter PRETE] Contexte cible genere !" -ForegroundColor Green
        Write-Host "  Fichier  : $deepFile" -ForegroundColor White
        Write-Host "  Contenu  : $($res.Count) fichier(s)/extrait(s) | $dKB Ko (~$dTok tokens)" -ForegroundColor Cyan
        Write-Host "  Astuce   : Pret a coller (Ctrl+V) dans le chat ou glisser depuis l'Explorateur." -ForegroundColor DarkGray

        if ($res.NotFound.Count -gt 0) {
            Write-Host "  Introuvables ($($res.NotFound.Count)) :" -ForegroundColor Yellow
            foreach ($nf in $res.NotFound) { Write-Host "    - $nf" -ForegroundColor DarkYellow }
        }
        if ($res.Skipped.Count -gt 0) {
            Write-Host "  Ignores ($($res.Skipped.Count)) :" -ForegroundColor Yellow
            foreach ($sk in $res.Skipped) { Write-Host "    - $sk" -ForegroundColor DarkYellow }
        }

        $passCounter++
    }
    else {
        Write-Host "Touche inconnue '$choice'. Appuie sur ENTREE, F, M, L ou Q." -ForegroundColor DarkYellow
    }
}
