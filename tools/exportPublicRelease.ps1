<#
.SYNOPSIS
Export a clean, open-source-ready copy of the FSAE simulation repository.

.DESCRIPTION
Copies source code, Simulink models, docs, and sanitized reference assets from
the private repository into a new target directory while excluding:
- Git history (.git), local caches, and editor/model backup files
- Raw FSAE TTC tire test data, vendor datasheets/maps, and team ESF/E41 files
- Generated simulation/test results and local agent/tool directories

Also strips Git LFS rules from .gitattributes, updates .gitignore comments,
optionally refreshes MATLAB Project metadata via setupProject(), runs tests,
and initializes a fresh Git repository.

.EXAMPLE
.\tools\exportPublicRelease.ps1 -Destination E:\FSAE_model_public -InitializeGit

.EXAMPLE
.\tools\exportPublicRelease.ps1 -Destination E:\FSAE_model_public -SyncExistingRepo

.EXAMPLE
.\tools\exportPublicRelease.ps1 -Destination E:\FSAE_model_public -RunTests -InitializeGit
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Destination,

    [switch]$Force,
    [switch]$SyncExistingRepo,
    [switch]$IncludeTrackImages,
    [switch]$ExcludeFittedTireData,
    [switch]$SkipProjectRefresh,
    [switch]$RunTests,
    [switch]$InitializeGit
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if ($SyncExistingRepo -and $InitializeGit) {
    throw "-SyncExistingRepo and -InitializeGit cannot be used together; -SyncExistingRepo preserves the existing .git repository."
}

$repoRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot ".."))
$destFull = [System.IO.Path]::GetFullPath($Destination)

if ($destFull.Equals($repoRoot, [System.StringComparison]::OrdinalIgnoreCase) -or
    $destFull.StartsWith($repoRoot + [System.IO.Path]::DirectorySeparatorChar, [System.StringComparison]::OrdinalIgnoreCase)) {
    throw "Destination '$destFull' must be outside source repository '$repoRoot'."
}

if ($SyncExistingRepo) {
    if (-not (Test-Path -LiteralPath $destFull -PathType Container)) {
        throw "Destination '$destFull' does not exist. Create it first with -InitializeGit before using -SyncExistingRepo."
    }
    if (-not (Test-Path -LiteralPath (Join-Path $destFull ".git"))) {
        throw "Destination '$destFull' does not contain a .git directory; cannot use -SyncExistingRepo."
    }
    foreach ($item in (Get-ChildItem -LiteralPath $destFull -Force)) {
        if ($item.Name -ne ".git") {
            Remove-Item -LiteralPath $item.FullName -Recurse -Force
        }
    }
} elseif (Test-Path -LiteralPath $destFull) {
    $existing = Get-ChildItem -LiteralPath $destFull -Force -ErrorAction SilentlyContinue
    if ($existing -and -not $Force) {
        throw "Destination '$destFull' already exists and is not empty. Pass -Force to replace it, or -SyncExistingRepo to update an existing Git checkout."
    }
    if ($existing) {
        Remove-Item -LiteralPath $destFull -Recurse -Force
    }
}
if (-not (Test-Path -LiteralPath $destFull)) {
    New-Item -ItemType Directory -Path $destFull -Force | Out-Null
}

$excludedDirRelPaths = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    ".git",
    "cache",
    "codegen",
    "slprj",
    "sck",
    ".codex",
    ".codex_docx_qa",
    ".matlab_prefs_codex",
    ".satk",
    ".agents",
    "tools/ffmpeg",
    "data/TireData/TTC",
    "data/MotorMaps/A2370DD_Matlab"
) | ForEach-Object { [void]$excludedDirRelPaths.Add($_) }

$excludedFileRelPaths = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
@(
    "data/BatteryMaps/ESF.xlsx",
    "data/BatteryMaps/_INR21700-RS50_2025.1.2_1_.pdf",
    "data/E41悬架转向参数表 .docx",
    "data/_TTX25 MkII Dyno N vs mmps.pdf",
    "data/MotorMaps/Information_characteristic_diagram_en.pdf",
    "data/MotorMaps/motor_data_sheet_a2370dd_dd5.pdf",
    "data/MotorMaps/motor_efficiency_a2370dd_dd5.pdf",
    "data/TireData/ttc_inventory.csv",
    "data/TireData/TTC_Tire_Model_Report.md",
    "data/TireData/relaxation/relaxation_events.csv",
    "suspension_geometry/E41硬点.xlsx",
    "scripts/initialization/installE41VehicleParameters.m",
    "apps/FSAERaceReplayApp.m.backup"
) | ForEach-Object { [void]$excludedFileRelPaths.Add($_) }

if (-not $IncludeTrackImages) {
    [void]$excludedFileRelPaths.Add("data/TrackData/FSG26_map_v20260726_main.jpg")
    [void]$excludedFileRelPaths.Add("scenarios/Endurance/assets/2024_fsec_endurance_track.png")
}

if ($ExcludeFittedTireData) {
    [void]$excludedFileRelPaths.Add("data/TireData/TireModelData.mat")
    [void]$excludedFileRelPaths.Add("data/TireData/relaxation/TireRelaxationData.mat")
}

$excludedFileRegex = '(\.asv|\.autosave|\.slxc|\.tmp|\.temp|\.swp|\.swo|\.(?:slx|mdl|sldd)\.r20\d\d[ab])$|^(~\$|\.DS_Store$|Thumbs\.db$|desktop\.ini$)'

function Test-ShouldCopyDirectory {
    param([string]$RelPath)
    if ($excludedDirRelPaths.Contains($RelPath)) { return $false }
    if ($RelPath -match '(^|/)[^/]+_rtw$') { return $false }
    return $true
}

function Test-ShouldCopyFile {
    param([string]$RelPath, [string]$Name)
    if ($excludedFileRelPaths.Contains($RelPath)) { return $false }
    if ($Name -match $excludedFileRegex) { return $false }
    # Inside any results/ directory, keep only README.md and .gitkeep
    if ($RelPath -match '(^|/)results/') {
        if ($Name -ne 'README.md' -and $Name -ne '.gitkeep') {
            return $false
        }
    }
    return $true
}

$copiedFiles = 0
$stack = [System.Collections.Generic.Stack[string]]::new()
$stack.Push("")

while ($stack.Count -gt 0) {
    $relDir = $stack.Pop()
    $srcDir = if ($relDir -eq "") { $repoRoot } else { Join-Path $repoRoot ($relDir -replace '/', '\') }
    $dstDir = if ($relDir -eq "") { $destFull } else { Join-Path $destFull ($relDir -replace '/', '\') }

    if (-not (Test-Path -LiteralPath $dstDir)) {
        New-Item -ItemType Directory -Path $dstDir -Force | Out-Null
    }

    foreach ($entry in Get-ChildItem -LiteralPath $srcDir -Force) {
        $relPath = if ($relDir -eq "") { $entry.Name } else { "$relDir/$($entry.Name)" }
        if ($entry.PSIsContainer) {
            if (Test-ShouldCopyDirectory -RelPath $relPath) {
                $stack.Push($relPath)
            }
        } else {
            if (Test-ShouldCopyFile -RelPath $relPath -Name $entry.Name) {
                $targetFile = Join-Path $dstDir $entry.Name
                Copy-Item -LiteralPath $entry.FullName -Destination $targetFile -Force
                $copiedFiles++
            }
        }
    }
}

# Ensure empty placeholder directory exists for user-supplied TTC data
$ttcPlaceholderDir = Join-Path $destFull "data\TireData\TTC"
New-Item -ItemType Directory -Path $ttcPlaceholderDir -Force | Out-Null
Set-Content -LiteralPath (Join-Path $ttcPlaceholderDir ".gitkeep") -Value "" -NoNewline -Encoding UTF8

# Remove Git LFS rules from .gitattributes in exported repository
$gitAttrPath = Join-Path $destFull ".gitattributes"
if (Test-Path -LiteralPath $gitAttrPath) {
    $attrLines = Get-Content -LiteralPath $gitAttrPath -Encoding UTF8
    $filteredLines = $attrLines | Where-Object {
        $_ -notmatch 'filter=lfs' -and
        $_ -notmatch 'Git LFS'
    }
    $cleanAttr = ($filteredLines -join "`r`n").TrimEnd() + "`r`n"
    [System.IO.File]::WriteAllText($gitAttrPath, $cleanAttr, [System.Text.UTF8Encoding]::new($false))
}

# Update .gitignore top comment for public release
$gitignorePath = Join-Path $destFull ".gitignore"
if (Test-Path -LiteralPath $gitignorePath) {
    $giContent = [System.IO.File]::ReadAllText($gitignorePath, [System.Text.UTF8Encoding]::new($false))
    $giContent = $giContent -replace '^# 私有完整项目：[^\r\n]*', '# 公开版本工程：忽略仿真结果、缓存与本机工具产物。'
    [System.IO.File]::WriteAllText($gitignorePath, $giContent, [System.Text.UTF8Encoding]::new($false))
}

# Optionally refresh MATLAB Project metadata and run tests
if (-not $SkipProjectRefresh -or $RunTests) {
    $matlabCmd = Get-Command matlab -ErrorAction SilentlyContinue
    if (-not $matlabCmd) {
        if ($RunTests) {
            throw "MATLAB executable not found on PATH; cannot run -RunTests."
        }
        Write-Warning "MATLAB executable not found on PATH; skipped setupProject() metadata refresh."
    } else {
        $escapedDest = $destFull.Replace("'", "''")
        $matlabScript = "cd('$escapedDest'); openProject(pwd); addpath(fullfile(pwd,'scripts','initialization')); setupProject(); initProject();"
        if ($RunTests) {
            $matlabScript += " r = runAllTests(Suite='fast', FailOnError=true);"
        }
        Write-Host "Running MATLAB project refresh in exported folder..."
        & $matlabCmd.Source -batch $matlabScript
        if ($LASTEXITCODE -ne 0) {
            throw "MATLAB setup/test verification failed with exit code $LASTEXITCODE."
        }
    }
}

# Optionally initialize a clean single-commit Git repository
if ($InitializeGit) {
    $gitCmd = Get-Command git -ErrorAction SilentlyContinue
    if (-not $gitCmd) {
        throw "git executable not found on PATH; cannot run -InitializeGit."
    }
    & $gitCmd.Source -C $destFull init
    if ($LASTEXITCODE -ne 0) { throw "git init failed." }
    & $gitCmd.Source -C $destFull add .
    if ($LASTEXITCODE -ne 0) { throw "git add failed." }
    & $gitCmd.Source -C $destFull commit -m "Initial public release"
    if ($LASTEXITCODE -ne 0) { throw "git commit failed." }
}

$totalBytes = (Get-ChildItem -LiteralPath $destFull -Recurse -Force -File |
    Where-Object { $_.FullName -notmatch '\\\.git\\' -and $_.FullName -notmatch '\\cache\\' } |
    Measure-Object -Property Length -Sum).Sum
$totalMB = [math]::Round($totalBytes / 1MB, 2)

Write-Host ""
Write-Host "Public release export complete:"
Write-Host "  Destination : $destFull"
Write-Host "  Copied files: $copiedFiles"
Write-Host "  Payload size: $totalMB MB (excluding .git and cache)"

if ($SyncExistingRepo) {
    $gitCmd = Get-Command git -ErrorAction SilentlyContinue
    if ($gitCmd) {
        Write-Host ""
        Write-Host "Existing repository status (review before committing):"
        & $gitCmd.Source -C $destFull status -s
    }
}
