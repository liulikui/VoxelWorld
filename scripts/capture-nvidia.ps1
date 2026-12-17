<#
.SYNOPSIS
    Capture a short Nsight Graphics GPU Trace and join its per-pass counters to a .vperf file.
.EXAMPLE
    .\capture-nvidia.ps1 -OutFile .\ecology.vperf -StartFrame 240 -Frames 12
#>
param(
    [string]$BinDir,
    [string]$OutFile = 'Ecology-NVIDIA.vperf',
    [string]$Ngfx,
    [ValidateRange(1,1000000)][int]$StartFrame = 180,
    [ValidateRange(1,120)][int]$Frames = 12,
    [string]$ViewerArgs = '--terrain ecology --invokers 1 --perf-invoker 1'
)
$ErrorActionPreference = 'Stop'
if (!$BinDir) {
    $BinDir = $PSScriptRoot
    if (!(Test-Path -LiteralPath (Join-Path $BinDir 'VoxelWorldViewer.exe'))) {
        $BinDir = Join-Path (Split-Path -Parent $PSScriptRoot) 'build-windows-native\Release'
    }
}
$BinDir = (Resolve-Path -LiteralPath $BinDir).Path
$viewer = (Resolve-Path -LiteralPath (Join-Path $BinDir 'VoxelWorldViewer.exe')).Path
$analyzer = (Resolve-Path -LiteralPath (Join-Path $BinDir 'VoxelPerfViewer.exe')).Path
if (!$Ngfx) {
    $install = Join-Path $env:ProgramFiles 'NVIDIA Corporation'
    $Ngfx = Get-ChildItem -LiteralPath $install -Directory -Filter 'Nsight Graphics *' -ErrorAction SilentlyContinue |
        ForEach-Object { Get-ChildItem -LiteralPath $_.FullName -Filter ngfx.exe -Recurse -File } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1 -ExpandProperty FullName
}
if (!$Ngfx) { throw 'Install NVIDIA Nsight Graphics with GPU Trace support or specify -Ngfx.' }
$Ngfx = (Resolve-Path -LiteralPath $Ngfx).Path
$OutFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutFile)
if (Test-Path -LiteralPath $OutFile) { throw "Choose a new output path. Already exists: $OutFile" }
if ($ViewerArgs -match '--perf-(capture|frames|markers)\b') { throw 'This script supplies the file and recording duration.' }
$work = if (Test-Path -LiteralPath (Join-Path $BinDir 'assets')) { $BinDir } else { Split-Path -Parent $PSScriptRoot }
$run = "vperf-$([guid]::NewGuid().ToString('N'))"
$dest = Join-Path ([IO.Path]::GetTempPath()) $run
New-Item -ItemType Directory -Path $dest | Out-Null
# Use a unique relative filename to avoid nested Windows command-line quoting.
$raw = Join-Path $work "$run.vperf"
$launch = "$ViewerArgs --perf-markers --perf-capture $run.vperf --perf-frames $($StartFrame + $Frames + 600)"
Write-Host "Nsight diagnostics: $dest"
& $Ngfx --activity 'GPU Trace Profiler' --platform Windows --exe $viewer --dir $work --args $launch --output-dir $dest --start-after-frames $StartFrame --limit-to-frames $Frames --max-duration-ms 5000 --set-gpu-clocks unaltered --auto-export
$regimes = Get-ChildItem -LiteralPath $dest -Recurse -Filter GPUTRACE_REGIMES.xls | Select-Object -First 1
if (!$regimes -or !(Test-Path -LiteralPath $raw)) {
    throw "GPU Trace export unavailable. Check Nsight counter access and the viewer arguments. Any raw trace is at $raw."
}
& $analyzer --merge-ngfx $raw $regimes.FullName $OutFile | Out-Null
if ($LASTEXITCODE -ne 0) { throw "No matching tagged frames or invalid report. Check $raw and $dest." }
Move-Item -LiteralPath $raw -Destination (Join-Path $dest 'recording.vperf')
Write-Output "Open with VoxelPerfViewer.exe: $OutFile"
