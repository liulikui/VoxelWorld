<#
.SYNOPSIS
    Package VoxelWorldViewer.exe and all runtime assets into a self-contained folder.

.EXAMPLE
    .\scripts\package-windows.ps1
    .\scripts\package-windows.ps1 -OutDir D:\VoxelWorldRelease -Build -Zip
#>
param(
    [string]$BuildDir,
    [string]$OutDir,
    [string]$DependencyDirectory,
    [ValidateSet('Release', 'Debug', 'Publish')]
    [string]$Configuration = 'Release',
    [switch]$Build,
    [switch]$Zip,
    [switch]$IncludeCli,
    [switch]$IncludePdb,
    [switch]$NoClean,
    [string]$SourceDirectory
)

$ErrorActionPreference = 'Stop'

$repo = Split-Path -Parent $PSScriptRoot
if (-not $BuildDir) { $BuildDir = Join-Path $repo 'build-windows-native' }
$BuildDir = [IO.Path]::GetFullPath($BuildDir)
if (!$DependencyDirectory) { $DependencyDirectory = Join-Path $BuildDir 'dependencies' }
if (!$SourceDirectory) { $SourceDirectory = Join-Path $DependencyDirectory 'sources' }

if (-not $OutDir) {
    $suffix = if ($Configuration -eq 'Debug') { 'VoxelWorld-Debug' } elseif ($Configuration -eq 'Publish') { 'VoxelWorld-Publish' } else { 'VoxelWorld' }
    $OutDir = Join-Path (Join-Path $repo 'dist') $suffix
}
$OutDir = [IO.Path]::GetFullPath($OutDir)

$binDir = Join-Path $BuildDir $Configuration
$viewerExe = Join-Path $binDir 'VoxelWorldViewer.exe'
$modelViewerExe = Join-Path $binDir 'VoxelModelViewer.exe'
$perfExe = Join-Path $binDir 'VoxelPerfViewer.exe'
$withPerf = $Configuration -ne 'Publish' -and !(Select-String -LiteralPath (Join-Path $BuildDir 'CMakeCache.txt') -Pattern '^VOXEL_ENABLE_PROFILING:BOOL=(OFF|FALSE|0|NO)$' -Quiet)
$cliExe = Join-Path $binDir 'voxel_world.exe'

if ($Build -or ($withPerf -and !(Test-Path -LiteralPath $perfExe)) -or -not (Test-Path -LiteralPath $viewerExe)) {
    $targets = @('VoxelWorldViewer', 'VoxelModelViewer')
    if ($withPerf) { $targets += 'VoxelPerfViewer' }
    if ($IncludeCli) { $targets += 'voxel_world' }
    Write-Host "Building $($targets -join ', ') ($Configuration)..."
    & cmake --build $BuildDir --config $Configuration --target @targets
    if ($LASTEXITCODE -ne 0) { throw "CMake build failed with exit code $LASTEXITCODE." }
}

if (-not (Test-Path -LiteralPath $viewerExe)) {
    throw "Cannot find built executable: $viewerExe"
}

if ($NoClean -and !$withPerf -and (Test-Path -LiteralPath (Join-Path $OutDir 'VoxelPerfViewer.exe'))) {
    throw 'Choose a new Publish directory or remove -NoClean to avoid bundling a stale profiler.'
}
if (-not $NoClean -and (Test-Path -LiteralPath $OutDir)) {
    Remove-Item -LiteralPath $OutDir -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

# 1. Executables (statically linked against CRT, OpenVDB, oneTBB, Imath, Bullet + embedded DXBC shaders)
Copy-Item -LiteralPath $viewerExe -Destination $OutDir -Force
if ($withPerf) {
    Copy-Item -LiteralPath $perfExe -Destination $OutDir -Force
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'capture-nvidia.ps1') -Destination $OutDir -Force
    Copy-Item -LiteralPath (Join-Path $repo 'docs/performance.md') -Destination $OutDir -Force
}
if (Test-Path -LiteralPath $modelViewerExe) {
    Copy-Item -LiteralPath $modelViewerExe -Destination $OutDir -Force
}
if ($IncludeCli -and (Test-Path -LiteralPath $cliExe)) {
    Copy-Item -LiteralPath $cliExe -Destination $OutDir -Force
}
if ($IncludePdb) {
    foreach ($exePath in @($viewerExe, $modelViewerExe, $perfExe, $cliExe)) {
        $pdbPath = [IO.Path]::ChangeExtension($exePath, '.pdb')
        if ((Test-Path -LiteralPath $pdbPath) -and (Test-Path -LiteralPath (Join-Path $OutDir (Split-Path -Leaf $exePath)))) {
            Copy-Item -LiteralPath $pdbPath -Destination $OutDir -Force
        }
    }
}

# Copy any non-system DLLs if a shared build configuration was used
Get-ChildItem -LiteralPath $binDir -Filter '*.dll' -ErrorAction SilentlyContinue | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination $OutDir -Force
}

# 2. Runtime assets (must reside in <OutDir>\assets\ for VoxelWorldViewer.exe)
$assetsSrc = Join-Path $repo 'assets'
$assetsDst = Join-Path $OutDir 'assets'
if (-not (Test-Path -LiteralPath $assetsSrc)) {
    throw "Cannot find assets directory: $assetsSrc"
}
New-Item -ItemType Directory -Force -Path $assetsDst | Out-Null
Copy-Item -Path (Join-Path $assetsSrc '*') -Destination $assetsDst -Recurse -Force

# 3. Example voxel models (optional convenience samples for OBJ import)
$examplesSrc = Join-Path $repo 'examples'
if (Test-Path -LiteralPath $examplesSrc) {
    $examplesDst = Join-Path $OutDir 'examples'
    New-Item -ItemType Directory -Force -Path $examplesDst | Out-Null
    Copy-Item -Path (Join-Path $examplesSrc '*') -Destination $examplesDst -Recurse -Force
}

# 4. Third-party licenses
$licensesDst = Join-Path $OutDir 'licenses'
New-Item -ItemType Directory -Force -Path $licensesDst | Out-Null
$licenseCandidates = @(
    @{ Src = (Join-Path $repo 'LICENSE');                                                           Dst = 'VoxelWorld-LICENSE.txt' },
    @{ Src = (Join-Path $repo 'third_party\MANN-NOTICE.txt');                                       Dst = 'MANN-NOTICE.txt' },
    @{ Src = (Join-Path $repo 'third_party\VTK-Copyright.txt');                                     Dst = 'VTK-Copyright.txt' },
    @{ Src = (Join-Path $BuildDir '_deps\bullet-src\LICENSE.txt');                                  Dst = 'Bullet-LICENSE.txt' },
    @{ Src = (Join-Path $SourceDirectory 'openvdb-13.0.0\LICENSE');                               Dst = 'OpenVDB-LICENSE.txt' },
    @{ Src = (Join-Path $SourceDirectory 'oneTBB-2022.3.0\LICENSE.txt');                          Dst = 'oneTBB-LICENSE.txt' },
    @{ Src = (Join-Path $SourceDirectory 'Imath-3.2.1\LICENSE.md');                              Dst = 'Imath-LICENSE.md' }
)
foreach ($item in $licenseCandidates) {
    if (Test-Path -LiteralPath $item.Src) {
        Copy-Item -LiteralPath $item.Src -Destination (Join-Path $licensesDst $item.Dst) -Force
    }
}

# 5. Verify required runtime files exist in the expected directory layout
$requiredRelPaths = @(
    'VoxelWorldViewer.exe',
    'assets\wolf_mann.glb',
    'assets\wolf_mann_lod1.glb',
    'assets\wolf_mann_lod2.glb',
    'assets\mann_weights.bin'
)
foreach ($rel in $requiredRelPaths) {
    $full = Join-Path $OutDir $rel
    if (-not (Test-Path -LiteralPath $full)) {
        throw "Packaging verification failed: missing $rel in $OutDir"
    }
}

$allFiles = Get-ChildItem -LiteralPath $OutDir -Recurse -File
$totalBytes = ($allFiles | Measure-Object -Property Length -Sum).Sum
$totalMiB = [Math]::Round($totalBytes / 1MB, 2)

Write-Host ""
Write-Host "Packaged successfully: $OutDir"
Write-Host "Files: $($allFiles.Count) | Total size: $totalMiB MiB"
Write-Host "Layout:"
foreach ($f in ($allFiles | Sort-Object FullName)) {
    $rel = $f.FullName.Substring($OutDir.Length + 1)
    $sizeKiB = [Math]::Round($f.Length / 1KB, 1)
    Write-Host ("  {0,-42} {1,9} KiB" -f $rel, $sizeKiB)
}

if ($Zip) {
    $zipPath = "$OutDir.zip"
    if (Test-Path -LiteralPath $zipPath) { Remove-Item -LiteralPath $zipPath -Force }
    Compress-Archive -Path $OutDir -DestinationPath $zipPath -CompressionLevel Optimal
    $zipMiB = [Math]::Round((Get-Item -LiteralPath $zipPath).Length / 1MB, 2)
    Write-Host "Archive created: $zipPath ($zipMiB MiB)"
}
