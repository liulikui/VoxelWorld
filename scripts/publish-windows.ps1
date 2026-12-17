<#
.SYNOPSIS
    Build and package the Windows Publish configuration.
.EXAMPLE
    .\scripts\publish-windows.ps1 -Zip
.EXAMPLE
    .\scripts\publish-windows.ps1 -OutDir .\dist\VoxelWorld-Delivery -Zip
#>
param(
    [string]$BuildDir,
    [string]$OutDir,
    [string]$DependencyDirectory,
    [string]$SourceDirectory,
    [string]$BulletArchive,
    [switch]$Zip
)

$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
if (!$OutDir) {
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmssfff'
    $OutDir = Join-Path $repo "dist\VoxelWorld-Publish-$stamp"
}
$OutDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutDir)

if ((Test-Path -LiteralPath $OutDir) -and
    (!(Test-Path -LiteralPath $OutDir -PathType Container) -or
     (Get-ChildItem -LiteralPath $OutDir -Force | Select-Object -First 1))) {
    throw "Choose a new or empty Publish directory. Output already exists: $OutDir"
}
if ($Zip -and (Test-Path -LiteralPath "$OutDir.zip")) {
    throw "Choose a new Publish output path. Archive already exists: $OutDir.zip"
}

$paths = @{
    BuildDir = $BuildDir
    DependencyDirectory = $DependencyDirectory
    SourceDirectory = $SourceDirectory
}
& (Join-Path $PSScriptRoot 'build-windows.ps1') @paths -BulletArchive $BulletArchive -Configuration Publish
& (Join-Path $PSScriptRoot 'package-windows.ps1') @paths -Configuration Publish -OutDir $OutDir -IncludeCli -NoClean -Zip:$Zip
