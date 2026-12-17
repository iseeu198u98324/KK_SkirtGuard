[CmdletBinding()]
param(
    [string]$GameRoot = $env:KOIKATSU_ROOT,
    # Package the bin\KK_SkirtGuard.dll that is already there, for example one that was just tested in the game.
    [switch]$SkipBuild
)
$ErrorActionPreference = 'Stop'
# Tests, a release build (no .pdb, no local paths in the DLL), then the ZIP users install.
& (Join-Path $PSScriptRoot 'test.ps1')
if (!$SkipBuild) { & (Join-Path $PSScriptRoot 'build.ps1') -GameRoot $GameRoot }
$pluginSource = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src\Plugin.cs') -Raw
if ($pluginSource -notmatch 'Version\s*=\s*"([0-9.]+)"') { throw 'Version not found in src\Plugin.cs.' }
$version = $Matches[1]
$distPath = Join-Path $PSScriptRoot 'dist'
$stagePath = Join-Path $distPath ('KK_SkirtGuard-' + $version)
if (Test-Path -LiteralPath $stagePath) { Remove-Item -LiteralPath $stagePath -Recurse -Force }
$pluginPath = Join-Path $stagePath 'BepInEx\plugins\KK_SkirtGuard'
New-Item -ItemType Directory -Force -Path $pluginPath | Out-Null
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'bin\KK_SkirtGuard.dll') -Destination $pluginPath
$nativeDll = Join-Path $PSScriptRoot 'bin\SkirtGuardNative.dll'
$hasNative = Test-Path -LiteralPath $nativeDll
if ($hasNative) { Copy-Item -LiteralPath $nativeDll -Destination $pluginPath }
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'README.md'),(Join-Path $PSScriptRoot 'LICENSE') -Destination $stagePath
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'docs') -Destination $stagePath -Recurse
$hash = (Get-FileHash -LiteralPath (Join-Path $pluginPath 'KK_SkirtGuard.dll') -Algorithm SHA256).Hash
$hashLines = @($hash + '  BepInEx/plugins/KK_SkirtGuard/KK_SkirtGuard.dll')
if ($hasNative) {
    $nativeHash = (Get-FileHash -LiteralPath (Join-Path $pluginPath 'SkirtGuardNative.dll') -Algorithm SHA256).Hash
    $hashLines += ($nativeHash + '  BepInEx/plugins/KK_SkirtGuard/SkirtGuardNative.dll')
}
Set-Content -LiteralPath (Join-Path $stagePath 'SHA256.txt') -Value $hashLines
$zipPath = Join-Path $distPath ('KK_SkirtGuard-' + $version + '.zip')
# Written by hand because Compress-Archive in Windows PowerShell stores backslashes, which other unzip tools misread.
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
if (Test-Path -LiteralPath $zipPath) { Remove-Item -LiteralPath $zipPath }
$zip = [IO.Compression.ZipFile]::Open($zipPath, 'Create')
try {
    foreach ($file in Get-ChildItem -LiteralPath $stagePath -Recurse -File) {
        $name = $file.FullName.Substring($stagePath.Length + 1).Replace('\', '/')
        [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip, $file.FullName, $name) | Out-Null
    }
} finally { $zip.Dispose() }
Write-Host "Packaged $zipPath"
Write-Host "DLL SHA256: $hash"
