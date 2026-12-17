[CmdletBinding()]
param(
    # Koikatsu install folder (the one that holds Koikatu_Data and BepInEx).
    [string]$GameRoot = $env:KOIKATSU_ROOT,
    # Copy the built DLL into <GameRoot>\BepInEx\plugins\KK_SkirtGuard.
    [switch]$Install,
    # Also write a .pdb. Debug builds record the local build path in the DLL; do not ship them.
    [switch]$DebugSymbols,
    # KK_SkirtGuard.DevN gives a unique assembly name for live reloading during development.
    [string]$AssemblyName = 'KK_SkirtGuard'
)
$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrEmpty($GameRoot)) { throw 'Pass -GameRoot <Koikatsu folder> or set the KOIKATSU_ROOT environment variable.' }
$managedPath = Join-Path $GameRoot 'Koikatu_Data\Managed'
$outputPath = Join-Path $PSScriptRoot 'bin'
New-Item -ItemType Directory -Force -Path $outputPath | Out-Null
$references = @('mscorlib.dll','System.dll','System.Core.dll','System.Xml.dll','UnityEngine.dll','UnityEngine.UI.dll','Assembly-CSharp.dll','Assembly-CSharp-firstpass.dll') | ForEach-Object { Join-Path $managedPath $_ }
$references += @(Join-Path $GameRoot 'BepInEx\core\BepInEx.dll'; Join-Path $GameRoot 'BepInEx\core\0Harmony.dll'; Join-Path $GameRoot 'BepInEx\plugins\KKAPI.dll'; Join-Path $GameRoot 'BepInEx\plugins\KK_BepisPlugins\ExtensibleSaveFormat.dll')
foreach ($referencePath in $references) { if (!(Test-Path -LiteralPath $referencePath)) { throw "Missing reference: $referencePath" } }
if ($AssemblyName -notmatch '^KK_SkirtGuard(\.Dev[0-9]+)?$') { throw 'Invalid assembly name.' }
if ($Install -and $AssemblyName -ne 'KK_SkirtGuard') { throw 'Do not install development assemblies.' }
$cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (!(Test-Path -LiteralPath $cscPath)) { $cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe' }
$dllPath = Join-Path $outputPath ($AssemblyName + '.dll')
$pdbPath = Join-Path $outputPath ($AssemblyName + '.pdb')
if (Test-Path -LiteralPath $pdbPath) { Remove-Item -LiteralPath $pdbPath }
$compileArgs = @('/nologo','/target:library','/langversion:5','/nostdlib+','/noconfig','/unsafe+','/optimize+',('/out:' + $dllPath))
if ($DebugSymbols) { $compileArgs += '/debug:full' } else { $compileArgs += '/debug-' }
$compileArgs += $references | ForEach-Object { '/r:' + $_ }
$compileArgs += Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'src') -Recurse -Filter '*.cs' | ForEach-Object FullName
& $cscPath @compileArgs
if ($LASTEXITCODE -ne 0) { throw 'Plugin compilation failed. No game files changed.' }
Write-Host "Built bin\$AssemblyName.dll"
$nativeScript = Join-Path $PSScriptRoot 'native\build_native.ps1'
$nativeDll = Join-Path $outputPath 'SkirtGuardNative.dll'
if ($AssemblyName -eq 'KK_SkirtGuard' -and (Test-Path -LiteralPath $nativeScript)) {
    try { & $nativeScript -OutName 'SkirtGuardNative.dll' }
    catch { Write-Warning "Native AVX2 accelerator build skipped ($($_.Exception.Message)); plugin will use C# fallback." }
}
if ($Install) {
    $installPath = Join-Path $GameRoot 'BepInEx\plugins\KK_SkirtGuard'
    New-Item -ItemType Directory -Force -Path $installPath | Out-Null
    Copy-Item -LiteralPath $dllPath -Destination $installPath -Force
    if (Test-Path -LiteralPath $pdbPath) { Copy-Item -LiteralPath $pdbPath -Destination $installPath -Force }
    if (Test-Path -LiteralPath $nativeDll) { Copy-Item -LiteralPath $nativeDll -Destination $installPath -Force }
    Write-Host "Installed to $installPath. A running game needs a restart."
}
