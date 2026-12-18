[CmdletBinding()]
param(
    # Koikatsu Sunshine install folder (holds KoikatsuSunshine_Data, CharaStudio_Data, and BepInEx).
    [string]$GameRoot = $env:KKS_ROOT,
    # Copy the built DLLs into <GameRoot>\BepInEx\plugins\KKS_SkirtGuard.
    [switch]$Install,
    # Also write a .pdb. Debug builds record local build paths in the DLL; do not ship them.
    [switch]$DebugSymbols,
    # KKS_SkirtGuard.DevN gives a unique assembly name for live reloading during development.
    [string]$AssemblyName = 'KKS_SkirtGuard'
)
$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrEmpty($GameRoot)) { throw 'Pass -GameRoot <Koikatsu Sunshine folder> or set the KKS_ROOT environment variable.' }
$managedPath = Join-Path $GameRoot 'KoikatsuSunshine_Data\Managed'
if (!(Test-Path -LiteralPath $managedPath)) {
    $managedPath = Join-Path $GameRoot 'CharaStudio_Data\Managed'
}
$root = Split-Path $PSScriptRoot -Parent
$outputPath = Join-Path $root 'bin'
New-Item -ItemType Directory -Force -Path $outputPath | Out-Null

$managedDlls = @(
    'mscorlib.dll',
    'netstandard.dll',
    'System.dll',
    'System.Core.dll',
    'System.Xml.dll',
    'UnityEngine.dll',
    'UnityEngine.CoreModule.dll',
    'UnityEngine.IMGUIModule.dll',
    'UnityEngine.InputLegacyModule.dll',
    'UnityEngine.AnimationModule.dll',
    'UnityEngine.TextRenderingModule.dll',
    'UnityEngine.UI.dll',
    'Assembly-CSharp.dll',
    'Assembly-CSharp-firstpass.dll'
)
$references = $managedDlls | ForEach-Object { Join-Path $managedPath $_ }
$references += @(
    (Join-Path $GameRoot 'BepInEx\core\BepInEx.dll'),
    (Join-Path $GameRoot 'BepInEx\core\0Harmony.dll'),
    (Join-Path $GameRoot 'BepInEx\plugins\KKSAPI.dll'),
    (Join-Path $GameRoot 'BepInEx\plugins\KKS_BepisPlugins\KKS_ExtensibleSaveFormat.dll')
)
foreach ($referencePath in $references) {
    if (!(Test-Path -LiteralPath $referencePath)) { throw "Missing reference: $referencePath" }
}
if ($AssemblyName -notmatch '^KKS_SkirtGuard(\.Dev[0-9]+)?$') { throw 'Invalid assembly name.' }
if ($Install -and $AssemblyName -ne 'KKS_SkirtGuard') { throw 'Do not install development assemblies.' }

$cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (!(Test-Path -LiteralPath $cscPath)) { $cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe' }

$dllPath = Join-Path $outputPath ($AssemblyName + '.dll')
$pdbPath = Join-Path $outputPath ($AssemblyName + '.pdb')
if (Test-Path -LiteralPath $pdbPath) { Remove-Item -LiteralPath $pdbPath }

$compileArgs = @(
    '/nologo',
    '/target:library',
    '/langversion:5',
    '/nostdlib+',
    '/noconfig',
    '/unsafe+',
    '/optimize+',
    '/define:KKS',
    ('/out:' + $dllPath)
)
if ($DebugSymbols) { $compileArgs += '/debug:full' } else { $compileArgs += '/debug-' }
$compileArgs += $references | ForEach-Object { '/r:' + $_ }
$compileArgs += Get-ChildItem -LiteralPath (Join-Path $root 'src') -Recurse -Filter '*.cs' | ForEach-Object FullName

& $cscPath @compileArgs
if ($LASTEXITCODE -ne 0) { throw 'KKS plugin compilation failed. No game files changed.' }
Write-Host "Built bin\$AssemblyName.dll"

$nativeScript = Join-Path $root 'native\build_native.ps1'
$nativeDll = Join-Path $outputPath 'SkirtGuardNative.dll'
if ($AssemblyName -eq 'KKS_SkirtGuard' -and (Test-Path -LiteralPath $nativeScript)) {
    try { & $nativeScript -OutName 'SkirtGuardNative.dll' }
    catch { Write-Warning "Native AVX2 accelerator build skipped ($($_.Exception.Message)); plugin will use C# fallback." }
}

if ($Install) {
    $installPath = Join-Path $GameRoot 'BepInEx\plugins\KKS_SkirtGuard'
    New-Item -ItemType Directory -Force -Path $installPath | Out-Null
    Copy-Item -LiteralPath $dllPath -Destination $installPath -Force
    if (Test-Path -LiteralPath $pdbPath) { Copy-Item -LiteralPath $pdbPath -Destination $installPath -Force }
    if (Test-Path -LiteralPath $nativeDll) { Copy-Item -LiteralPath $nativeDll -Destination $installPath -Force }
    Write-Host "Installed to $installPath. A running game needs a restart."
}
