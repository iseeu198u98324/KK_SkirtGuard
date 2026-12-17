[CmdletBinding()]
param([string]$OutName = 'SkirtGuardNative.dll')
$ErrorActionPreference = 'Stop'
$src = Join-Path $PSScriptRoot 'SkirtGuardNative.cpp'
$outDir = Join-Path (Split-Path $PSScriptRoot -Parent) 'bin'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$outDll = Join-Path $outDir $OutName
$objDir = Join-Path $PSScriptRoot 'obj'
New-Item -ItemType Directory -Force -Path $objDir | Out-Null

$vcvars = $null
$pf86 = [Environment]::GetEnvironmentVariable('ProgramFiles(x86)')
$pf = [Environment]::GetEnvironmentVariable('ProgramFiles')
if ($pf86) {
    $vswhere = Join-Path $pf86 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) {
        $vsPath = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2>$null | Select-Object -First 1
        if ($vsPath) {
            $cand = Join-Path $vsPath 'VC\Auxiliary\Build\vcvars64.bat'
            if (Test-Path -LiteralPath $cand) { $vcvars = $cand }
        }
    }
}
if (-not $vcvars) {
    $candidates = @()
    foreach ($root in @($pf86, $pf)) {
        if (-not $root) { continue }
        foreach ($year in @('2022', '2019')) {
            foreach ($ed in @('BuildTools', 'Community', 'Professional', 'Enterprise')) {
                $candidates += Join-Path $root "Microsoft Visual Studio\$year\$ed\VC\Auxiliary\Build\vcvars64.bat"
            }
        }
    }
    $vcvars = $candidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
}
if (-not $vcvars) { throw 'Could not locate vcvars64.bat for MSVC x64.' }

$cmd = "`"$vcvars`" >nul && cl.exe /nologo /std:c++17 /O2 /Oi /arch:AVX2 /fp:precise /EHsc /MT /W3 /LD /Fo`"$objDir\\`" `"$src`" /Fe`"$outDll`""
cmd.exe /c $cmd
if ($LASTEXITCODE -ne 0) { throw "Native build failed with exit code $LASTEXITCODE" }
Remove-Item -LiteralPath $objDir -Recurse -Force -ErrorAction SilentlyContinue
Get-ChildItem -LiteralPath $outDir -Filter ($OutName -replace '\.dll$','.*') | Where-Object { $_.Extension -in '.exp','.lib' } | Remove-Item -Force -ErrorAction SilentlyContinue
Write-Host "Built $outDll ($((Get-Item $outDll).Length) bytes)"
