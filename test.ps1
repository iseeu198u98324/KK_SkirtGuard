$ErrorActionPreference = 'Stop'
# The numerical tests compile only src\Core, so they need no game files.
$cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (!(Test-Path -LiteralPath $cscPath)) { $cscPath = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe' }
$testOutput = Join-Path $PSScriptRoot 'bin\tests'
New-Item -ItemType Directory -Force -Path $testOutput | Out-Null
$testSources = @(Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'src\Core') -Filter '*.cs' | ForEach-Object FullName)
$testSources += @(Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'tests') -Filter '*.cs' | ForEach-Object FullName)
$testExe = Join-Path $testOutput 'SkirtGuard.Tests.exe'
& $cscPath /nologo /target:exe /langversion:5 /optimize+ /debug- "/out:$testExe" @testSources
if ($LASTEXITCODE -ne 0) { throw 'Test compilation failed.' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw 'Numerical tests failed.' }
