# Builds and runs the host-side flight-math tests with MSVC (Visual Studio "Desktop development with C++").
$ErrorActionPreference = 'Stop'
$vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -property installationPath
$vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
$src = Join-Path $PSScriptRoot '..\Core\Src'
$inc = Join-Path $PSScriptRoot '..\Core\Inc'
$out = Join-Path $PSScriptRoot 'build'
New-Item -ItemType Directory -Force $out | Out-Null
$cmd = "`"$vcvars`" >nul && cl /nologo /O2 /W3 /fp:fast /I`"$inc`" /Fo`"$out\\`" /Fe`"$out\sim_test.exe`" " +
       "`"$PSScriptRoot\sim_test.c`" `"$src\ahrs.c`" `"$src\control.c`" `"$src\filters.c`""
cmd /c $cmd
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& "$out\sim_test.exe"
exit $LASTEXITCODE
