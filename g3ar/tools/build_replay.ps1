# Build tools\out\g3ar_replay.exe (the g3ar core on the PC) with clang-cl from VS 2022 Build Tools.
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -property installationPath
$out = "$here\out"
New-Item -ItemType Directory -Force $out | Out-Null
$cmd = "`"$vs\VC\Auxiliary\Build\vcvars64.bat`" >nul && clang-cl /nologo /O2 /W3 /D_CRT_SECURE_NO_WARNINGS " +
       "/Fe`"$out\g3ar_replay.exe`" /Fo`"$out\\`" `"$here\g3ar_replay.c`" `"$here\..\src\g3ar_core.c`""
cmd /c $cmd
if ($LASTEXITCODE) { throw "build failed ($LASTEXITCODE)" }
Get-Item "$out\g3ar_replay.exe" | Select-Object FullName, Length
