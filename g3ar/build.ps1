# Build the g3ar binaries for the Goggles 3 (arm64, API 28). Links DJI's own libs from ..\g3view\g3libs.
#   out\g3ar_probe   plane-6 overlay spike (a test square)
#   out\g3ar         AR renderer: gates, lap timer, ghost, centipede (g3ar.c + g3ar_core.c)
#   out\g3arhook.so  telemetry tap, LD_PRELOAD into dji_glasses
#   out\g3ar.sh      launcher that always restores DJI's services
$ErrorActionPreference = 'Stop'
$ndk = Get-ChildItem "$env:LOCALAPPDATA\Android\Sdk\ndk" -Directory | Sort-Object Name -Descending | Select-Object -First 1
$cc = Join-Path $ndk.FullName 'toolchains\llvm\prebuilt\windows-x86_64\bin\aarch64-linux-android28-clang.cmd'
$here = $PSScriptRoot
$libs = "$here\..\g3view\g3libs"
New-Item -ItemType Directory -Force "$here\out" | Out-Null
foreach ($b in 'g3ar_probe', 'g3ar') {
    $extra = if ($b -eq 'g3ar') { "$here\src\g3ar_core.c" } else { @() }
    & $cc -O2 -Wall -std=c11 -D_GNU_SOURCE -o "$here\out\$b" "$here\src\$b.c" $extra `
        "$libs\libduml_hal.so" "$libs\libduml_fb.so" -lm "-Wl,--allow-shlib-undefined"
    if ($LASTEXITCODE) { throw "build $b failed ($LASTEXITCODE)" }
}
& $cc -O2 -Wall -std=c11 -D_GNU_SOURCE -shared -fPIC -o "$here\out\g3arhook.so" "$here\src\g3arhook.c" -ldl
if ($LASTEXITCODE) { throw "build g3arhook failed ($LASTEXITCODE)" }
# live view grabber for the G3AR app (static libjpeg-turbo from ..\g3view\jpeg)
& $cc -O2 -s -Wall -std=c11 -D_GNU_SOURCE "-I$here\..\g3view\jpeg\include" -o "$here\out\g3cap" "$here\src\g3cap.c" `
    "$here\..\g3view\jpeg\lib\libturbojpeg.a"
if ($LASTEXITCODE) { throw "build g3cap failed ($LASTEXITCODE)" }
$t = [IO.File]::ReadAllText("$here\src\g3ar.sh").Replace("`r`n", "`n")
[IO.File]::WriteAllText("$here\out\g3ar.sh", $t)
Get-Item "$here\out\*" | Select-Object Name, Length
