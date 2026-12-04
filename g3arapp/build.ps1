# Build the G3AR APK with the Android SDK command-line tools only (no Gradle).
# aapt2 (manifest + assets) -> javac -> d8 (dex) -> add dex to apk -> zipalign -> apksigner.
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$sdk = "$env:LOCALAPPDATA\Android\Sdk"
$bt = (Get-ChildItem "$sdk\build-tools" -Directory | Sort-Object { [version]$_.Name } -Descending | Select-Object -First 1).FullName
$jar = "$sdk\platforms\android-34\android.jar"
$o = "$here\out"
Remove-Item -Recurse -Force $o -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force "$o\res", "$o\gen", "$o\classes", "$o\dex" | Out-Null

function Run($exe) {
    # flatten: array arguments (file lists) become separate command-line arguments
    $flat = foreach ($a in $args) { $a }
    & $exe @flat
    if ($LASTEXITCODE) { throw "$exe failed ($LASTEXITCODE)" }
}

# bundle the goggles side (g3ar, g3ar.sh, g3arhook.so, g3cap; rebuilt by ..\g3ar\build.ps1) as APK assets
& "$here\..\g3ar\build.ps1" | Out-Null
Remove-Item -Recurse -Force "$here\assets" -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force "$here\assets" | Out-Null
foreach ($f in 'g3ar', 'g3ar.sh', 'g3arhook.so', 'g3cap') { Copy-Item "$here\..\g3ar\out\$f" "$here\assets\" -Force }

Run "$bt\aapt2.exe" link -I $jar --manifest "$here\AndroidManifest.xml" `
    --java "$o\gen" -o "$o\base.apk" --min-sdk-version 26 --target-sdk-version 33 -A "$here\assets"
$src = @(Get-ChildItem "$here\src", "$o\gen" -Recurse -Filter *.java | ForEach-Object FullName)
Run javac -encoding UTF-8 -source 11 -target 11 -classpath $jar -d "$o\classes" $src
$classes = @(Get-ChildItem "$o\classes" -Recurse -Filter *.class | ForEach-Object FullName)
Run "$bt\d8.bat" --release --min-api 26 --lib $jar --output "$o\dex" $classes

# add classes.dex at the root of the apk
python -c "import zipfile,sys; z=zipfile.ZipFile(sys.argv[1],'a'); z.write(sys.argv[2],'classes.dex'); z.close()" "$o\base.apk" "$o\dex\classes.dex"
Run "$bt\zipalign.exe" -f -p 4 "$o\base.apk" "$o\aligned.apk"

$ks = "$here\debug.keystore"
if (-not (Test-Path $ks)) {
    Run keytool -genkeypair -keystore $ks -storepass android -keypass android -alias g3ar `
        -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=g3ar debug"
}
Run "$bt\apksigner.bat" sign --ks $ks --ks-pass pass:android --key-pass pass:android `
    --out "$o\g3ar.apk" "$o\aligned.apk"
Get-Item "$o\g3ar.apk" | Select-Object FullName, Length
