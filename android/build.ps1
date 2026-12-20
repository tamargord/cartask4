$ErrorActionPreference = "Stop"
function Check-BuildStep { if ($LASTEXITCODE -ne 0) { throw "Android build failed" } }
$tools = "output/android/android-15"
$platform = "output/android/android-35/android.jar"
$outDir = "output/android/build"
New-Item -ItemType Directory -Force "$outDir/classes" | Out-Null
javac --release 8 -classpath $platform -d "$outDir/classes" android/MainActivity.java android/Discovery.java
Check-BuildStep
jar cf "$outDir/app.jar" -C "$outDir/classes" .
Check-BuildStep
java -cp "$tools/lib/d8.jar" com.android.tools.r8.D8 --min-api 26 --lib $platform --output $outDir "$outDir/app.jar"
Check-BuildStep
& "$tools/aapt2.exe" compile android\res\drawable\apex.xml -o $outDir
Check-BuildStep
& "$tools/aapt2.exe" link --manifest android/AndroidManifest.xml -I $platform -o "$outDir/app.apk" "$outDir/drawable_apex.xml.flat"
Check-BuildStep
jar uf "$outDir/app.apk" -C $outDir classes.dex
Check-BuildStep
& "$tools/zipalign.exe" -f 4 "$outDir/app.apk" "$outDir/aligned.apk"
Check-BuildStep
java -jar "$tools/lib/apksigner.jar" sign --ks "$env:USERPROFILE/.apex-rc/apex.p12" --ks-pass env:APEX_STORE_PASS --out android/APEX-RC.apk "$outDir/aligned.apk"
Check-BuildStep
java -jar "$tools/lib/apksigner.jar" verify --verbose android/APEX-RC.apk
Check-BuildStep
