#!/usr/bin/env bash
# Build with stock Android SDK tools, the pinned Google ARCore AAR and a debug certificate.
set -euo pipefail
cd "$(dirname "$0")"
sdk="${ANDROID_HOME:-$HOME/Android/Sdk}"
bt="$sdk/build-tools/${BUILD_TOOLS:-35.0.0}"
jar="$sdk/platforms/android-35/android.jar"
key="${PATROL_KEYSTORE:-$HOME/.android/debug.keystore}"
if [[ ! -f "$key" ]]; then
    mkdir -p "$(dirname "$key")"
    keytool -genkeypair -keystore "$key" -storepass android -keypass android \
        -alias androiddebugkey -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=Android Debug"
fi
mkdir -p build/classes build/dex build/arcore ../dist
arcore_version=1.57.0
arcore_aar="build/arcore-$arcore_version.aar"
arcore_sha256=df53bb8ea8e3a9f32e256b91909959d60b2e4c60d8fcc56b905b4c3e926f5c72
if ! sha256sum --check --status <<< "$arcore_sha256  $arcore_aar" 2>/dev/null; then
    curl -fLsS --retry 2 --max-time 90 \
        "https://dl.google.com/dl/android/maven2/com/google/ar/core/$arcore_version/core-$arcore_version.aar" \
        -o "$arcore_aar.download"
    sha256sum --check --status <<< "$arcore_sha256  $arcore_aar.download"
    mv "$arcore_aar.download" "$arcore_aar"
fi
unzip -oq "$arcore_aar" 'classes.jar' 'res/*' -d build/arcore
"$bt/aapt" package -f -A assets -S res -S build/arcore/res --auto-add-overlay -M AndroidManifest.xml -I "$jar" -F build/base.apk
javac --release 8 -encoding UTF-8 -cp "$jar:build/arcore/classes.jar" -d build/classes src/org/embeddedcars/patrol/*.java ../../voice/android/AudioRequest.java ../../sonar_mapping/java/Mapping.java
jar cf build/classes.jar -C build/classes .
"$bt/d8" --lib "$jar" --min-api 24 --output build/dex build/classes.jar build/arcore/classes.jar
(cd build/dex && "$bt/aapt" add ../base.apk classes.dex)
python3 - "$arcore_aar" <<'APK'
from sys import argv
from zipfile import ZipFile, ZIP_STORED

with ZipFile(argv[1]) as arcore, ZipFile("build/base.apk", "a") as apk:
    for name in arcore.namelist():
        if name.startswith("jni/") and name.endswith(".so"):
            apk.writestr("lib/" + name[4:], arcore.read(name), compress_type=ZIP_STORED)
APK
"$bt/zipalign" -f -P 16 4 build/base.apk build/aligned.apk
"$bt/apksigner" sign --ks "$key" --ks-pass pass:android --ks-key-alias androiddebugkey \
    --v4-signing-enabled true --out ../dist/patrol-debug.apk build/aligned.apk
"$bt/apksigner" verify ../dist/patrol-debug.apk
