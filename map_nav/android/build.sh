#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
sdk="${ANDROID_HOME:-$HOME/Android/Sdk}"
bt="$sdk/build-tools/${BUILD_TOOLS:-35.0.0}"
platform="$sdk/platforms/android-35/android.jar"
for file in "$bt/aapt" "$bt/d8" "$bt/apksigner" "$platform"; do test -f "$file" || { echo "Missing Android SDK file: $file" >&2; exit 1; }; done
key="${MAP_NAV_KEYSTORE:-$HOME/.android/debug.keystore}"
if [[ ! -f "$key" ]]; then
 mkdir -p "$(dirname "$key")"
 keytool -genkeypair -keystore "$key" -storepass android -keypass android -alias androiddebugkey -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=Map Nav Debug"
fi
mkdir -p build/classes build/dex ../build
"$bt/aapt" package -f -M AndroidManifest.xml -I "$platform" -F build/base.apk
javac --release 8 -Xlint:-options -encoding UTF-8 -cp "$platform" -d build/classes ../host/*.java src/org/embeddedcars/mapnav/*.java
jar cf build/classes.jar -C build/classes .
"$bt/d8" --lib "$platform" --min-api 24 --output build/dex build/classes.jar
(cd build/dex && "$bt/aapt" add ../base.apk classes.dex)
"$bt/zipalign" -f 4 build/base.apk build/aligned.apk
"$bt/apksigner" sign --ks "$key" --ks-pass pass:android --ks-key-alias androiddebugkey --v4-signing-enabled false --out ../build/map-nav-debug.apk build/aligned.apk
"$bt/apksigner" verify ../build/map-nav-debug.apk
