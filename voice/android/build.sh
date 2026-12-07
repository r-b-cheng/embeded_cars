#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
sdk=${ANDROID_HOME:?Set ANDROID_HOME to the Android SDK directory}
bt="$sdk/build-tools/${BUILD_TOOLS:-35.0.0}"
android="$sdk/platforms/android-35/android.jar"
# Linux SDK tools, with distro equivalents when the SDK contains only Windows launchers.
aapt="${AAPT2:-$bt/aapt2}"; [[ -x "$aapt" ]] || aapt=aapt2
align="$bt/zipalign"; [[ -x "$align" ]] || align=zipalign
sign="$bt/apksigner"; [[ -x "$sign" ]] || sign=apksigner
build=build/android
mkdir -p "$build/classes" "$build/dex" dist
"$aapt" link --manifest android/AndroidManifest.xml -I "$android" -o "$build/base.apk"
javac --release 8 -encoding UTF-8 -cp "$android" -d "$build/classes" android/*.java
jar cf "$build/app.jar" -C "$build/classes" .
java -cp "$bt/lib/d8.jar" com.android.tools.r8.D8 --min-api 24 --lib "$android" --output "$build/dex" "$build/app.jar"
(cd "$build/dex" && zip -q -j ../base.apk classes.dex)
"$align" -f 4 "$build/base.apk" "$build/aligned.apk"
key="${VOICE_KEYSTORE:-$build/debug.keystore}"
if [[ ! -e "$key" ]]; then
    keytool -genkeypair -keystore "$key" -storepass android -keypass android -alias androiddebugkey \
      -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=Voice Debug" >/dev/null
fi
"$sign" sign --v4-signing-enabled false --ks "$key" --ks-pass pass:android --key-pass pass:android --out dist/car-voice.apk "$build/aligned.apk"
"$sign" verify dist/car-voice.apk
