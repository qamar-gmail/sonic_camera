#!/usr/bin/env bash
# Builds android/SonicCam64.apk with a local SDK (build-tools 34.0.0, platform 34, NDK r27) and a JDK.
# Override locations with ANDROID_HOME / ANDROID_NDK_HOME.
set -euo pipefail

APP="$(cd "$(dirname "$0")" && pwd)"
SDK="${ANDROID_HOME:-$HOME/Android/Sdk}"
NDK_HOME="${ANDROID_NDK_HOME:-$SDK/ndk/27.3.13750724}"
[ -d "$NDK_HOME" ] || { echo "ERROR: no NDK at $NDK_HOME (set ANDROID_NDK_HOME)" >&2; exit 1; }
[ -d "$SDK/build-tools/34.0.0" ] || { echo "ERROR: no build-tools 34.0.0 in $SDK (set ANDROID_HOME)" >&2; exit 1; }

BT="$SDK/build-tools/34.0.0"
PLATFORM="$SDK/platforms/android-34/android.jar"
NDK="$NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin"
BUILD="$APP/build"
rm -rf "$BUILD"
mkdir -p "$BUILD/gen" "$BUILD/obj" "$BUILD/dex" "$BUILD/lib/arm64-v8a" "$BUILD/lib/armeabi-v7a"

echo "1) Compiling native C11 DSP + UVC library (arm64-v8a & armeabi-v7a)..."
"$NDK/aarch64-linux-android26-clang" -O3 -ffast-math -shared -fPIC \
    "$APP/jni/soniccam_native.c" -llog -lm -o "$BUILD/lib/arm64-v8a/libsoniccam_native.so"
"$NDK/armv7a-linux-androideabi26-clang" -O3 -ffast-math -mfpu=neon -shared -fPIC \
    "$APP/jni/soniccam_native.c" -llog -lm -o "$BUILD/lib/armeabi-v7a/libsoniccam_native.so"

echo "2) Compiling resources with aapt2..."
"$BT/aapt2" compile --dir "$APP/res" -o "$BUILD/res.zip"
"$BT/aapt2" link -o "$BUILD/base.apk" \
    -I "$PLATFORM" \
    --manifest "$APP/AndroidManifest.xml" \
    --java "$BUILD/gen" \
    "$BUILD/res.zip"

echo "3) Compiling Java sources..."
javac --release 8 -classpath "$PLATFORM" -d "$BUILD/obj" \
    $(find "$APP/src" "$BUILD/gen" -name "*.java")

echo "4) Converting classes to DEX with d8..."
jar cf "$BUILD/classes.jar" -C "$BUILD/obj" .
"$BT/d8" --release --lib "$PLATFORM" --min-api 26 --output "$BUILD/dex" "$BUILD/classes.jar"

echo "5) Packaging classes.dex + page-aligned uncompressed native .so libs into APK..."
cp "$BUILD/base.apk" "$BUILD/unsigned.apk"
(cd "$BUILD/dex" && zip -q -u "$BUILD/unsigned.apk" classes.dex)
(cd "$BUILD" && zip -q -0 -u "$BUILD/unsigned.apk" lib/arm64-v8a/libsoniccam_native.so lib/armeabi-v7a/libsoniccam_native.so)

echo "6) Zipalign + APK v2/v3 signing..."
"$BT/zipalign" -f -p 4 "$BUILD/unsigned.apk" "$BUILD/aligned.apk"
if [ ! -f "$APP/debug.keystore" ]; then
    keytool -genkeypair -v -keystore "$APP/debug.keystore" \
        -storepass android -alias soniccam -keypass android \
        -keyalg RSA -keysize 2048 -validity 10000 \
        -dname "CN=SonicCam-64,OU=Hardware,O=SonicCam,L=Lab,ST=CA,C=US" >/dev/null 2>&1
fi
"$BT/apksigner" sign --ks "$APP/debug.keystore" --ks-pass pass:android \
    --key-pass pass:android --out "$APP/SonicCam64.apk" "$BUILD/aligned.apk"
"$BT/apksigner" verify --print-certs "$APP/SonicCam64.apk"
ls -lh "$APP/SonicCam64.apk"
