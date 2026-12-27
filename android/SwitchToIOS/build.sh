#!/usr/bin/env bash
set -euo pipefail

APP_DIR="$(cd "$(dirname "$0")" && pwd)"
SDK="${ANDROID_HOME:-$HOME/Library/Android/sdk}"
BT="$SDK/build-tools/36.1.0"
PLATFORM="$SDK/platforms/android-36/android.jar"
BUILD="$APP_DIR/build"
KEYSTORE="$HOME/.android/debug.keystore"

rm -rf "$BUILD"
mkdir -p "$BUILD/gen" "$BUILD/obj" "$BUILD/dex" "$BUILD/res"

# 1. Compile resources
"$BT/aapt2" compile --dir "$APP_DIR/res" -o "$BUILD/res/compiled.zip"

# 2. Link resources & generate R.java + unsigned base APK
"$BT/aapt2" link \
  -I "$PLATFORM" \
  --manifest "$APP_DIR/AndroidManifest.xml" \
  --java "$BUILD/gen" \
  -o "$BUILD/unsigned.apk" \
  "$BUILD/res/compiled.zip"

# 3. Compile Java sources
javac -source 1.8 -target 1.8 -encoding UTF-8 \
  -classpath "$PLATFORM" \
  -d "$BUILD/obj" \
  "$BUILD/gen/com/hakios/switchios/R.java" \
  "$APP_DIR/src/com/hakios/switchios/MainActivity.java"

# 4. Dex
"$BT/d8" --lib "$PLATFORM" --min-api 29 --output "$BUILD/dex" \
  $(find "$BUILD/obj" -name '*.class' | sort)

# 5. Add classes.dex into APK
(cd "$BUILD/dex" && zip -q "$BUILD/unsigned.apk" classes.dex)

# 6. Align
"$BT/zipalign" -f -p 4 "$BUILD/unsigned.apk" "$BUILD/aligned.apk"

# 7. Sign (create debug keystore if absent)
if [ ! -f "$KEYSTORE" ]; then
  mkdir -p "$(dirname "$KEYSTORE")"
  keytool -genkeypair -v -keystore "$KEYSTORE" -storepass android \
    -alias androiddebugkey -keypass android -keyalg RSA -keysize 2048 \
    -validity 10000 -dname "CN=Android Debug,O=Android,C=US"
fi

"$BT/apksigner" sign \
  --ks "$KEYSTORE" \
  --ks-pass pass:android \
  --key-pass pass:android \
  --ks-key-alias androiddebugkey \
  --out "$APP_DIR/SwitchToIOS.apk" \
  "$BUILD/aligned.apk"

"$BT/apksigner" verify --print-certs "$APP_DIR/SwitchToIOS.apk" | head -n 4
ls -lh "$APP_DIR/SwitchToIOS.apk"
