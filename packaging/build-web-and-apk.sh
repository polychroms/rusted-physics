#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

export PATH="$HOME/.cargo/bin:$PATH"
VERSION="$(grep -m1 '^version = ' Cargo.toml | sed 's/version = "\(.*\)"/\1/')"
SDK="${ANDROID_SDK_ROOT:-${ANDROID_HOME:-$HOME/Android/Sdk}}"
if [[ -n "${ANDROID_BUILD_TOOLS:-}" ]]; then
  BUILD_TOOLS="$ANDROID_BUILD_TOOLS"
elif [[ -d "$SDK/build-tools/36.0.0" ]]; then
  BUILD_TOOLS="$SDK/build-tools/36.0.0"
else
  BUILD_TOOLS="$(ls -d "$SDK/build-tools"/* 2>/dev/null | sort -V | tail -n 1 || true)"
fi
ANDROID_JAR="$SDK/platforms/android-34/android.jar"
if [[ -z "${JAVA_BIN:-}" ]]; then
  if [[ -x "/opt/android-studio/jbr/bin/javac" ]]; then
    JAVA_BIN="/opt/android-studio/jbr/bin"
  else
    JAVA_BIN="$(dirname "$(command -v javac)")"
  fi
fi
JAVAC="${JAVAC:-$JAVA_BIN/javac}"
KEYTOOL="${KEYTOOL:-$JAVA_BIN/keytool}"
export PATH="$JAVA_BIN:$PATH"

if [[ -z "$BUILD_TOOLS" || ! -x "$BUILD_TOOLS/aapt2" ]]; then
  echo "Android build-tools missing under $SDK/build-tools" >&2
  exit 1
fi
if [[ ! -f "$ANDROID_JAR" ]]; then
  echo "Android platform android-34 missing at $ANDROID_JAR" >&2
  exit 1
fi

WEB_OUT="$ROOT/dist/web"
APK_WORK="$ROOT/target/android-build"
APK_OUT="$ROOT/dist/Rusted_Physics-${VERSION}-universal.apk"
KEYSTORE="${ANDROID_KEYSTORE:-$HOME/.android/rusted-physics-release.jks}"
KEY_ALIAS="${ANDROID_KEY_ALIAS:-rustedphysics}"
KEY_PASS="${ANDROID_KEY_PASS:-rustedphysics2026}"

echo "==> Building Rusted Physics v${VERSION} WebAssembly (wasm32-unknown-unknown)..."
cargo build --lib --target wasm32-unknown-unknown --release --config 'profile.release.strip=false'

echo "==> Generating JS/WASM bundle with wasm-bindgen..."
rm -rf "$WEB_OUT"
mkdir -p "$WEB_OUT/pkg" "$WEB_OUT/downloads"
wasm-bindgen \
  --target web \
  --no-typescript \
  --out-dir "$WEB_OUT/pkg" \
  "$ROOT/target/wasm32-unknown-unknown/release/rusted_physics.wasm"

cp "$ROOT/web/index.html" "$WEB_OUT/index.html"
cp "$ROOT/web/studio.html" "$WEB_OUT/studio.html"
cp "$ROOT/web/server.py" "$WEB_OUT/server.py"
chmod +x "$WEB_OUT/server.py"
cp "$ROOT/assets/rusted-physics.png" "$WEB_OUT/rusted-physics.png"
cp "$ROOT/assets/rusted-physics.svg" "$WEB_OUT/rusted-physics.svg"

echo "==> Preparing Android APK resources & mipmap icons..."
rm -rf "$APK_WORK"
mkdir -p "$APK_WORK/res" "$APK_WORK/gen" "$APK_WORK/obj" "$APK_WORK/dex" "$APK_WORK/assets/web/pkg"
cp -r "$ROOT/android/res/." "$APK_WORK/res/"
cp "$WEB_OUT/studio.html" "$APK_WORK/assets/web/studio.html"
cp "$WEB_OUT/rusted-physics.png" "$APK_WORK/assets/web/rusted-physics.png"
cp "$WEB_OUT/pkg/rusted_physics.js" "$APK_WORK/assets/web/pkg/rusted_physics.js"
cp "$WEB_OUT/pkg/rusted_physics_bg.wasm" "$APK_WORK/assets/web/pkg/rusted_physics_bg.wasm"

python3 - "$ROOT/assets/rusted-physics.png" "$APK_WORK/res" <<'PY'
import os, sys
from PIL import Image

src = Image.open(sys.argv[1]).convert("RGBA")
res_dir = sys.argv[2]
resample = Image.Resampling.LANCZOS if hasattr(Image, "Resampling") else Image.LANCZOS
for bucket, size in [("mdpi", 48), ("hdpi", 72), ("xhdpi", 96), ("xxhdpi", 144), ("xxxhdpi", 192)]:
    out_dir = os.path.join(res_dir, f"mipmap-{bucket}")
    os.makedirs(out_dir, exist_ok=True)
    src.resize((size, size), resample).save(os.path.join(out_dir, "ic_launcher.png"))
PY

echo "==> Compiling Android resources with aapt2..."
"$BUILD_TOOLS/aapt2" compile --dir "$APK_WORK/res" -o "$APK_WORK/res.zip"
"$BUILD_TOOLS/aapt2" link \
  -I "$ANDROID_JAR" \
  --manifest "$ROOT/android/AndroidManifest.xml" \
  --version-name "$VERSION" \
  -A "$APK_WORK/assets" \
  --java "$APK_WORK/gen" \
  -o "$APK_WORK/unsigned.apk" \
  "$APK_WORK/res.zip"

echo "==> Compiling Java sources and dexing..."
JAVA_FILES=("$APK_WORK/gen/com/polychroms/rustedphysics/R.java")
while IFS= read -r -d '' jf; do
  JAVA_FILES+=("$jf")
done < <(find "$ROOT/android/src" -name '*.java' -print0)

"$JAVAC" \
  --release 8 \
  -classpath "$ANDROID_JAR" \
  -d "$APK_WORK/obj" \
  "${JAVA_FILES[@]}"

CLASS_FILES=()
while IFS= read -r -d '' f; do
  CLASS_FILES+=("$f")
done < <(find "$APK_WORK/obj" -name '*.class' -print0)

"$BUILD_TOOLS/d8" \
  --min-api 24 \
  --lib "$ANDROID_JAR" \
  --output "$APK_WORK/dex" \
  "${CLASS_FILES[@]}"

python3 - "$APK_WORK/unsigned.apk" "$APK_WORK/dex/classes.dex" <<'PY'
import sys, zipfile
with zipfile.ZipFile(sys.argv[1], "a", compression=zipfile.ZIP_DEFLATED) as zf:
    zf.write(sys.argv[2], "classes.dex")
PY

echo "==> Aligning and signing APK..."
"$BUILD_TOOLS/zipalign" -p -f 4 "$APK_WORK/unsigned.apk" "$APK_WORK/aligned.apk"

if [[ ! -f "$KEYSTORE" ]]; then
  mkdir -p "$(dirname "$KEYSTORE")"
  "$KEYTOOL" -genkeypair \
    -v \
    -keystore "$KEYSTORE" \
    -storepass "$KEY_PASS" \
    -keypass "$KEY_PASS" \
    -alias "$KEY_ALIAS" \
    -keyalg RSA \
    -keysize 2048 \
    -validity 10000 \
    -dname "CN=PolyChroms, OU=RustedPhysics, O=PolyChroms, L=Studio, S=Physics, C=RO"
fi

"$BUILD_TOOLS/apksigner" sign \
  --ks "$KEYSTORE" \
  --ks-key-alias "$KEY_ALIAS" \
  --ks-pass "pass:$KEY_PASS" \
  --key-pass "pass:$KEY_PASS" \
  --out "$APK_OUT" \
  "$APK_WORK/aligned.apk"

echo "==> Verifying APK signature and manifest..."
"$BUILD_TOOLS/apksigner" verify --verbose "$APK_OUT"
BADGING="$("$BUILD_TOOLS/aapt2" dump badging "$APK_OUT")"
printf '%s\n' "$BADGING" | head -n 15

cp "$APK_OUT" "$WEB_OUT/downloads/$(basename "$APK_OUT")"
if [[ -f "$ROOT/dist/Rusted_Physics-${VERSION}-x86_64.AppImage" ]]; then
  cp "$ROOT/dist/Rusted_Physics-${VERSION}-x86_64.AppImage" "$WEB_OUT/downloads/"
fi

echo "==> Built:"
ls -lh "$APK_OUT" "$WEB_OUT/pkg/rusted_physics_bg.wasm"
