#!/usr/bin/env bash
# Builds NexusEngine.app for a real iPhone (arm64, Release, NO code signing) and packs it as an UNSIGNED NexusEngine.ipa.
# Needs macOS + Xcode + XcodeGen (brew install xcodegen). Cannot run on Linux/Windows. This IPA is the input for SideInstaller
# ("Custom .ipa"), which signs it on the device with the user's own Apple ID.
# Usage: tools/ios/build_unsigned_ipa.sh [output_dir]   Env: NEXUS_SCHEME (NexusEngine = demo app (default) | NexusEditor = Stage 5 editor), NEXUS_BUNDLE_ID (default com.nexus.engine; the editor gets <id>.editor), MARKETING_VERSION, BUILD_NUMBER
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; OUT="${1:-$ROOT/build-ipa}"; mkdir -p "$OUT"
SCHEME="${NEXUS_SCHEME:-NexusEngine}"; BUNDLE_ID="${NEXUS_BUNDLE_ID:-com.nexus.engine}"; VERSION="${MARKETING_VERSION:-1.0.0}"; BUILD="${BUILD_NUMBER:-1}"
[ "$(uname)" = "Darwin" ] || { echo "error: iOS builds need macOS + Xcode (this is $(uname))" >&2; exit 2; }
command -v xcodegen >/dev/null || { echo "error: xcodegen not found (brew install xcodegen)" >&2; exit 2; }
( cd "$ROOT/platform/ios" && xcodegen generate )
xcodebuild -project "$ROOT/platform/ios/NexusEngine.xcodeproj" -scheme "$SCHEME" -configuration Release \
  -sdk iphoneos -destination 'generic/platform=iOS' -derivedDataPath "$OUT/derived" \
  NEXUS_BUNDLE_ID="$BUNDLE_ID" MARKETING_VERSION="$VERSION" CURRENT_PROJECT_VERSION="$BUILD" \
  CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO CODE_SIGN_IDENTITY="" build
APP="$OUT/derived/Build/Products/Release-iphoneos/$SCHEME.app"
[ -d "$APP" ] || { echo "error: $APP was not produced" >&2; exit 1; }
rm -rf "$OUT/Payload" "$OUT/$SCHEME.ipa"; mkdir -p "$OUT/Payload"; cp -R "$APP" "$OUT/Payload/"
( cd "$OUT" && zip -qry "$SCHEME.ipa" Payload )
# sanity checks on what was really produced (not on what we hope for)
lipo -archs "$APP/$SCHEME" | grep -q arm64 || { echo "error: binary is not arm64" >&2; exit 1; }
[ -f "$APP/Info.plist" ] && /usr/libexec/PlistBuddy -c "Print :CFBundleIdentifier" "$APP/Info.plist"
if codesign -dv "$APP" >/dev/null 2>&1; then echo "note: bundle carries a signature"; else echo "IPA is UNSIGNED (expected)"; fi
( cd "$OUT" && shasum -a 256 "$SCHEME.ipa" | tee "$SCHEME.ipa.sha256" )
echo "created $OUT/$SCHEME.ipa"
