#!/usr/bin/env bash
# OPTIONAL: archive + sign + export NexusEngine.ipa with YOUR OWN Apple certificate and provisioning profile (never stored in the repo).
# SideInstaller does NOT need this: it re-signs an unsigned IPA with your Apple ID on the device. Use this only for ad-hoc / development
# distribution with a paid Apple Developer account (or a development cert+profile that includes your iPhone UDID).
# Required env (GitHub Secrets in CI):
#   IOS_CERT_P12_BASE64        base64 of the .p12 (certificate + private key)
#   IOS_CERT_PASSWORD          password of that .p12
#   IOS_PROVISION_PROFILE_BASE64  base64 of the .mobileprovision
#   IOS_TEAM_ID                10-character Apple Team ID
#   IOS_BUNDLE_ID              bundle id the profile was created for
# Optional: IOS_EXPORT_METHOD (development | ad-hoc | release-testing ; default development)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; OUT="${1:-$ROOT/build-signed}"; mkdir -p "$OUT"
[ "$(uname)" = "Darwin" ] || { echo "error: needs macOS" >&2; exit 2; }
for v in IOS_CERT_P12_BASE64 IOS_CERT_PASSWORD IOS_PROVISION_PROFILE_BASE64 IOS_TEAM_ID IOS_BUNDLE_ID; do
  [ -n "${!v:-}" ] || { echo "error: missing $v (see docs/IPA_AND_SIDEINSTALLER.md)" >&2; exit 3; }; done
METHOD="${IOS_EXPORT_METHOD:-development}"
KC="$OUT/nexus.keychain-db"; KCPW="$(uuidgen)"
echo "$IOS_CERT_P12_BASE64" | base64 --decode > "$OUT/cert.p12"; echo "$IOS_PROVISION_PROFILE_BASE64" | base64 --decode > "$OUT/profile.mobileprovision"
security create-keychain -p "$KCPW" "$KC"; security set-keychain-settings -lut 21600 "$KC"; security unlock-keychain -p "$KCPW" "$KC"
security import "$OUT/cert.p12" -P "$IOS_CERT_PASSWORD" -A -t cert -f pkcs12 -k "$KC"
security set-key-partition-list -S apple-tool:,apple: -k "$KCPW" "$KC" >/dev/null
security list-keychains -d user -s "$KC" $(security list-keychains -d user | tr -d '"')
PROFILE_UUID="$(/usr/libexec/PlistBuddy -c 'Print :UUID' /dev/stdin <<<"$(security cms -D -i "$OUT/profile.mobileprovision")")"
PROFILE_NAME="$(/usr/libexec/PlistBuddy -c 'Print :Name' /dev/stdin <<<"$(security cms -D -i "$OUT/profile.mobileprovision")")"
mkdir -p "$HOME/Library/MobileDevice/Provisioning Profiles"; cp "$OUT/profile.mobileprovision" "$HOME/Library/MobileDevice/Provisioning Profiles/$PROFILE_UUID.mobileprovision"
( cd "$ROOT/platform/ios" && xcodegen generate )
xcodebuild -project "$ROOT/platform/ios/NexusEngine.xcodeproj" -scheme NexusEngine -configuration Release -sdk iphoneos \
  -destination 'generic/platform=iOS' -archivePath "$OUT/NexusEngine.xcarchive" archive \
  NEXUS_BUNDLE_ID="$IOS_BUNDLE_ID" DEVELOPMENT_TEAM="$IOS_TEAM_ID" CODE_SIGN_STYLE=Manual \
  CODE_SIGN_IDENTITY="Apple Development" PROVISIONING_PROFILE_SPECIFIER="$PROFILE_NAME" OTHER_CODE_SIGN_FLAGS="--keychain $KC"
cat > "$OUT/ExportOptions.plist" <<P
<?xml version="1.0" encoding="UTF-8"?><!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict><key>method</key><string>$METHOD</string><key>teamID</key><string>$IOS_TEAM_ID</string><key>signingStyle</key><string>manual</string>
<key>provisioningProfiles</key><dict><key>$IOS_BUNDLE_ID</key><string>$PROFILE_NAME</string></dict><key>compileBitcode</key><false/></dict></plist>
P
xcodebuild -exportArchive -archivePath "$OUT/NexusEngine.xcarchive" -exportOptionsPlist "$OUT/ExportOptions.plist" -exportPath "$OUT/export"
[ -f "$OUT/export/NexusEngine.ipa" ] || { echo "error: export did not produce NexusEngine.ipa" >&2; exit 1; }
codesign --verify --deep --strict "$OUT/export/NexusEngine.ipa" 2>/dev/null || true
unzip -q -o "$OUT/export/NexusEngine.ipa" -d "$OUT/check" && codesign -dv "$OUT/check/Payload/NexusEngine.app" 2>&1 | head -5
cp "$OUT/export/NexusEngine.ipa" "$OUT/NexusEngine-signed.ipa"
security delete-keychain "$KC" || true; rm -f "$OUT/cert.p12" "$OUT/profile.mobileprovision"
echo "created $OUT/NexusEngine-signed.ipa"
