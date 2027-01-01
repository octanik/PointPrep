#!/bin/bash
# Builds PointPrep.app: out/PointPrep-<version>-macos-<arm64|x64>.zip. Run it in macOS.
#
#   packaging/macos.sh                 for this Mac, not signed, for testing
#   packaging/macos.sh x64             for Macs with an Intel processor
#   SIGN_IDENTITY="Developer ID Application: ..." NOTARY_PROFILE=<name> packaging/macos.sh
#
# SIGN_IDENTITY is a certificate in the keychain. NOTARY_PROFILE is what you have saved in the keychain with
#   xcrun notarytool store-credentials <name>
# Nothing of them is written here.
set -euo pipefail
cd "$(dirname "$0")/.."

arch=${1:-$([ "$(uname -m)" = arm64 ] && echo arm64 || echo x64)}
version=$(sed -n 's|.*<Version>\(.*\)</Version>.*|\1|p' Directory.Build.props)
build=out/build-osx-$arch
app=out/macos-$arch/PointPrep.app
zip=out/PointPrep-$version-macos-$arch.zip

rm -rf "$build" "out/macos-$arch" "$zip"
dotnet publish src/PointPrep.App -c Release -r "osx-$arch" --self-contained -o "$build" -p:PublishSingleFile=true -p:DebugType=none

mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
cp "$build/PointPrep" "$build"/*.dylib "$app/Contents/MacOS/"
chmod +x "$app/Contents/MacOS/PointPrep"
cp packaging/PointPrep.icns LICENSE "$app/Contents/Resources/"
cp -R packaging/licenses "$app/Contents/Resources/"
sed "s/VERSION/$version/g" packaging/Info.plist > "$app/Contents/Info.plist"

if [ "$(uname)" != Darwin ]; then
  echo "$app is ready, but it can be signed and packed only in macOS."
  exit
fi

if [ -n "${SIGN_IDENTITY:-}" ]; then
  codesign --force --timestamp --options runtime --sign "$SIGN_IDENTITY" "$app"/Contents/MacOS/*.dylib
  codesign --force --timestamp --options runtime --entitlements packaging/entitlements.plist --sign "$SIGN_IDENTITY" "$app"
else
  echo "Not signed: works on this Mac, but others would refuse to open it."
  codesign --force --sign - "$app"/Contents/MacOS/*.dylib
  codesign --force --sign - "$app"
fi
codesign --verify --strict --verbose=2 "$app"

ditto -c -k --keepParent "$app" "$zip"
if [ -n "${SIGN_IDENTITY:-}" ] && [ -n "${NOTARY_PROFILE:-}" ]; then
  xcrun notarytool submit "$zip" --keychain-profile "$NOTARY_PROFILE" --wait
  # The ticket goes into the program, so that it opens also without a network; then it is packed again.
  xcrun stapler staple "$app"
  rm "$zip"
  ditto -c -k --keepParent "$app" "$zip"
  spctl --assess --type execute --verbose "$app"
fi
shasum -a 256 "$zip"
