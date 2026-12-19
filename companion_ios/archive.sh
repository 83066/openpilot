#!/bin/bash
# Build an unsigned device IPA and verify its version before archiving.
set -euo pipefail
cd "$(dirname "$0")"
version=$(/usr/libexec/PlistBuddy -c 'Print :CFBundleShortVersionString' C4Companion/Info.plist)
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || exit 1
mkdir -p releases
dest="$PWD/releases/C4Companion-v$version.ipa"
if [[ -e "$dest" ]]; then
  echo "Already archived: $dest" >&2
  exit 1
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/c4-ios.XXXXXXXX")
trap 'rm -rf "$work"' EXIT
xcodebuild -quiet -project C4Companion.xcodeproj -scheme C4Companion -configuration Release \
  -sdk iphoneos -destination 'generic/platform=iOS' -derivedDataPath "$work/Derived" \
  CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO build
mkdir "$work/Payload"
app="$work/Payload/C4Companion.app"
ditto "$work/Derived/Build/Products/Release-iphoneos/C4Companion.app" "$app"
[[ $(/usr/libexec/PlistBuddy -c 'Print :CFBundleShortVersionString' "$app/Info.plist") == "$version" ]]
[[ $(/usr/libexec/PlistBuddy -c 'Print :CFBundleIdentifier' "$app/Info.plist") == com.opc4.companion ]]
(cd "$work" && zip -qr archive.ipa Payload && unzip -tq archive.ipa)
ln "$work/archive.ipa" "$dest"
shasum -a 256 "$dest"
