#!/usr/bin/env bash
# Builds target/macos/PistonForge.app (universal: Apple silicon and Intel) and a zip of it. Run on macOS.
set -euo pipefail
cd "$(dirname "$0")/.."

export MACOSX_DEPLOYMENT_TARGET=11.0
version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1)
targets=(aarch64-apple-darwin x86_64-apple-darwin)
out=target/macos
app=$out/PistonForge.app

rustup target add "${targets[@]}"
binaries=()
for t in "${targets[@]}"; do
  cargo build --release --locked -p app --target "$t"
  binaries+=("target/$t/release/PistonForge")
done

rm -rf "$app"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
lipo -create "${binaries[@]}" -output "$app/Contents/MacOS/PistonForge"
cp -R presets "$app/Contents/Resources/presets"
cp LICENSE crates/app/assets/fonts/Inter-LICENSE.txt crates/app/assets/fonts/Figtree-LICENSE.txt "$app/Contents/Resources/"
cat > "$app/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleName</key><string>PistonForge</string>
  <key>CFBundleDisplayName</key><string>PistonForge</string>
  <key>CFBundleIdentifier</key><string>io.github.acidpix.pistonforge</string>
  <key>CFBundleExecutable</key><string>PistonForge</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
  <key>CFBundleShortVersionString</key><string>$version</string>
  <key>CFBundleVersion</key><string>$version</string>
  <key>CFBundleDevelopmentRegion</key><string>fr</string>
  <key>CFBundleLocalizations</key><array><string>fr</string><string>en</string></array>
  <key>LSMinimumSystemVersion</key><string>$MACOSX_DEPLOYMENT_TARGET</string>
  <key>LSApplicationCategoryType</key><string>public.app-category.education</string>
  <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
PLIST
plutil -lint "$app/Contents/Info.plist"

# Ad hoc signature: Apple silicon runs nothing unsigned. This is not a notarization.
codesign --force --sign - "$app"
codesign --verify --strict "$app"

zip=$out/PistonForge-$version-macos.zip
rm -f "$zip"
ditto -c -k --keepParent "$app" "$zip"
lipo -archs "$app/Contents/MacOS/PistonForge"
echo "$zip"
