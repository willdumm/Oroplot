#!/bin/bash
# On a Mac: builds for phones and uploads to TestFlight. The archive is unsigned; the export signs it with
# Apple's cloud-managed certificate, so no certificate is stored anywhere.
#   ASC_KEY_P8, ASC_KEY_ID, ASC_ISSUER_ID (App Store Connect API key, Admin), BUILD_NUMBER
set -euo pipefail
cd "$(dirname "$0")"
for v in ASC_KEY_P8 ASC_KEY_ID ASC_ISSUER_ID BUILD_NUMBER; do [ -n "${!v:-}" ] || { echo "$v is not set" >&2; exit 1; }; done
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
(umask 077; printf '%s\n' "$ASC_KEY_P8" > "$work/key.p8")
xcodegen
xcodebuild archive -project Terrapic.xcodeproj -scheme Terrapic -configuration Release -destination 'generic/platform=iOS' \
  -archivePath "$work/app.xcarchive" -derivedDataPath build CODE_SIGNING_ALLOWED=NO CURRENT_PROJECT_VERSION="$BUILD_NUMBER" \
  > archive.log || { grep -E 'error:' archive.log; exit 1; }
xcodebuild -exportArchive -archivePath "$work/app.xcarchive" -exportOptionsPlist ExportOptions.plist -exportPath "$work/out" \
  -allowProvisioningUpdates -authenticationKeyPath "$work/key.p8" -authenticationKeyID "$ASC_KEY_ID" -authenticationKeyIssuerID "$ASC_ISSUER_ID"
