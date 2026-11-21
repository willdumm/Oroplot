#!/usr/bin/env bash
# Builds the demo and deploys it to monoplot.dummthings.dev.
# Needs web/.env (untracked) with CLOUDFLARE_ACCOUNT_ID=<id>; run inside the
# dev shell: nix develop path:./nix -c web/deploy.sh
set -euo pipefail
cd "$(dirname "$0")"
if [[ ! -f .env ]]; then
  echo "web/.env missing: put CLOUDFLARE_ACCOUNT_ID=<id> in it" >&2
  exit 1
fi
set -a; source .env; set +a
./build.sh
wrangler deploy
