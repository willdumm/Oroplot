#!/usr/bin/env bash
# Builds the web demo into web/dist/: the WASM engine, the static page and its vendored deps.
# Run inside the dev shell:  nix develop path:./nix -c web/build.sh
set -euo pipefail

web="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$web")"
dist="$web/dist"

cd "$root/terrain-core"
# 128-bit SIMD (Chrome 91+, Firefox 89+, Safari 16.4+): about 10% faster pose solves.
RUSTFLAGS="${RUSTFLAGS:-} -C target-feature=+simd128" \
  cargo build --release --target wasm32-unknown-unknown -p monoplot-wasm

# The multi-threaded build (pkg-mt/, used on cross-origin isolated pages: see
# static/_headers): shared memory needs a std built with atomics, so build-std from the
# dev shell's rust-src (RUSTC_BOOTSTRAP for -Z on the stable toolchain; cargo looks for
# the sources in the sysroot, which nix keeps apart). Memory may grow to 4 GiB.
__CARGO_TESTS_ONLY_SRC_ROOT="$RUST_SRC_PATH" RUSTC_BOOTSTRAP=1 \
RUSTFLAGS="${RUSTFLAGS:-} -C target-feature=+atomics,+bulk-memory,+mutable-globals,+simd128 -C link-arg=--shared-memory -C link-arg=--import-memory -C link-arg=--max-memory=4294967296 -C link-arg=--export=__wasm_init_tls -C link-arg=--export=__tls_size -C link-arg=--export=__tls_align -C link-arg=--export=__tls_base" \
  cargo build --release --target wasm32-unknown-unknown -p monoplot-wasm --features threads \
  -Z build-std=panic_abort,std --target-dir target/mt

rm -rf "$dist"
for v in pkg pkg-mt; do
  target=target
  [[ $v == pkg-mt ]] && target=target/mt
  mkdir -p "$dist/$v"
  wasm-bindgen --target web --out-dir "$dist/$v" \
    $target/wasm32-unknown-unknown/release/monoplot_wasm.wasm
  wasm="$dist/$v/monoplot_wasm_bg.wasm"
  before=$(stat -c %s "$wasm")
  wasm-opt -O3 --enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext \
    --enable-mutable-globals --enable-simd --enable-threads -o "$wasm.opt" "$wasm"
  mv "$wasm.opt" "$wasm"
  echo "$v wasm: $before -> $(stat -c %s "$wasm") bytes"
done
# wasm-bindgen-rayon's thread workers import the package by directory, as a bundler resolves
# it; without one, name the module.
sed -i "s|import('../../..')|import('../../../monoplot_wasm.js')|" "$dist"/pkg-mt/snippets/wasm-bindgen-rayon-*/src/workerHelpers.js
grep -q "../../../monoplot_wasm.js" "$dist"/pkg-mt/snippets/wasm-bindgen-rayon-*/src/workerHelpers.js

cp -r "$web/static/." "$dist/"

# The HEIC decoder (libheif-js, LGPL-3.0) is too large to keep in the repo, so
# fetch the pinned npm release once into web/.cache and check its hash.
libheif_ver=1.23.5
libheif_sha256=095194187be00d3e36335b8ad7f5552d70655e5e2159486d7d36cd4daa47bba9
cache="$web/.cache/libheif-js-$libheif_ver"
bundle="$cache/package/libheif-wasm/libheif-bundle.mjs"
if [[ ! -f "$bundle" ]]; then
  mkdir -p "$cache"
  curl -fsSL "https://registry.npmjs.org/libheif-js/-/libheif-js-$libheif_ver.tgz" \
    | tar xz -C "$cache" package/libheif-wasm/libheif-bundle.mjs
fi
echo "$libheif_sha256  $bundle" | sha256sum -c --quiet
cp "$bundle" "$dist/vendor/libheif/libheif-bundle.mjs"

echo "built $dist"
