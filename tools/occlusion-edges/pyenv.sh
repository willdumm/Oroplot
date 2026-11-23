#!/bin/sh
# usage: pyenv.sh <python args...>   (python with torch CPU, numpy, pillow, onnx, onnxruntime, scipy)
exec nix shell --impure --expr 'with import <nixpkgs> {}; python3.withPackages (p: [p.torch p.numpy p.pillow p.onnx p.onnxruntime p.scipy])' -c python3 "$@"
