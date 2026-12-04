#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
target="${1:-$root/.go2-assets}"
revision=526cc497b73413ecd990200b926be9357c6e6b26

if [[ -e "$target" || -L "$target" ]]; then
    if [[ -f "$target/scene.xml" && -f "$target/go2.xml" && -d "$target/assets" ]]; then
        printf 'Using existing Go2 model at %s\n' "$target"
        exit 0
    fi
    printf 'Go2 model path already exists and is incomplete: %s\n' "$target" >&2
    exit 1
fi

mkdir -p -- "$(dirname -- "$target")"
scratch="$(mktemp -d "$(dirname -- "$target")/.go2-model-XXXXXX")"
trap 'rm -rf -- "$scratch"' EXIT
git -C "$scratch" init -q
git -C "$scratch" remote add origin https://github.com/google-deepmind/mujoco_menagerie.git
git -C "$scratch" fetch --quiet --no-tags --depth=1 --filter=blob:none origin "$revision"
git -C "$scratch" sparse-checkout set unitree_go2
git -C "$scratch" -c advice.detachedHead=false checkout --quiet --detach FETCH_HEAD
mv -T -- "$scratch/unitree_go2" "$target"
printf 'Installed Go2 model %s at %s\n' "$revision" "$target"
