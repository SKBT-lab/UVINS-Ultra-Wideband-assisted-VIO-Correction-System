#!/bin/bash
# Downloads the authors' bag (Google Drive link of the README, 874 MB), with resume, and checks it.
# Usage: docker/fetch_data.sh <data directory>
set -euo pipefail
dir="${1:?usage: fetch_data.sh <data directory>}"
bag="$dir/UVINS_Dataset.bag"
sum="1f17d06db53b1c85299aabadb40c4cb244f3f2069beb5b6dd89709a0745b8555"
url="https://drive.usercontent.google.com/download?id=1A3Si-ZHJsaXVGTm390E3QfihV35OyjK_&export=download&confirm=t"
mkdir -p "$dir"
if [ -f "$bag" ] && echo "$sum  $bag" | sha256sum --check --status; then
    echo "$bag is already complete"
    exit 0
fi
curl -fL -C - --retry 10 --retry-delay 5 -o "$bag" "$url"
echo "$sum  $bag" | sha256sum --check
