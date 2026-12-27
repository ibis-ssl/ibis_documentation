#!/usr/bin/env bash
# ibis-ssl の各リポジトリから文書を取得して docs/ 配下に置く（CI とローカルプレビューで共用）
set -euo pipefail

cd "$(dirname "$0")/.."

# <リポジトリ> <ブランチ> <公開するディレクトリ（. はリポジトリ全体）> <配置先> <取得パターン...>
# 取得パターンは .gitignore と同じ書式（sparse-checkout の non-cone モード）
SOURCES='
specs                     main    .    docs/specs                            /*  !/.*
crane                     develop docs docs/others/crane                     /docs/
robots                    main    .    docs/others/robots                    *.md doc/ hardware/ !Drivers/ !.*/
Duck                      main    .    docs/others/Duck                      /README.md /Configuration/**/*.md /Configuration/**/*.svg /Testing/**/*.md /Testing/**/*.svg /Tracker/**/*.md /Tracker/**/*.svg
foxglove_crane_visualizer main    docs docs/others/foxglove_crane_visualizer /docs/
SwerveControllerF303      main    doc  docs/others/SwerveControllerF303      /doc/
'

tmp_root=$(mktemp -d)
trap 'rm -rf "$tmp_root"' EXIT

fetch() {
  local repo=$1 branch=$2 src=$3 dest=$4
  shift 4
  [ "$src" = . ] && src=
  local clone="$tmp_root/clone/$repo" out="$tmp_root/out/$dest"
  git clone --quiet --depth 1 --branch "$branch" --filter=blob:none --no-checkout \
    "https://github.com/ibis-ssl/$repo" "$clone"
  git -C "$clone" sparse-checkout set --no-cone "$@"
  git -C "$clone" checkout --quiet
  # リンクの書き換えで、取得していないファイルの有無を調べるために使う
  git -C "$clone" ls-tree -r -t -z HEAD > "$tmp_root/$repo.tree"
  git -C "$clone" show HEAD:.gitmodules > "$tmp_root/$repo.gitmodules" 2>/dev/null || true
  mkdir -p "$(dirname "$out")"
  rm -rf "$clone/.git"
  mv "$clone${src:+/$src}" "$out"
  # 文書として表示・参照するファイルだけを残す
  find "$out" -type f ! \( -iname '*.md' -o -iname '*.png' -o -iname '*.jpg' -o -iname '*.jpeg' \
    -o -iname '*.gif' -o -iname '*.webp' -o -iname '*.svg' -o -iname '*.pdf' \
    -o -iname '*.csv' -o -iname '*.json' -o -iname '*.html' \) -delete
  find "$out" -type d -empty -delete
  echo "fetch: ibis-ssl/$repo ($branch) ${src:-.} -> $dest ($(find "$out" -name '*.md' | wc -l) md)"
}

pids=()
set -f
while read -r repo branch src dest patterns; do
  [ -z "$repo" ] && continue
  # shellcheck disable=SC2086
  fetch "$repo" "$branch" "$src" "$dest" $patterns &
  pids+=($!)
  printf '%s\t%s\t%s\t%s\n' "$repo" "$branch" "$src" "$dest" >> "$tmp_root/sources.tsv"
done <<< "$SOURCES"
set +f
for pid in "${pids[@]}"; do wait "$pid"; done

python3 scripts/rewrite_links.py "$tmp_root"

# すべて成功してから、前回の取得結果（git 管理外）と入れ替える
while IFS=$'\t' read -r _ _ _ dest; do
  rm -rf "$dest"
  mv "$tmp_root/out/$dest" "$dest"
done < "$tmp_root/sources.tsv"
# robots に統一され、取得をやめたリポジトリの古い取得結果を消す
for repo in G474_Orion_main Orion_CM4 4WS_MainFW F303_boost Orion_F303_sub Orion_F303_BLDC; do
  rm -rf "docs/others/$repo"
done
