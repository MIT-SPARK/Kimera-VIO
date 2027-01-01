#!/bin/bash
# Exercise the launcher without a dataset, a display or a compiled VIO binary.
set -eu
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir "$tmp/scripts" "$tmp/build"
cp "$root/scripts/stereoVIOEuroc.bash" "$tmp/scripts/"
cat > "$tmp/build/stereoVIOEuroc" <<'STUB'
#!/bin/bash
printf '%s\0' "$@" > "$CAPTURE"
STUB
chmod +x "$tmp/build/stereoVIOEuroc"

launch() {
  CAPTURE="$tmp/args" bash "$tmp/scripts/stereoVIOEuroc.bash" -p "my dataset" -log "$@" >/dev/null
}

launch
mv "$tmp/args" "$tmp/expected"
launch --
cmp "$tmp/expected" "$tmp/args"

flags=(--visualize=false --visualize_frontend_images=false "--output_path=/tmp/my logs" '--vmodule=Pipeline*=2')
launch -- "${flags[@]}"
printf '%s\0' "${flags[@]}" >> "$tmp/expected"
cmp "$tmp/expected" "$tmp/args"
