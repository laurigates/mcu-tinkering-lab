#!/usr/bin/env bash
# Render docs/assets/social-preview.png and docs/assets/readme-banner.webp.
#
# The board in both is KiCad's 3D render of the robocar carrier; the layout is
# in docs/assets/*.src.svg. Needs KiCad, librsvg, ImageMagick and network
# access for the font, which is fetched at a pinned commit.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
assets="$root/docs/assets"
board="$root/packages/robotics/robocar/hardware/carrier/robocar-carrier/robocar-carrier.kicad_pcb"
kicad_cli="${KICAD_CLI:-$(command -v kicad-cli || echo /Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli)}"
fonts_commit=f2b2c93db528b83e98aba39a5d17ca0decd5ca63
font_url="https://raw.githubusercontent.com/google/fonts/$fonts_commit/ofl/bricolagegrotesque/BricolageGrotesque%5Bopsz,wdth,wght%5D.ttf"

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

mkdir "$work/fonts"
curl -sfL -o "$work/fonts/BricolageGrotesque.ttf" "$font_url"
cat >"$work/fonts.conf" <<XML
<?xml version="1.0"?>
<!DOCTYPE fontconfig SYSTEM "fonts.dtd">
<fontconfig><dir>$work/fonts</dir><cachedir>$work/cache</cachedir></fontconfig>
XML
# Pango on macOS ignores fontconfig unless told to use it.
export FONTCONFIG_FILE="$work/fonts.conf" PANGOCAIRO_BACKEND=fc
grep -q 'Bricolage Grotesque' <<<"$(fc-list)" || { echo "font did not load" >&2; exit 1; }

# rsvg-convert only follows an href beside or below the SVG, so all go in $work.
# kicad-cli rejects a negative first angle: 315 is -45.
"$kicad_cli" pcb render "$board" -o "$work/board.png" --background transparent \
    --quality high --perspective -w 2000 -h 1500 --rotate "315,0,35" --zoom 0.8 >/dev/null
cp "$assets"/*.src.svg "$work/"

rsvg-convert "$work/social-preview.src.svg" -o "$work/social.png"
magick "$work/social.png" -strip -define png:compression-level=9 "$assets/social-preview.png"
rsvg-convert -z 2 "$work/readme-banner.src.svg" -o "$work/banner.png"
magick "$work/banner.png" -strip -quality 88 "$assets/readme-banner.webp"

magick identify -format '%f %wx%h %B bytes\n' "$assets/social-preview.png" "$assets/readme-banner.webp"
