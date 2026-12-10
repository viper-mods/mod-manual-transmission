#!/usr/bin/env sh
# Rebuilds tachometer.gfx from Main.hx (needs Haxe 4 + python3).
# Uncompressed AS3, 1920x1080, embedded DejaVu Sans Bold.
set -eu
cd "$(dirname "$0")"
haxe -cp . -main Main -swf tachometer.swf -swf-version 10 -D swf-header=1920:1080:60:000000 -D no-swf-compress \
  -D swf-script-timeout=5 --macro 'addGlobalMetadata("flash.Boot", "@:build(HudBuild.rootFields())", false)' "$@"
python3 -I ../../../../crates/viper/menu/swf2gfx.py tachometer.swf tachometer.gfx
rm -f tachometer.swf
printf 'tachometer.gfx: %s bytes, header %s\n' "$(wc -c < tachometer.gfx | tr -d ' ')" "$(head -c 3 tachometer.gfx)"
