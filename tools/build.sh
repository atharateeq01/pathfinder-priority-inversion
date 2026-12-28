#!/bin/zsh
# Build the firmware, and with "flash" also copy it onto the board.
#   ./tools/build.sh          build only
#   ./tools/build.sh flash    build and flash
#
# The Zephyr build fails on folder names with spaces, so it goes through a link
# in ~/.cache/pathfinder. The build output lives there too.
set -e
project=${0:A:h:h}
cache=$HOME/.cache/pathfinder
version=v3.4.3
managers=($HOME/.cursor/extensions/nordic-semiconductor.nrf-connect-*/platform/nrfutil/bin/nrfutil-sdk-manager(N))
(( $#managers )) || { echo "nRF Connect extension not found in Cursor"; exit 1; }

mkdir -p $cache
ln -sfn "$project" $cache/app
cd /opt/nordic/ncs/$version
run=($managers[-1] toolchain launch --ncs-version $version -- west)
$run build -b nrf52840dk/nrf52840 --no-sysbuild -d $cache/build $cache/app
[[ $1 == flash ]] && $run flash -d $cache/build
exit 0
