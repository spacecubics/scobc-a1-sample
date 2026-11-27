#!/bin/sh
# SPDX-License-Identifier: Apache-2.0

set -eu

cd "$(dirname "$0")"
openocd_dir=$(west list openocd -f '{abspath}')

if [ ! -x "$openocd_dir/bootstrap" ]; then
	printf '%s\n' 'OpenOCD source is missing. Run west update first.' >&2
	exit 1
fi

cd "$openocd_dir"
git submodule update --init jimtcl
./bootstrap nosubmodule
./configure --prefix="$PWD" --enable-ftdi --enable-ft232r \
	--enable-cmsis-dap --enable-cmsis-dap-v2 \
	--disable-jlink --disable-doxygen-html --disable-werror
make
make install
