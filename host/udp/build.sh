#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$HERE/build"
if [ -f /usr/include/iio.h ]; then
    INC=/usr/include
else
    INC="$HERE/../../third_party"
fi
CC=${CC:-cc}
if command -v pkg-config >/dev/null && pkg-config --exists libiio; then
    IIO_LIBS=$(pkg-config --libs libiio)
else
    IIO_LIBS=-l:libiio.so.0
fi
"$CC" -std=c11 -O2 -g -Wall -Wextra -Werror -I"$INC" \
    "$HERE/kbnn_udp.c" "$HERE/kbnn_wire.c" "$HERE/kbnn_reliability.c" -o "$HERE/build/kbnn_udp.new" $IIO_LIBS -lm -pthread
mv "$HERE/build/kbnn_udp.new" "$HERE/build/kbnn_udp"
"$CC" -std=c11 -O2 -g -Wall -Wextra -Werror \
    "$HERE/test_wire.c" "$HERE/kbnn_wire.c" -o "$HERE/build/test_wire.new"
mv "$HERE/build/test_wire.new" "$HERE/build/test_wire"
"$CC" -std=c11 -O2 -g -Wall -Wextra -Werror \
    "$HERE/udp_probe.c" "$HERE/kbnn_wire.c" -o "$HERE/build/udp_probe.new"
mv "$HERE/build/udp_probe.new" "$HERE/build/udp_probe"
"$HERE/build/test_wire"
"$CC" -std=c11 -O2 -g -Wall -Wextra -Werror \
    "$HERE/test_radio_quality.c" -o "$HERE/build/test_radio_quality.new"
mv "$HERE/build/test_radio_quality.new" "$HERE/build/test_radio_quality"
"$HERE/build/test_radio_quality"
"$CC" -std=c11 -O2 -g -Wall -Wextra -Werror \
    "$HERE/test_reliability.c" "$HERE/kbnn_reliability.c" -lm -o "$HERE/build/test_reliability"
printf 'Built %s\n' "$HERE/build/kbnn_udp"
