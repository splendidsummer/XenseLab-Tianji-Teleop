#!/usr/bin/env bash
# Build the same 17-variable DAQP bridge as the offline validation.
set -euo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d ./rs00_ik/.build.XXXXXXXX)
trap 'rm -rf -- "$tmp"' EXIT
archive="$tmp/daqp.tar.gz"
if [[ -n ${DAQP_ARCHIVE:-} ]]; then
    cp "$DAQP_ARCHIVE" "$archive"
else
    curl --fail --location --silent --show-error -o "$archive" \
        https://files.pythonhosted.org/packages/4c/f2/eb107349514daa933bef58269a93b76cf685d96246e399b41de7e87d5ce8/daqp-0.12.1.tar.gz
fi
echo "a636c802988c1f536dfe1cae54dca332bc4d9643fcbabb956952c785781613d7  $archive" | sha256sum -c -
tar -xzf "$archive" -C "$tmp" daqp-0.12.1/csrc
src="$tmp/daqp-0.12.1/csrc"
cc -O3 -DNDEBUG -fPIC -shared -I"$src/include" rs00_ik/bounded_qp.c "$src"/src/*.c -o "$tmp/bounded_qp.so" -lm
mv "$tmp/bounded_qp.so" rs00_ik/bounded_qp.so
