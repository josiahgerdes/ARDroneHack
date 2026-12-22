#!/bin/sh
# Rebuild the on-drone programs (ARMv5, static) and embed them in the scripts.
# Needs: pip install ziglang
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
embed() { # <C name> <Python script>
    "${PYTHON:-python3}" -m ziglang cc -target arm-linux-musleabi -mcpu=arm926ej_s \
        -Os -s -static -Wall -Wextra -o "$out/$1" "$1.c"
    "${PYTHON:-python3}" - "$out/$1" "$2" <<'P'
import base64, re, sys, textwrap, zlib
blob = base64.b64encode(zlib.compress(open(sys.argv[1], "rb").read(), 9)).decode()
src = open(sys.argv[2]).read()
new = 'PROGRAM = """\n' + "\n".join(textwrap.wrap(blob, 88)) + '\n"""'
open(sys.argv[2], "w").write(re.sub(r'PROGRAM = """.*?"""', lambda m: new, src, count=1, flags=re.S))
P
}
embed slowspin slow_spin.py
embed hoverguard hover.py
rm -r "$out"
