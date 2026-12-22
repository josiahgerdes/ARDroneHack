#!/bin/sh
# Rebuild slowspin.c for the drone (ARMv5, static) and embed it in slow_spin.py.
# Needs: pip install ziglang
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
"${PYTHON:-python3}" -m ziglang cc -target arm-linux-musleabi -mcpu=arm926ej_s \
    -Os -s -static -Wall -Wextra -o "$out/slowspin" slowspin.c
"${PYTHON:-python3}" - "$out/slowspin" <<'P'
import base64, re, sys, textwrap, zlib
blob = base64.b64encode(zlib.compress(open(sys.argv[1], "rb").read(), 9)).decode()
src = open("slow_spin.py").read()
new = 'PROGRAM = """\n' + "\n".join(textwrap.wrap(blob, 88)) + '\n"""'
open("slow_spin.py", "w").write(re.sub(r'PROGRAM = """.*?"""', lambda m: new, src, count=1, flags=re.S))
P
rm -r "$out"
