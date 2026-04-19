#!/bin/bash
set -e
echo "=== Verifying tools ==="
python3 --version
g++ --version | head -1
make --version | head -1
echo
echo "=== Installing empy ==="
python3 -m pip install --quiet empy==3.3.4 2>&1 | tail -3 || echo "(empy install attempt done)"
python3 -c 'import em; print("empy:", em.__version__)'
python3 -c 'import pexpect; print("pexpect:", pexpect.__version__)'
echo
echo "=== ALL OK ==="
