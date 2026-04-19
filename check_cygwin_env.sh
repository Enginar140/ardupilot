#!/bin/bash
set -e
echo "=== Cygwin Python deps verify ==="
python3 -c 'import em; print("empy:", em.__version__)'
python3 -c 'import pexpect; print("pexpect:", pexpect.__version__)'
python3 -c 'import serial; print("pyserial:", serial.__version__)'
echo
echo "=== Toolchain ==="
g++ --version | head -1
make --version | head -1
echo
echo "=== ALL OK ==="
