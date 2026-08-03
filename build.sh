#!/bin/sh
cd `dirname $0`

# Create a virtual environment to run our code
VENV_NAME="venv"
PYTHON="$VENV_NAME/bin/python"

if ! $PYTHON -m pip install pyinstaller -Uqq; then
    exit 1
fi

# --collect-all serial: pyserial picks its backend by sys.platform at import
# time (list_ports_linux / list_ports_osx / ...). PyInstaller usually follows
# those branches statically, but collecting the package outright means a
# cross-platform build can't silently ship without the port enumerator that
# `serial_path` auto-detection needs.
$PYTHON -m PyInstaller --onefile --collect-all viam --collect-all serial \
    --hidden-import="googleapiclient" src/main.py

TAR_FILES="meta.json ./dist/main"
FIRST_RUN=$($PYTHON -c "import json; print(json.load(open('meta.json')).get('first_run', ''))" 2>/dev/null)
if [ -n "$FIRST_RUN" ] && [ -f "$FIRST_RUN" ]; then
    TAR_FILES="$TAR_FILES $FIRST_RUN"
fi
tar -czvf dist/archive.tar.gz $TAR_FILES
