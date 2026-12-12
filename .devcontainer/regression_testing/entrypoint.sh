#!/bin/bash

/opt/esp/entrypoint.sh
/workspace/.devcontainer/post-create.shidf.py build
. $IDF_PATH/export.sh
idf.py build

exec "$@"
