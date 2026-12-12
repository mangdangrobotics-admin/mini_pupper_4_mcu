#!/bin/bash

/opt/esp/entrypoint.sh
/workspace/.devcontainer/post-create.sh
idf.py build
