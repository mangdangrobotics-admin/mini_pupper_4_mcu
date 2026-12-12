#!/bin/bash

if [[ "$OSTYPE" == "darwin"* ]]; then
container run --rm -it --name devcontainer \
    -v /tmp/mini-pupper-4-mcu:/workspace \
    -v /tmp/ccache:/root/.ccache \
    -v /tmp/pipcache:/root/.cache/pip \
    devcontainer
else
docker run --rm -it --name devcontainer \
    -v /tmp/mini-pupper-4-mcu:/workspace \
    -v /tmp/ccache:/root/.ccache \
    -v /tmp/pipcache:/root/.cache/pip \
    devcontainer
fi
