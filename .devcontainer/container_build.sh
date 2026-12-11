#!/bin/bash

if [[ "$OSTYPE" == "darwin"* ]]; then
container build -t devcontainer:latest $PWD
else
docker build -t devcontainer:latest $PWD
fi
