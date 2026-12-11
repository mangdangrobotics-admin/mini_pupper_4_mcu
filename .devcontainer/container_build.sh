#!/bin/bash

if [[ "$OSTYPE" == "darwin"* ]]; then
container build -t devcontainer:latest
else
docker build -t devcontainer:latest
fi
