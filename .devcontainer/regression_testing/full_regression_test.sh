#!/bin/bash

set -e

### Get directory where this script is installed
BASEDIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )

$BASEDIR/container_build.sh
$BASEDIR/make_test_environment.sh
$BASEDIR/container_run.sh
