Purpose
-------

The purpose if this repository is to provide regression tests for building the ESP firmware. This will build a devcontainer, initialize a local build environmen in /tmp and run the build process within the devcontainer.

These scripts are not meant for regular development as they always build everything from scratch. If you are a developer you should use a slightly different devcontainer.

Prerequisits
------------

If you are running under Linux you should have docker installed, if you are on MacOS you should have Apple container installed.

If you are on MacOS you have to increase the memory limit for the container. Edit ~/.config/container/config.toml and add

```
  [container]
  cpus = 4
  memory = "4gb"
```

Running
-------

```
  ./mini-pupper-4-mcu/.devcontainer/regression_testing/full_regression_test.sh
```

Logs
----

Logs are available in /tmp/mini-pupper-4-mcu/build/log/

Flashing
--------

The main purpose of the regression tests is to test the build process, not the code running on the robot. The /dev filesystem is not mapped to the robot. However it is possible to flash the firmware from the host system:

```
  get_idf
  cd /tmp/mini-pupper-4-mcu/build/
  python -m esptool --chip esp32s3 -b 460800 --before default_reset --after hard_reset write_flash "@flash_args"
```
