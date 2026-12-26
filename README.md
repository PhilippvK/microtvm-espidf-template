# MicroTVM ESP-IDF Template

Deploy microTVM models to ESP32, ESP32-C3 and ESP32-P4 with the ESP-IDF Project API.

## Host-driven parallel execution

In the Python 3.10 environment with the TVM fork, install the project server dependencies with
`python -m pip install -r requirements.txt`. Keep the ESP-IDF tools in their own SDK environment.
The `idf.py` command on PATH must run with that environment.

The host-driven adapter runs one callback on a single-core build or when one task is requested.
Otherwise it uses the caller for task 0 and a persistent helper pinned to core 1 for task 1.
The caller waits for both tasks even after failure. The lowest failing logical task ID supplies
the status. A failed task releases its peer from an unfinished barrier. Callbacks must check
barrier results before continuing. Pin the caller task to core 0. The adapter checks both core
IDs and rejects negative counts, null callbacks, nested and concurrent launches, including
one-task launches. A failure can leave partial writes, so callers must discard failed results.
Zero requests the available team. The adapter caps larger requests at the available team size.
A FLEX loop with an explicit worker count also checks the actual count in its callback.

Run `TVM_HOME=/path/to/built/tvm tests/parallel/run.sh` from this repository to test the adapter
with POSIX threads, a C11 compiler and `timeout` on Linux. Alternatively set `CRT_DIR` to a
standalone CRT directory. These tests need no SDK or board.

## Usage

With the FLEX fork, you can also run the following project commands with `flex` in place of `tvmc`.

```bash
tvmc micro create ./prj mlf.tar template --template-dir /path/to/template_project \
  --project-option project_type=host_driven idf_target=esp32p4 transport=uart optimize=2 toolchain=gcc
tvmc micro build ./prj template --template-dir /path/to/template_project \
  --project-option idf_target=esp32p4 transport=uart toolchain=gcc
```

To flash the built project to a connected board, use the matching target.

```bash
tvmc micro flash ./prj template --template-dir /path/to/template_project --project-option idf_target=esp32p4
```

## Prerequisites

First, make sure to have an up-to-date version of TVM installed, either by
- Installing a nightly build from TLCPack (See https://tlcpack.ai)
- Compiling it from soruce (See https://tvm.apache.org/docs/install/from_source.html)

Additionally a supported version (v4.4) of the ESP-IDF Toolchain should be installed manually. Please follow the official documentation:
- Windows (untested): https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/windows-setup.html
- Linux and macOS: https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/linux-macos-setup.html

## Configuration

The Project API templates supports the following config options:

- `extra_files_tar`: If given, during generate_project, uncompress the tarball at this path into the project dir.
- `project_type`: Type of project to generate. (Choices: `host_driven`, `micro_kws`)
- `verbose`: Run build with verbose output.
- `idf_target`: Name of the Espressif board to build for. (Choices: `esp32`, `esp32c3`, `esp32p4`)
- `idf_serial_port`: Name of the serial port. (Leave empty to automatic lookup)
- `idf_serial_baud`: Baudrate of the serial port.
- `warning_as_error`: Treat warnings as errors and raise an Exception.

## Compatibility

The codebase has been tested on the following environments:

- Operating Systems: MacOS 11.7, Ubuntu 20.04
- Python Versions: v3.8
- TVM Version: v0.11
- ESP-IDF Version: v4.4