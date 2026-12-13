# modem-core

Portable C++23 signal processing for 188-110A/B serial-tone modems and 2G ALE.
The libraries provide waveform generation, receive processing and protocol
logic. Applications supply audio, clocks, radio control and operating-system
integration.

This repository contains the code published with the *Signal Path* articles,
the complete M110A transmit and receive implementation, and a separate 2G ALE
library. The published articles and their examples remain available. Articles
describe the code at the time they were written; the package guides describe
the current APIs.

## Choose a starting point

- [M110A/B package and receive paths](docs/m110a/README.md)
- [2G ALE architecture and usage](modem/m141/README.md)
- [Build, install and link the packages](docs/ale/packages.md)
- [The published Signal Path articles](docs/README.md)
- [Contributor testing](docs/testing.md) and [contributing](CONTRIBUTING.md)

The libraries share Common once. An application can link M110A, M141 or both.
The package excludes other private 110 waveform families and 3G/4G ALE.
RadioControl is a separate dependency for applications that operate a radio;
offline waveform generation and decoding do not need it.

## Build and test

Use a C++23 compiler and CMake 3.25 or newer. The article examples use
`std::print`; GCC 14 needs its supplementary `stdc++exp` library, which
the configure step checks. Catch2 is a public test dependency.

```sh
git submodule update --init external/catch2
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMODEM_WERROR=ON
cmake --build build --config Release --parallel 2
ctest --test-dir build -C Release --output-on-failure
```

If you have the source without Git history, point `MODEM_CATCH2_SOURCE_DIR`
at a Catch2 v3.16.0 checkout. Article recording tests require the separate
MODEM_ARTICLE_DATA option and its recording package. A normal build does not
download those recordings.

## Installed libraries

```cmake
find_package(ModemCore 0.3 CONFIG REQUIRED COMPONENTS M110A M141)
target_link_libraries(application PRIVATE Modem::M110A Modem::M141)
```

Use compatible compiler, architecture and runtime settings when building the
package and application. The installed targets carry their public layout
definitions. They do not provide a stable cross-compiler binary ABI.

## Validation limits

The included tests cover algorithm behavior, generated signals, state
transitions and package integration. Their results do not establish complete
standards conformance, an MCU execution budget or RF performance on an
unmeasured channel. The family guides distinguish bounded embedded paths from
hosted receive paths that require larger buffers or more processing.

## License

GPL-3.0-or-later. See [COPYING](COPYING). Third-party dependencies retain their
own notices.

Copyright (C) 2026 Paul R. Decker (KG7HF).
