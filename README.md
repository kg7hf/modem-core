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

## Explainers and detailed documentation

The explainers follow data through the modem and connect protocol rules to the
C++ implementation. Start with the high-level and plain-language sections for
an overview, then use the detailed walkthroughs for the algorithms and design
choices. Worked examples and references to source and tests help you follow
how each stage behaves.

The API guides cover the application side: calling sequences, buffer ownership,
streaming input, timing, completion and error handling. Use them alongside the
explainers when integrating a modem or changing its implementation.

### 2G ALE

Start with the [2G ALE reading guide](modem/m141/README.md), then follow the
signal and protocol in this order:

1. [Words and frames](modem/m141/ale-2g-word-and-frame-explainer.md): addresses,
   message structure, repetition and frame construction.
2. [Coding and modulation](modem/m141/ale-2g-coding-and-modulation-explainer.md):
   Golay protection, interleaving and the eight-tone audio waveform.
3. [Receiver](modem/m141/ale-2g-receiver-explainer.md): timing acquisition,
   tone measurements, word recovery and estimated signal quality.
4. [Framing and links](modem/m141/ale-2g-framing-and-link-explainer.md): frame
   acceptance, link exchanges, timeouts and scan integration.

The [architecture overview](docs/ale/README.md) describes module boundaries.
The [usage and API reference](docs/ale/usage.md) gives integration sequences,
while the [package guide](docs/ale/packages.md) covers building and linking.

### M110A/B serial-tone modem

Start with the [current M110A package guide](docs/m110a/README.md) and
[package integration explainer](modem/m110a/package-integration-explainer.md).
They describe the complete transmit and receive paths and help you choose
between streaming and buffered receive APIs.

- [Signal Path articles and stage explainers](docs/README.md): the engineering
  approach, transmit chain, audio front end, acquisition and equalization.
- [Receiver orchestration](modem/m110a/receiver-orchestration-explainer.md) and
  [hosted decoding and completion](modem/m110a/streaming-decoder-and-completion-explainer.md):
  sample flow, events, discontinuities, worker jobs and payload delivery.
- [Receive API reference](docs/m110a/receive-api.md) and
  [testing guide](docs/m110a/testing.md): per-call contracts, examples and
  commands for checking the implementation.

The original articles describe the code at the time each installment was
written. Use the current package and API guides for application integration;
the article examples and tests remain available for learning individual stages.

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
