# Building and consuming the public packages

The source tree extends the published 188-110A/B implementation with the full
M110A receiver while retaining the article examples and tests. 2G ALE is a
separate library. Both share one Common library.
No 3G/4G ALE or private 110 family is installed.

## Requirements and build

Use CMake 3.25 or newer and a C++23 compiler/library. The existing article
programs need std::print. GCC 14 uses stdc++exp for that feature; the configure
probe detects it. Use the same architecture, compiler and C++ runtime for the
package and consumer. Embedded cross-compilation requires the consumer's
toolchain and target configuration; this host package is not board firmware.

```sh
git submodule update --init external/catch2
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMODEM_WERROR=ON -DCMAKE_INSTALL_PREFIX=/path/to/prefix
cmake --build build --config Release --parallel 2
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release
```

Catch2 is a test dependency with its own license. To use an existing public
Catch2 checkout, set MODEM_CATCH2_SOURCE_DIR. MODEM_BUILD_TESTS=OFF omits Catch2
tests; existing article demonstration targets remain. MODEM_ARTICLE_DATA=OFF
is the default and does not fetch the optional synthetic article recordings. Passing
synthetic tests is not a claim that the optional recording tests ran.

## Installed targets

```cmake
find_package(ModemCore 0.3 CONFIG REQUIRED COMPONENTS M141 Api)
target_link_libraries(application PRIVATE Modem::M141 Modem::Api)
```

Set CMAKE_PREFIX_PATH to the install prefix, including when the whole prefix has
been relocated. The package never needs the original source directory.

| Target | Contract |
| --- | --- |
| Modem::M141 | 2G ALE DSP, framing, station and link logic; links Common |
| Modem::M110A | 188-110A/B transmit and receive implementation; links Common |
| Modem::Common | Shared arithmetic, types, error handling and public DSP primitives |
| Modem::RuntimeOptions | C++23, no exceptions, no RTTI and consistent floating-point contraction |
| Modem::Api | Header-only draft C module contract; no modem implementation |

The Common package includes the fixed-channel sequence detector used by the
M110A receiver and its 32-tap CIR solver. Initial symbol history is retained,
as are the existing public FEC APIs, including rate-3/4 tail-biting. The full
M110A receiver includes its optional turbo path. The Api target installs
`module_api.h` and `module_event_view.hpp`; the latter inspects a copied event
envelope before application dispatch.

The in-tree modem_core target remains available to existing examples. M110A is
the historical family target name; it does not rename or remove the published
110B modes. Required unknown components are rejected. The draft module ABI is
not a promise of binary compatibility between releases.

M110_BODY_RECEIVER_CIR_ENGINE, M110_CW_TONE_CANCELLER and
M110_RECEIVE_BAND_LIMIT select optional receive features. Their enabled
definitions propagate through the shared Common target so both waveform
libraries and installed consumers see the same layouts. Consumers must not
override these definitions inconsistently; rebuild the package to change them.
Static modem archives are position independent for shared-library consumers.
Warning flags remain project-local.

## Independent consumer check

[The package consumer](../../tests/package-consumer/consumer.cpp) links both
families in one process, opens the 2G stream without hardware and checks the
conversion helpers. It also pushes and reads a value record through the
header-only diagnostics queue, which applications can use independently of a
waveform. Its C translation unit checks the draft ABI header; the C++ consumer also
inspects a valid event envelope through the installed event helper.
The accompanying ale_usage program renders a bounded waveform and recovers
its word through arbitrarily sized audio chunks. The separate
[M110A round trip](../../examples/m110a-roundtrip/main.cpp) recovers the exact
payload from generated audio in three representative modes.

```sh
cmake -S tests/package-consumer -B consumer -DCMAKE_PREFIX_PATH=/relocated/prefix
cmake --build consumer --config Release
ctest --test-dir consumer -C Release --output-on-failure
```

## Radio dependency

RadioControl is a separate GPL-3.0-or-later source package with its own install
prefix. It is not required to decode or generate samples. Station adapters use
`find_package(RadioControl 0.1 CONFIG REQUIRED)` and
`RadioControl::RadioControl`. Transport, USB audio, operating-system services
and physical radio qualification remain application responsibilities.

## Compatibility and licensing

Existing public articles, examples and test assertions are retained alongside
the complete M110A receiver. The Common archive is built once for both families.
See [the M110A guide](../m110a/README.md) for the receive API and storage choices.

COPYING contains GPLv3. The project's SPDX expression is GPL-3.0-or-later,
matching the existing public repository. Third-party dependencies retain their
own licenses.
