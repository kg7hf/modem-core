# M110A serial-tone package

The M110A package supplies a complete transmit and receive path for the
MIL-STD-188-110 serial-tone body modes. Applications can render a message to PCM,
decode a buffered capture, or feed live audio into the streaming receiver. The
library does not open an audio device, select a radio, key a transmitter, or
create worker threads.

Start with the [integration explainer](../../modem/m110a/package-integration-explainer.md).
The [receive API guide](receive-api.md) explains calls, storage lifetimes,
completion and failure handling. The [installed roundtrip example](../../examples/m110a-roundtrip/main.cpp)
renders real audio and checks recovered payload bytes in three modes.

## Scope and support

| Surface | Included behavior | Integration boundary |
| --- | --- | --- |
| Transmitter | Preamble, DTE byte framing, EOM, coding, interleaving, scrambling, probes, pulse shaping and 48 kHz PCM | Caller supplies every work and output buffer |
| Serial-tone modes | 75, 150, 300, 600, 1200 and 2400 bit/s with short or long interleave; uncoded 4800 bit/s with zero interleave | Obtain geometry from `body_block_plan`; do not infer it from a rate alone |
| Streaming receive | Audio front end, acquisition, equalization, soft metrics, deinterleaving, Viterbi decode and payload events | Caller owns workspace and a bounded synchronous event sink |
| Buffered receive | Whole-capture acquisition and payload decode, with per-burst diagnostics and optional iterative decoding | Hosted API; capture-sized allocation and synchronous processing |
| Iterative receive | Caller-backed turbo decoder, streaming window schedule, lane selection, capture-gap handling and completion jobs | Hosted orchestration requires retained audio, memory budgets and an application worker policy |
| Clock correction | Rebuild a first-pass reference, estimate clock difference and prepare a resampled second pass | Keep first-pass output when preparation fails; preparation alone does not decode |
| Optional input processing | CW tone cancellation and receive band limiting | Compile-time features; availability and configuration are separate |
| Existing article series | Original articles, demonstrations and tests remain available | Historical articles describe the stages available when written |

This package does not add a radio driver or an operating-system audio layer.
The existing shared waveform vocabulary, including its Appendix C/F entries,
remains available. An enum value is not a claim that every possible family has
a complete application in this package. The target documented here is
`Modem::M110A`.

Mode support means that the implementation accepts and processes these modes.
It does not establish a particular BER threshold, formal conformance,
interoperability with every modem, or a real-time deadline on a chosen board.
Those need their own named test conditions and measured results.

## Build and run

Use CMake 3.25 or newer and a C++23 compiler and standard library. The supplied
article programs use `std::print`; GCC 14 or newer and an appropriate Clang
standard-library installation are suitable starting points. The library builds
without exceptions and RTTI. Link through the supplied CMake targets so the
consumer receives the same runtime and feature definitions.

From a clone with the Catch2 submodule initialized:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMODEM_BUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
cmake --install build --prefix install
cmake -S examples/m110a-roundtrip -B build-roundtrip -DCMAKE_PREFIX_PATH="$PWD/install"
cmake --build build-roundtrip
ctest --test-dir build-roundtrip --output-on-failure
```

For a multi-configuration generator, build, test and install the same
configuration with `--config Release`, `-C Release` and `--config Release`,
respectively. Use an absolute installation prefix when configuring the separate
example. On PowerShell, obtain it with `(Resolve-Path install).Path`.

The installed example depends only on `find_package(ModemCore 0.3 CONFIG
REQUIRED COMPONENTS M110A)` and `Modem::M110A`. It opens no hardware. A
successful run checks exact bytes and EOM recovery for clean 600S, 2400S and
4800Z waveforms, including the sample conversion and acquisition stages.

`MODEM_BUILD_TESTS=OFF` omits Catch2 tests. The historical article demo
programs still build. `MODEM_ARTICLE_DATA=ON` separately fetches the article
recordings described in the existing article-data guide; generated roundtrip
tests do not require those recordings.

## Feature options and memory

| Option | Default | Consequence |
| --- | --- | --- |
| `M110_BODY_RECEIVER_CIR_ENGINE` | ON | Enables the model-based equalizer and hosted buffered, iterative and completion APIs |
| `M110_CW_TONE_CANCELLER` | ON | Compiles the optional pre-mix CW cancellation stage |
| `M110_RECEIVE_BAND_LIMIT` | ON | Compiles the optional receive band-limiting stage |
| `MODEM_COVERAGE` | OFF | Adds compiler coverage instrumentation to project targets on supported GNU/Clang builds |

These options affect public class layouts. Rebuild consumers when changing
them. Do not copy individual headers into a consumer compiled with different
macro definitions.

The allocation-free receive surface is `BodyReceiveStream` plus its caller
workspace. The caller-backed `TurboBurstDecoder` also takes explicit storage,
but its memory and processing cost differ substantially. The higher-level
`decode_serial_burst`, `StreamingBurstDecoder` and second-pass helpers use
dynamic storage. They are suitable for a hosted receive worker or a sufficiently
provisioned target whose memory and scheduling have been measured. They are not
a promise that every receive strategy fits a small microcontroller or an audio
interrupt.

## What the tests establish

The original article tests remain in place. Added suites exercise whole-burst
payload recovery, receive termination, window and message-end decisions,
streaming scheduling and iterative decoding. The roundtrip program also builds
as a separate installed-package consumer.

Inspect individual test inputs before quoting a result. A clean loopback checks
integration and bit recovery under that condition. A deterministic noisy or
multipath case checks the stated channel, SNR and seed. Neither substitutes for
a statistical BER campaign or an independent transmitter interoperability test.
Probe error and re-encode mismatch are internal measurements, not ground-truth
BER on an unknown message.

## Reading order

1. [Package integration](../../modem/m110a/package-integration-explainer.md):
   select a receive surface, render audio, own buffers and handle results.
2. [Receive API guide](receive-api.md): per-call contracts and useful sequences.
3. [Streaming receiver](../../modem/m110a/receiver-orchestration-explainer.md):
   sample flow, DCD, events and discontinuities.
4. [Hosted decoder and completion](../../modem/m110a/streaming-decoder-and-completion-explainer.md):
   windows, worker jobs, held output and delivery.
5. [Signal Path articles](../README.md): the preserved article series.
6. [Transmitter and DSP](../../modem/m110a/transmitter-and-dsp-explainer.md),
   [waveform and scrambler](../../modem/m110a/body-waveform-and-scrambler-explainer.md),
   [audio front end](../../modem/m110a/audio-front-end-explainer.md),
   [acquisition](../../modem/m110a/synchronization-and-acquisition-explainer.md),
   [equalizer](../../modem/m110a/receiver-core-equalizer-explainer.md), and
   [demapper and deinterleaver](../../modem/m110a/demapper-and-deinterleaver-explainer.md):
   stage-level explanations.

The article-era statement that payload decoding is still to come describes that
earlier article snapshot. The current package includes the receive APIs listed
above. Use this guide and the current headers for integration, and the articles
for the progression through the underlying algorithms.

Source and package licensing is GPL-3.0-or-later; see [COPYING](../../COPYING).
