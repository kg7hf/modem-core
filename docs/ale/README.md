# 2G ALE core

## 1. Purpose

This package supplies 2G Automatic Link Establishment algorithms and station
logic to both hosted and embedded applications. It does not contain a UI,
serial-port driver, USB audio driver or scheduler.

## 2. High-level view

Audio enters the receiver; decoded words become frames; frames drive station
and link state. The transmit path reverses that direction: a frame becomes
coded symbols and then audio. Applications perform radio and audio operations
requested by station logic and report their outcomes.

## 3. Plain-language explanation

The core recognizes the station addresses and messages heard on a radio
channel and selects the next protocol step. The application supplies the radio and
sound device. Sample progress advances the integrated station clock; the
lower-level scan and link APIs accept explicit monotonic time. Sharing the core keeps the protocol the same
whether the operator uses a PC or an embedded controller.

## 4. Module boundaries

| Area | Headers |
| --- | --- |
| Profile and word coding | modem/m141/profiles, words, fec |
| Tone synthesis and bounded transmit rendering | modem/m141/modulation |
| Streaming receive and frame assembly | modem/m141/rx |
| Link and station state | modem/m141/link, station |
| Scan and channel quality memory | modem/m141/scan, lqa |
| Messages, block data and protection | modem/m141/orderwire, lp, aqc |

Public 188-110A/B remains in modem/m110a. Neither family depends on the other.
Both use modem/common.

## 5. Data flow

The 2G profile uses 48 kHz float audio, eight tones and 125 symbols per second.
Transmit rendering accepts caller-owned sample and symbol spans. The receiver
accepts arbitrary block sizes, with sample continuity maintained by its owner.

## 6. Ownership and memory

Use one owner for each stateful receiver or station. Streaming decoder storage
is substantial: give it explicitly budgeted static or owned storage rather than
a small task stack. The bounded render API does not allocate. Host convenience
rendering in ale_tx_render_host.hpp can allocate; it is not the embedded
sample-path API.

## 7. Timing and discontinuities

The application owns clocks and hardware completion. A successful render is
not a transmission, a queued audio write is not drained playback, and a CI-V
write is not confirmed radio state. Fence channel, source and gain changes so
samples and noise baselines do not cross unrelated receive contexts.

## 8. Failure handling

Check Status and Result before using output. A render that cannot fit the
provided storage is rejected. Do not key the radio before waveform preparation
and the application's transmit checks complete. Hardware failure recovery
belongs in the radio/audio adapter and station integration.

## 9. Usage and API

[The usage reference](usage.md) describes the receive, render, frame, scan, link and station entry points.
The [four algorithm explainers](../../modem/m141/README.md) follow the data
from words through coding and audio to accepted protocol frames. Public
headers describe each type and its remaining operations. [The package guide](packages.md) gives build and link instructions.
The existing 110 articles and examples remain unchanged.

## 10. Tests

The package retains the existing article test bench and adds the selected 2G unit,
render, receiver, framing, link-lifecycle, linked-message and tone-SNR tests.
Imported test helpers are isolated under tests/ale_import. They are not installed.

## 11. Performance

Host regression success does not establish real-time capacity on an MCU.
Measure the selected decoder configuration, buffer sizes, acquisition workload
and scheduling overhead on the intended target. Sensitivity and interoperability
measurements need named channel conditions, configurations and test endpoints.
The included tests check algorithm behavior and protocol transitions.

## 12. Standards and scope

Code comments refer to MIL-STD-188-141D Appendix A and FED-STD-1045A. The
library implements 2G ALE. That does not establish
conformance to every option or edition of either standard. 3G/4G and other
modem families remain outside the ALE library.

## 13. Application boundary

The core package includes the algorithms, station logic, explainers, API
reference and runnable examples. A terminal or firmware application supplies
hardware drivers, operating-system integration and operator controls. Its
hardware behavior and timing need qualification on the intended system.
