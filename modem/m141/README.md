# 2G ALE: from audio samples to a link

This directory implements 2G automatic link establishment: word encoding,
8-FSK audio, reception, frame assembly, link exchanges and channel-quality
memory. The library processes samples and protocol state. The application
owns the radio, audio devices, operator permissions, clocks and scheduling.

Read the articles in this order:

1. [Words and frames](ale-2g-word-and-frame-explainer.md): addresses, repetition,
   conclusions and bounded frame construction.
2. [Coding and modulation](ale-2g-coding-and-modulation-explainer.md): Golay
   protection, interleaving, triple repetition and the audio waveform.
3. [Receiver](ale-2g-receiver-explainer.md): timing acquisition, hard and soft
   decoding, stream boundaries and estimated SNR.
4. [Framing and links](ale-2g-framing-and-link-explainer.md): complete identities,
   three-way handshakes, timeout handling and scan integration.

The [integration reference](../../docs/ale/usage.md) gives calling sequences,
ownership requirements and API examples. The
[installed-package example](../../tests/package-consumer/ale_usage.cpp)
renders a sounding and recovers its words without a radio. The
[standards notes](standards.md) separate waveform facts, implementation choices
and validation limits.

## Choosing an entry point

| Need | Entry point |
| --- | --- |
| Recover words from arbitrary audio chunks | `Ale2GReceiveStream` |
| Recover described frames with explicit input boundaries | `Ale2GReceptionDecoder` |
| Run a link protocol with an application clock | `Ale2GLinkStation` |
| Combine sample-driven reception and linking | `Ale2GStation` |
| Request scanning and periodic soundings | `Ale2GScanEngine` |
| Render a frame into existing storage | `render_ale_playback_into` |
| Rank channel observations | `Ale2GLqaMemory` |

Use one owner for each mutable object. A callback lends data for the duration
of the call; it does not transfer ownership. A `transmit` action requests work
from the application. It does not key a transmitter.

This public package covers 2G ALE. The presence of a source module or a passing
loopback test is not a claim of complete standards conformance, independently
measured sensitivity, or interoperability with every radio/controller.
