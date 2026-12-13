# Integrating the M110A package

## 50K view

The transmit entry point accepts DTE bytes and produces mono 48 kHz floating-point
audio. The receive entry points accept that same audio domain and produce bytes
plus information about acquisition, message termination and errors.

There are two practical starting points. Use `decode_serial_burst` when a
complete recording is already available. Use `BodyReceiveStream` when audio
arrives continuously and storage must be controlled by the application. Add
`StreamingBurstDecoder` only when the application also needs the hosted
iterative and completion policies.

The receiver does not turn a radio on or off. PCM delivery, timestamps, sample
loss, PTT sequencing and output-device drain belong to the application and its
drivers. The library's end-of-message decision is about decoded data. It is not
an observation that a transmitter has unkeyed.

## Detailed view

### Start with a mode and a plan

A `BodyMode` combines `DataRate` and `BodyInterleave`. A short interleaver
holds 0.6 seconds of body symbols; a long one holds 4.8 seconds. These durations
do not include the preamble, EOM, coding flush or pulse-shaping tail. Obtain the
complete transmission size from `body_transmission_plan`.

```cpp
using modem::common::BodyInterleave;
using modem::common::DataRate;
using modem::m110a::BodyMode;

const BodyMode mode{DataRate::bps600, BodyInterleave::short_block};
const auto planned = modem::m110a::body_transmission_plan(mode, payload.size());
if (!planned)
{
    return planned.error();
}
const auto& plan = planned.value();
```

Here `payload` is a caller-owned byte span. DTE octets enter least-significant
bit first. Do not manually reverse bytes, append EOM, or add convolutional-code
flush bits before calling the transmission renderer; it performs that framing.

The returned plan reports:

| Field | Unit and use |
| --- | --- |
| `payload_bits` | Input bits |
| `framed_bits` | Bytes of bit-valued scratch required for framed input |
| `body_blocks` | Number of interleaver blocks |
| `preamble_symbols` | Number of preamble symbols |
| `transmitted_symbols` | Total tribits, including preamble and body |
| `audio_samples` | Number of mono PCM samples |
| `block.coded_bits` | Entries in each coded-bit/interleaver work buffer |

A bit span stores one bit per byte. It is not a packed-byte buffer. This matters
when allocating scratch: `framed_bits` entries require that many bytes, not one
eighth as many.

### Render into caller-owned buffers

Supply distinct buffers for framed bits, transmitted tribits, coded bits,
interleaver matrix, interleaved bits and audio. The runnable
[roundtrip example](../../examples/m110a-roundtrip/main.cpp) allocates these from
the plan using vectors. A fixed-capacity application can instead check the plan
against its preallocated arrays and pass the used prefixes.

```cpp
const auto rendered = modem::m110a::generate_body_transmission_audio(
    plan, payload,
    {framed_bits, transmitted_tribits, coded_bits, matrix, interleaved_bits},
    audio);
if (!rendered.is_ok())
{
    return rendered;
}
```

The span names above refer to caller buffers sized from the preceding table.
The renderer borrows them for the call and allocates no storage. Keep input and
work buffers alive until it returns. Do not overlap work fields; multiple stages
need different fields at the same time.

A successful status means the PCM was generated. The application must still
apply its output level policy and deliver samples to a device without clipping,
gaps or duplication. Complete radio preparation before beginning playback.
Unkey only after the output driver's defined drain condition.

### Decode a complete capture

The simplest hosted receiver call is:

```cpp
const auto decoded = modem::m110a::decode_serial_burst(capture);
if (!decoded)
{
    return decoded.error();
}
const auto& received = decoded.value();
if (!received.eom_found)
{
    // Retain or label an incomplete reception according to application policy.
}
```

`capture` is mono 48 kHz float PCM with one burst near its beginning. Default
acquisition searches starts within 1200 symbols, or 0.5 seconds, of the capture
origin. If a capture contains a longer lead-in, set
`SerialBurstDecodeOptions::acquisition_start_symbols` deliberately. The
decoder does not search an arbitrary day's recording by default.

The result owns its payload vector. It separately reports whether acquisition
succeeded, whether EOM was found, how many EOM bit errors were accepted, how many
blocks were processed, carrier offset, geometry and probe diagnostics. A
successful `Result` is not a substitute for checking message completeness.

This call is synchronous and uses allocation proportional to the recording.
A long capture can consume considerable memory and processing time. Run it in a
receive worker, not in a device callback or interrupt. Check application capture
limits before invoking it. `noexcept` means exceptions do not escape; it does
not turn allocation failure into an ordinary `Status`.

### Receive continuously

Create `BodyReceiveStream`, its `BodyReceiveWorkspace` backing storage and
a `BodyReceiveEventSink`. Initialize once, then feed audio in order using
`process_audio_block`. The stream advances acquisition, preamble training,
equalization and decoding across calls.

The sink receives `dcd_asserted`, `decoded_data`, `dcd_released`, fault
and diagnostic events. Every data event contains at most 64 payload bytes.
Copy or consume an event before returning; do not retain a pointer to the event.
A success return from the sink means that event was accepted. Rejected data
causes an explicit overflow. A rejected terminal release is retained for retry;
the receiver can remain in tail even when a processing or abort call returns
success. See the event-specific rules in the receive API guide.

The [streaming explainer](receiver-orchestration-explainer.md) shows the owner
layout and ordering. Keep receiver calls on one serialized execution context.
If another task displays or logs events, transfer copied events through a
bounded application queue. The queue's capacity and overflow policy belong to
that integration.

### Add iterative decoding only at the correct boundary

The streaming receiver can expose early/on-time complex samples through
`BodyReceiveBurstTap`. The hosted decoder uses retained samples, channel
seeds and completed-block notifications to run iterative windows and whole-burst
completion work. Its improved estimate may arrive after the lower-level
receiver has released DCD.

That work has a different lifetime from the audio callback. Preserve the sample
indices, gain adjustments, burst identity and capture window that belong to it.
Do not infer completion from `data_carrier_detected() == false`; the hosted
decoder can still owe a final output or a completion job.

The [completion explainer](streaming-decoder-and-completion-explainer.md)
describes plan/run/commit and shutdown ordering. Start with buffered decode or
the allocation-free stream unless the application needs that orchestration.

## Plain-language view

The transmitter first calculates how much room it needs, then writes the
complete waveform into that room. The receiver either processes a complete
recording or keeps enough state to process successive pieces. Its results say
both what bytes were recovered and how the reception ended.

The application still has to provide uninterrupted audio, sufficient storage and
somewhere to put decoded messages. If audio is lost, say so. Joining the remaining
samples as if nothing happened can turn a device problem into incorrect data.

## Errors and diagnostics

`Status::is_ok()` checks a status. `Result<T>::has_value()` or its explicit
boolean conversion checks a value-or-error result. Read `value()` only after
that check. Reading a failed result invokes the library's critical-error path.

Keep these quantities distinct:

- Probe error compares received known symbols with the expected probes.
- Re-encode mismatch compares received coded decisions with a re-encoding of
  the decoder output.
- EOM error is the number of differing bits in the accepted end marker.
- BER requires a known transmitted bit sequence and a defined counting interval.

The first three are useful receiver measurements. They are not interchangeable
with a measured BER of an unknown message.

## Changes and regression checks

When changing framing or modulation, run the preserved transmit golden and
article tests. When changing receive behavior, also run the imported M110A
release suites and the exact-byte roundtrip. When changing installed targets or
compile-time options, build the separate installed example to catch missing
libraries, headers or layout definitions.

A new DSP result should be reported with its mode, channel, SNR convention,
payload length and test input. Avoid comparing isolated successful decodes from
different conditions as a performance ranking.
