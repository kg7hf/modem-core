# M110A receive API guide

All names below are in `modem::m110a` unless qualified. Include the named header
and link `Modem::M110A`. The signatures in the headers remain authoritative.
Examples in this guide show call order; application queue and worker functions
are application responsibilities.

## Transmit planning and rendering

Header: [transmitter.hpp](../../modem/m110a/transmitter.hpp).

### `body_transmission_plan(mode, payload_bytes)`

Returns `Result<BodyTransmissionPlan>` for a complete transmission. `mode`
selects the rate and interleave; `payload_bytes` is the number of input DTE
octets. A valid plan sizes the preamble, framed bits, body blocks, symbols and
PCM output. An unsupported mode or an invalid size returns a failure status.

Coded rates from 75 through 2400 bit/s require short or long interleaving.
Only uncoded 4800 bit/s accepts zero interleaving. An unsupported pairing
returns `invalid_configuration` before rendering; `body_designators`,
`body_block_plan` and `interleaver_for` apply the same rule.

Check the result before reading its value. Use its sizes for the buffers
described in the [integration explainer](../../modem/m110a/package-integration-explainer.md).
Retain the plan with that payload and mode; do not change individual geometry
fields to make a different message fit.

### `generate_body_transmission_audio(plan, payload, scratch, audio)`

Renders the complete waveform to a mutable float span. `payload` is a byte
span; `scratch` is a `BodyTransmissionScratch` containing five separate
mutable bit/tribit spans. `audio` must hold `plan.audio_samples` samples.

Returns `Status`. Check `is_ok()`; an undersized buffer or inconsistent
plan/input cannot be treated as a partial successful waveform. Storage is
borrowed only during the call, and the function allocates no memory.
The [runnable example](../../examples/m110a-roundtrip/main.cpp) supplies all
buffer fields and checks the result.

## Buffered receive

Header: [serial_burst_decode.hpp](../../modem/m110a/serial_burst_decode.hpp).
Requires `M110_BODY_RECEIVER_CIR_ENGINE`.

### `decode_serial_burst(audio, options = {})`

**Purpose.** Decode one buffered serial-tone burst into owned payload bytes.

**Parameters.** `audio` is mono float PCM at 48 kHz. Its capture should include
the burst preamble and transmitted body. Exact output from
`generate_body_transmission_audio` is sufficient: the receiver supplies its own
80-sample matched-filter group delay as zero input. This drains the filter but
does not replace missing transmitted symbols. `options` selects
the equalizer, acquisition search extent and whole-burst policies.

For a burst late in a recording, `acquisition_start_symbols` must cover its
preamble position. Carrier mixing uses an integer index modulo its 80-sample
period; it does not convert the entire recording's sample index to a float angle.

**Return.** `Result<SerialBurstDecodeResult>`. Failure to acquire or recognize
a supported mode returns an unavailable status. On success inspect
`eom_found` and `eom_bit_errors` as well as `payload`.
The payload and diagnostic vectors belong to the returned result.

**Execution.** Synchronous. Audio is borrowed until the call returns.
Work storage is dynamically allocated, including storage proportional to
capture length. Do not call it in a real-time callback, and do not assume
`noexcept` makes memory exhaustion recoverable through `Result`.

**Options.** `equalizer_engine` defaults to `cir_mmse`.
`turbo_payload` defaults to false and enables the iterative payload path for
coded modes when requested. The 4800 bit/s whole-burst policies
`data_aided_reanchor`, `geometry_race`, `sequence_detector` and
`single_path_gate` default to true. Acquisition searches preamble starts in
the first `acquisition_start_symbols` symbols, 1200 by default.

```cpp
modem::m110a::SerialBurstDecodeOptions options{};
options.turbo_payload = true;
const auto decoded = modem::m110a::decode_serial_burst(capture, options);
if (!decoded)
{
    return decoded.error();
}
const auto& result = decoded.value();
// Copy result.payload to the application's message store.
// Record result.eom_found separately from successful acquisition.
```

The snippet belongs in a status-returning receive worker. It does not contain
an application delivery policy; choose how incomplete receptions are displayed
and retained.

## Allocation-free streaming receive

Header: [body_receive_stream.hpp](../../modem/m110a/body_receive_stream.hpp).

### `BodyReceiveStream::initialize(config, workspace)`

**Purpose.** Initialize or reinitialize receiver state against caller storage.

**Parameters.** `config` controls acquisition, timing, payload limits, EOM and
loss-of-lock behavior. `workspace` contains typed spans that must remain valid
and exclusively owned by this receiver until it is reinitialized or destroyed.

| Workspace field | Element type | Checked storage requirement |
| --- | --- | --- |
| `half_symbol_ring` | `IQSample` | Power of two, at least 4096 |
| `training_half_symbols` | `IQSample` | `2 * maximum_training_symbols` |
| `symbol_scratch` | `IQSample` | `maximum_training_symbols + 16` |
| `expected_tribits` | `uint8_t` | `maximum_training_symbols` |
| `frame_window` | `IQSample` | 160 |
| `equalized_scratch` | `IQSample` | 64 |
| `metric_bank` | `int8_t` | `2 * body_scratch_max.coded_bits` |
| `viterbi_window` | `uint64_t` | 32 through 145 entries; 96 is the reference size |

The traceback delays each decision by its size minus one; this must fit the
144 transmitted flush bits after EOM. A larger span returns `invalid_argument`
instead of losing the final payload. A larger backing array can be passed as
an explicit shorter span; initialization never silently resizes it.

The examples and tests commonly use an 8192-element half-symbol ring for
additional retained history. Use named geometry constants instead of reproducing
mode tables in application code. Allocate large owners in persistent storage;
an automatic variable on a small task stack is still a stack allocation.

**Return.** `Status`. Invalid configuration or workspace returns
`invalid_argument`. Requesting a channel seed when its engine was compiled
out returns `unavailable`. Check initialization before accepting audio.

**State.** Reinitialization starts a new search and resets counters and stream
positions. An installed burst-tap pointer survives initialization. Reinitialize
only after serializing with outstanding processing and observers.

### `process_audio_block(captured, sink)`

Feeds ordered mono 48 kHz float samples. The implementation divides input into
internal strides; callback chunk boundaries do not define symbol or interleaver
boundaries. A larger input span still requires proportionally more synchronous
work. Choose bounded device blocks and measure worst-case processing time.

Returns `Status`. Before initialization it returns `unavailable`. Check
every call. The receiver borrows the input only during the call and emits events
synchronously through `sink`.

Use one serialized owner for receiver calls. The class does not create a thread
or lock concurrent calls. A sink must not block, open a transport, or perform
unbounded work. Copy each accepted event into application storage before
returning success.

### `BodyReceiveEventSink::on_event(event)`

Implement this virtual function to accept `BodyReceiveEvent` values.
`decoded_data` uses the first `event.size` bytes of its 64-byte payload.
`dcd_asserted`, `dcd_released`, `fault` and `diagnostic` carry state and
fault information.

Return success only after consuming or copying the event. For data events, rejection reports a receive overflow rather than a general
retry request. Terminal `dcd_released` is the exception: the stream retains
the tail state and retries that release until the sink accepts it. Diagnostic
and fault notifications can be best effort. Check the event type when defining
queue admission and reserve room for lifecycle events. Keep the
sink alive for each processing call. Do not delete objects through this
non-owning interface.

The [streaming explainer](../../modem/m110a/receiver-orchestration-explainer.md)
shows a bounded sink and owner.

### `abort_burst(sink, reason)`

Requests the end of an active burst in producer order, including pending final
data and release. Use it when application transmit arbitration requires receive
to stop. It does not key or unkey the radio.

A successful status does not prove that release was accepted. If the sink
rejects `dcd_released`, the method can return success while the receiver
remains in `tail`. Make queue capacity available, then arrange a later
`abort_burst` retry with the same reason or continue ordinary processing.
Observe an accepted release event or the resulting search state before treating
the receive lifecycle as complete. Do not spin on retries inside the callback.

### `notify_discontinuity()`

Marks the current synchronization invalid. The next processing call explicitly
releases an active burst and restarts acquisition. Use it when input continuity
has been lost and the integration cannot support a qualified recovery attempt.

### `notify_capture_gap(estimated_missing_frames, position_lower_bound_frames = 0)`

Reports a gap while permitting probe-based relock of an active burst.
Both arguments count 48 kHz audio frames. The estimate and independent
device-position lower bound are different measurements; a zero lower bound
means only timing or a flag reported the gap. Do not invent missing samples or
claim uninterrupted input. Observe the relock/failure counters and burst end.

### `set_burst_tap(tap)` and `burst_tap()`

Install, read or remove a borrowed optional observer pointer. A non-null tap
receives per-symbol callbacks and burst events and must outlive its installation.
Install or remove it on the receiver's serialized owner, outside concurrent
processing. Passing null removes it.

A tap is for retained-sample or diagnostic integration. It adds synchronous
per-symbol work; keep callbacks bounded. `initialize` preserves the pointer.

### State and diagnostic accessors

`state()` returns search/acquire/preamble/body/tail.
`data_carrier_detected()` is true in body or tail.
`counters()` reports cumulative receiver events since initialization.
`frontend_clipped_samples()` reports observed input clipping.
`frontend_timing_rate()` and `frontend_timing_rate_mode()` describe the
timing tracker.
`last_cycle_sample()` is meaningful when a cycle-counter callback was supplied.
`last_anchor_report()` records the last committed acquisition.

Read them on the same serialized owner or copy a snapshot for other tasks.
References returned by accessors are views of mutable receiver state, not
independently synchronized snapshots.

## Caller-backed iterative decode

Header: [turbo_burst_decoder.hpp](../../modem/m110a/turbo_burst_decoder.hpp).
Requires the CIR feature.

### `turbo_burst_layout(plan, block_capacity)`

Returns `Result<TurboBurstLayout>` describing the caller storage required for
the selected body plan and maximum block count. Size every workspace and output
span from the result. Check the result before allocation or configuration.
Increasing block capacity increases memory requirements; it is an application
bound, not a request to consume missing blocks.

### `TurboBurstDecoder::configure(inputs, storage, options)`

Configures one burst using its trained channel seed, equalizer geometry, body
plan, block capacity and preamble tail. `storage` supplies a
`TurboEqualizerWorkspace`, decoded-bit and equalized-symbol spans, and a
caller-owned `TurboEqualizer` instance.

Returns a status after validating the geometry, seed, options and spans.
Configuration also resets the engine's memoized pass state. The engine, buffers
and spans must remain valid and unmodified by other owners throughout decode.
The wrapper itself allocates no storage.

### `probe(half_symbols, first_body_symbol, block_count)`

Performs a search pass and EOM check over the available prefix of body blocks.
The T/2 input layout is early then on-time: the on-time sample for body symbol
`k` is at `2 * (first_body_symbol + k) + 1`.

Returns `Result<TurboBurstProbe>`. Successive probes may increase
`block_count` and reuse earlier work. Preserve the input coordinate system,
previous samples, body offset and workspace while relying on that reuse.
Retain the required look-ahead samples if matching batch results matters.

### `finish(half_symbols, first_body_symbol, block_count, eom_found)`

Runs the final iterations and determines the payload boundary.
`eom_found` records whether a preceding search found an end marker.
Returns `Result<TurboBurstResult>`; check both operation status and the
reported message boundary.

After success, read `payload_octets()` and call
`copy_payload(first_octet, destination)` to copy bytes. Calling
`copy_payload` before a finished result returns `invalid_configuration`;
requesting beyond its payload returns `invalid_argument`.

### `decode_body_burst_turbo(decoder, half_symbols, first_body_symbol, available_blocks)`

Convenience schedule for a fully buffered burst. It probes increasing block
counts, stops the search at EOM or the supplied limit, then calls `finish`.
Configure the decoder first; `available_blocks` must fit the configured
capacity. Returned diagnostics do not remove the need to handle missing EOM.

### Iterative result accessors

`is_configured()` and `is_finished()` expose lifecycle state.
`layout()`, `options()` and `result()` return the stored values.
`decoded_bits()` and `equalized_symbols()` return borrowed views after
finish and empty spans before it. `payload_octets()` returns zero before
finish. A later probe or configuration can overwrite the backing data;
copy results before reusing the decoder.

## Second-pass preparation

Header: [two_pass_receiver.hpp](../../modem/m110a/two_pass_receiver.hpp).
Requires the CIR feature.

### `prepare_second_pass(capture, first_pass, options, workspace, resampled)`

Reconstructs the reference waveform from a first-pass result, measures the clock
difference and writes resampled capture audio. `first_pass` supplies mode,
payload, completeness, completed-block count and optional capture-relative
preamble/end positions. `resampled` must have the same number of samples as
`capture`.

Returns `Result<SecondPassReport>`. Wrong output length or an unusable rebuild
returns `invalid_argument`. Missing alignment or a clock estimate that does
not converge returns `unavailable`; retain the first-pass result in that case.
Other measurement errors propagate.

`TwoPassWorkspace` owns dynamic work buffers. `reference_audio()` and
`clock_reading()` expose borrowed diagnostic views until the workspace is
reused. A clock reading may exist even when convergence failed.

This function prepares audio only. The application must decode that audio and
apply its selection policy. It must not replace a usable first-pass message just
because resampling succeeded. Keep `clock_offset_ppm` at its default zero
outside deliberate test experiments.

## Hosted scheduling and completion

The [hosted completion explainer](../../modem/m110a/streaming-decoder-and-completion-explainer.md)
covers `StreamingBurstDecoder` calls, threading and output lifetimes. Its
methods are an orchestration API over the receive algorithms above. They do not
provide an operating-system scheduler or device backpressure by themselves.

### `validate_streaming_burst_options(options)`

**Purpose.** Check hosted decoder history geometry before construction.

**Parameter.** `options` is a borrowed `const StreamingBurstDecoderOptions&`.
Its `history_symbols` must be a nonzero power of two, with storage for twice
that many `IQSample` objects representable by `size_t`.

**Return.** `Status::success()` for valid geometry, or `invalid_argument`.
The call is `noexcept`, performs no allocation and does not modify the options.
It does not guarantee that host memory allocation will succeed.

**Use.** Validate settings before constructing `StreamingBurstDecoder`, on the
owner thread. The constructor treats invalid options as a precondition failure
and calls `critical_error` before history allocation. The
[construction example](../../modem/m110a/streaming-decoder-and-completion-explainer.md#construct-and-retain)
shows returning the status to the caller before constructing the owner.

### `SerialBurstAudioCapture::written()`, `dropped()` and `copy(first, last, out)`

`written()` is the absolute input position since `configure()`, including held
loss. `dropped()` is a cumulative statistic; never use it to shift that timeline.
`copy()` returns a contiguous retained range and its loss flags. The latest held
loss can set `dropped`, and older unavailable data sets `truncated`. These flags
describe the requested window; an earlier overflow does not permanently mark
later windows as dropped.

For loss diagnostics through the requested end, first observe `written()` on the
consumer and use `last <= observed_position`. That acquire read makes the
producer's gap metadata visible through the boundary. This is not a blanket precondition
on `copy`: requests beyond the observed position remain legal and return the
available contiguous range. However, `dropped == false` cannot certify the
unobserved suffix while a producer is in flight. A shortened returned end does
not necessarily set `truncated`, which describes removal of a prefix. Always
check and forward the returned bounds as well as both flags.

For example, after a 64-sample ring holds `[0, 64)` and drops `[64, 96)`, its
position is 96 and its drop count is 32. Release the hold and push 16 samples:
`copy(96, 112, out)` returns all 16 with both flags false. A request spanning the
hole stays incomplete. Read/copy may overlap the single producer; configure
requires both owners to be stopped, and hold/release belong to the producer.
