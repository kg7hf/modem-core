# 2G ALE integration reference

This reference describes the main receive, transmit, link and scan entry
points. These objects do not open devices, select radio frequencies or
grant transmit permission. See the [four implementation explainers](../../modem/m141/README.md)
for the algorithms and the [package guide](packages.md) for build integration.

All code below uses C++23. Unqualified ALE types are in `modem::m141`;
`Status`, `StatusCode` and `Result<T>` are in
`modem::common`. Function fragments omit application scheduling and
device adapters unless those are the subject of the example.

## Ownership and error handling

Use one serialized owner per mutable receiver, link station or scan engine.
These classes do not synchronize concurrent calls. Keep blocking I/O,
logging, file access and UI work outside their callbacks.

A `Status` is successful when `is_ok()` is true.
A `Result<T>` has a value when `has_value()` or its explicit bool
conversion succeeds. Read `value()` only after that check; invalid
access invokes the library's critical-error path, not an exception.
Read `error()` on failure.

Input spans are borrowed for the duration of a call. Outgoing frame spans,
address views and reception references point into their owner's storage.
Copy the fields needed by another task before returning from a callback
or advancing the owner.

## Ale2GReceiveStream::open

**Header:** [receive_stream.hpp](../../modem/m141/rx/receive_stream.hpp).

```cpp
Status open(const Ale2GReceiveOptions& options, Ale2GWordSink* sink) noexcept;
```

**Purpose:** configure a word receiver and initialize its state.

**Parameters:** `options` selects the engine and acceptance policy;
`sink` receives each accepted word inside `process_audio`. A null
sink still updates statistics. A non-null sink must outlive every
processing call.

**Result:** check the returned status before supplying samples. The
current implementation initializes the stream without dynamic allocation.

**Example:** the complete [installed-package example](../../tests/package-consumer/ale_usage.cpp)
implements `Ale2GWordSink::on_word` and counts only exact matching
`TWAS ABC` words. A minimal setup is:

```cpp
static modem::m141::Ale2GReceiveStream receiver;
const auto opened = receiver.open({}, &word_sink);
if (!opened.is_ok())
{
    return opened;
}
```

Here `word_sink` is an application-owned `Ale2GWordSink`
implementation and the enclosing function returns `Status`.
Static storage is one option for avoiding a large task-stack allocation;
it is not a concurrency guarantee.

## Ale2GReceiveStream::process_audio

```cpp
void process_audio(std::span<const float> samples) noexcept;
```

**Purpose:** consume contiguous 48 kHz mono audio. Chunk boundaries need
not coincide with symbols. Empty input is allowed.

**Ownership:** samples may be reused after return. The callback receives
a borrowed `const Ale2GReceivedWord&`; copy it if it must outlive
the callback. Do not reenter this receiver from its sink.

**Result:** accepted words arrive at the sink and counters are available
through `statistics()`. Lack of words is not an API error. It may
mean silence, acquisition or rejected candidates.

**Example:**

```cpp
// Execute on the receive owner after open succeeds.
receiver.process_audio(input_block);
```

This interface has no maximum caller chunk size. The higher-level
`Ale2GReceptionDecoder` below deliberately limits each call to
4096 samples. Neither interface repairs dropped samples.

## Stream resets and measurement fences

**Header:** [receive_stream.hpp](../../modem/m141/rx/receive_stream.hpp).

| Function | Effect | Typical use |
| --- | --- | --- |
| `reset()` | Clears timing/tracker/history, statistics, sample cursor and noise learning; keeps options and sink | Unrelated capture or changed receive channel |
| `release_alignment()` | Returns to timing search while retaining configuration, statistics and quiet learning | Recognized end of a burst |
| `invalidate_snr_baseline()` | Clears measurement history without resetting decode timing or input cursor | Known gain change on continuous input |
| `clear_snr_baseline_seed()` | Drops an imported seed | Explicit cache withdrawal |

All return void and allocate no application buffer.
Clearing an imported seed does not invalidate a baseline already selected
for the current burst; use the explicit measurement fence for that.
`release_alignment` is a no-op before open or while searching.

A reset at the word level must be coordinated with any separate frame
assembler. Otherwise a new stream could complete an old partial address.
Prefer the reception adapter's `notify_gap` when whole-frame handling
is required.

```cpp
// A gain change does not imply missing samples.
receiver.invalidate_snr_baseline();

// A different channel is a new signal history.
receiver.reset();
// Also reset/fence the application's frame state before new-channel input.
```

## Ale2GReceptionDecoder::open

**Header:** [reception_decoder.hpp](../../modem/m141/rx/reception_decoder.hpp).

```cpp
Status open(Ale2GReceptionSink& sink, std::uint64_t segment = 1U) noexcept;
```

**Purpose:** initialize a receiver plus described-frame adapter.

**Parameters:** `segment` must be nonzero. The sink supplies
`on_reception` and `on_discontinuity`, both returning `Status`.
An open decoder cannot be opened again until `finish`.

**Result:** invalid segment or already-open state returns
`invalid_argument`. No device is opened.

**Example:**

```cpp
modem::common::Status begin_receive(
    modem::m141::Ale2GReceptionDecoder& decoder,
    modem::m141::Ale2GReceptionSink& sink)
{
    return decoder.open(sink, 1U);
}
```

The sink's `on_reception` receives origin/destination views, a frame
pointer and details pointer valid for that callback only. Classify
`partial_frame` separately from a complete sounding or call.

A sounding whose final address word is full needs an observed end: address fill,
the maximum address length, a fixed special pattern, or an adjacent following
element. Otherwise its surviving prefix is a `partial_frame`, not a confirmed
station identity. Repeated short soundings remain valid, and a partial final
repeat does not replace an earlier confirmed full identity. The assembler exposes
this uncertainty as `Ale2GFrameElement::end_unconfirmed`.

This additional check applies to soundings. Addressed calls and replies retain
the existing chain-integrity rule because a valid 3/6/9/12-character reply may
end without fill or a repeated conclusion. Such a reply cannot always be
distinguished from an address with a lost tail. Rebuild library consumers after
updating this public C++ frame structure; the ALE wire format is unchanged.

The `deliverable` flag is a protocol eligibility hint, not permission
to transmit without validating the exchange.

## Ale2GReceptionDecoder::process_audio

```cpp
Status process_audio(std::span<const float> samples) noexcept;
```

**Purpose:** consume at most `maximum_input_samples` (4096) contiguous
48 kHz mono samples per call.

**Result:** before open, returns `unavailable`. Oversize input or a
source-position overflow returns `invalid_argument`. It also returns
latched publication failures from the sink.

A sink result of `busy` is not latched, but the adapter has no retry
queue for that reception. Provide adequate application storage or count
the loss explicitly. Other sink errors remain visible in subsequent
decoder status returns.

**Example:** split a larger application span without losing continuity:

```cpp
modem::common::Status consume(
    modem::m141::Ale2GReceptionDecoder& decoder,
    std::span<const float> samples)
{
    while (!samples.empty())
    {
        const auto count = std::min(
            samples.size(),
            modem::m141::Ale2GReceptionDecoder::maximum_input_samples);
        const auto status = decoder.process_audio(samples.first(count));
        if (!status.is_ok())
        {
            return status;
        }
        samples = samples.subspan(count);
    }
    return modem::common::Status::success();
}
```

Include `<algorithm>` and `<span>` for this fragment.
Splitting a span does not yield to another task by itself; select a
processing schedule appropriate to the device's deadlines.

## Ale2GReceptionDecoder::notify_gap and finish

```cpp
Status notify_gap(Ale2GSamplePosition next_position) noexcept;
Status finish() noexcept;
```

**notify_gap:** end the old continuous input and resume at a new source
position. It processes staged old samples, reports discontinuity, clears
decode state and sets the new position. The next position must be forward
within the same segment or belong to a newer segment. A new segment may
start its sample index at zero. Invalid ordering returns
`invalid_argument`.

**finish:** process residual input and flush the pending frame, then close
the decoder. Check its returned sink status. A final incomplete frame may
be useful for diagnostics but must not become a complete call.

**Example:**

```cpp
// After the device has changed channel, before new-channel samples arrive:
const auto fenced = decoder.notify_gap({2U, 0U});
if (!fenced.is_ok())
{
    return fenced;
}
```

For dropped samples whose exact count is known, retaining a segment and
advancing its index can express the gap. For a new source or capture,
advance the segment. The application must also associate the new segment
with its channel and capture configuration.

## Ale2GReceptionDecoder::invalidate_snr_baseline

```cpp
void invalidate_snr_baseline() noexcept;
```

**Purpose:** exclude measurement evidence spanning a known gain change
while preserving continuous decoding.

The adapter marks any partly staged symbol as mixed gain. It still decodes
that symbol but excludes its SNR evidence. This distinction avoids losing
a valid frame just because an operator adjusted input level.

**Example:** serialize the hardware/software gain transition with the
receive owner, call this method at that transition, then continue with the
same segment. A retune or missing interval requires `notify_gap`
instead.

## Noise-baseline export and import

**Headers:** [receive_stream.hpp](../../modem/m141/rx/receive_stream.hpp),
[reception_decoder.hpp](../../modem/m141/rx/reception_decoder.hpp),
[tone_snr.hpp](../../modem/m141/rx/tone_snr.hpp).

```cpp
// Low-level stream:
bool export_snr_baseline_seed(Ale2GToneSnrBaselineSeed& out) const noexcept;
bool import_snr_baseline_seed(const Ale2GToneSnrBaselineSeed& seed) noexcept;

// Described reception adapter:
bool export_snr_baseline(Ale2GToneSnrBaselineSeed& out) noexcept;
bool import_snr_baseline(const Ale2GToneSnrBaselineSeed& seed) noexcept;
```

**Purpose:** reuse previously observed quiet when a scan visit starts
during an active signal.

**Result:** false means no usable export or the seed was not accepted.
It is not a zero-power measurement. The adapter processes staged samples
before export, so export can produce receive callbacks.

**Ownership and validity:** the seed is a value object. The application
must separately store its channel/path/gain identity and observation time,
apply freshness policy and invalidate it after configuration changes.
The core stores no device identifier or wall clock. Keep the original
age when the same observation is encountered again; imports are not new
noise observations.

**Example sequence:** export qualified quiet before leaving channel A;
retain the existing cache entry if export fails; fence the next channel;
on a later visit to A, validate the cached configuration and age, then
import before processing the first sample. Never borrow a different
channel's baseline merely because both use the same audio device.

## ale_build_sounding

**Header:** [ale_frame.hpp](../../modem/m141/words/ale_frame.hpp).

```cpp
Status ale_build_sounding(
    Ale2GFrame& frame, Ale2GWordType conclusion,
    std::string_view own_address, std::size_t repeats) noexcept;
```

**Purpose:** construct repeated own-address chains. Conclusion must be
TIS or TWAS; address length is 1..15 characters and the frame capacity
is 64 words. The low-level builder checks address length and frame capacity. Validate the
permitted address alphabet at the application boundary; packing masks text
to seven bits and is not full text validation.

**Result:** check `Status`. Treat the output as unusable on any
construction failure. The function creates words, not audio.

**Example:**

```cpp
modem::m141::Ale2GFrame frame;
const auto built = modem::m141::ale_build_sounding(
    frame, modem::m141::Ale2GWordType::twas, "ABC", 1U);
if (!built.is_ok())
{
    return built;
}
```

A one-word frame can be repeated by the playback renderer without filling
the 64-word frame with redundant copies.

## Counting and rendering a transmission

**Header:** [ale_tx_render.hpp](../../modem/m141/modulation/ale_tx_render.hpp).

```cpp
Result<std::size_t> ale_sounding_repetitions(
    const Ale2GFrame& frame, std::uint32_t duration_s) noexcept;
Result<std::size_t> ale_playback_sample_count(
    const Ale2GFrame& frame, std::size_t repetitions = 1U) noexcept;
Result<std::size_t> render_ale_playback_into(
    const Ale2GFrame& frame, std::size_t repetitions,
    AleTxStorage storage) noexcept;
```

**Purpose:** convert duration to whole-frame repetitions, size audio and
render into caller storage. Duration policy accepts 5..60 seconds.
The playback counter takes a repetition count, not seconds.

**Storage:** `storage.samples` must hold the entire waveform.
`storage.symbols` must hold all symbols including repetitions.
For a successful sample count, the symbol count is that value divided by
`ale_samples_per_symbol` (384). Render returns the valid sample count.

**Errors:** empty frame or unsupported repetition/duration returns
`invalid_argument`. Insufficient audio or symbol storage returns
`buffer_too_small` before rendering. Check results before keying.

**Example:** [ale_usage.cpp](../../tests/package-consumer/ale_usage.cpp)
contains the complete fixed-storage version. It uses eight repetitions,
150,528 float samples and 392 temporary symbol entries. Only the returned
sample prefix is meaningful for a general oversized buffer.

For a scanning call, use
`ale_scanning_call_sample_count(frame, scanning_words, duration_s)`
and `render_ale_scanning_call_into` with the same arguments. They
require a valid repeated TO prefix and extend that prefix without
repeating the message/conclusion. The symbol buffer still covers the
complete resulting transmission.

## Ale2GLinkStation::configure and begin_call

**Header:** [link_station.hpp](../../modem/m141/link/link_station.hpp).

```cpp
Status configure(std::string_view own_address,
                 const Ale2GLinkTiming& timing = {}) noexcept;
Result<Ale2GLinkEvent> begin_call(std::string_view destination,
    std::uint32_t now_ms, std::string_view orderwire = {}) noexcept;
```

**Purpose:** configure a protocol owner, then originate an individual
call, optionally carrying AMD text. The station is independent of audio,
radio transport and UI.

**Time:** every timed operation uses the same monotonic wrapping 32-bit
millisecond clock. Do not use UTC. Keep intervals within the supported
wrap-safe range.

**Result:** configuration and begin-call failures must be handled before
radio effects. A successful event with action `transmit` makes
`outgoing()` available. Its storage belongs to the station and can
change on subsequent operations.

**Example:**

```cpp
modem::m141::Ale2GLinkTiming timing;
timing.wait_for_activity_ms = 30000U;
const auto configured = link.configure("NORTH", timing);
if (!configured.is_ok())
{
    return configured;
}
const auto call = link.begin_call("BRAVO", now_ms);
if (!call.has_value())
{
    return call.error();
}
// Dispatch call.value(); render link.outgoing() if its action is transmit.
```

Here `link` is an application-owned `Ale2GLinkStation`.
Configuration belongs before active exchange. A stopped scan is not
itself a prohibition on calling; the application checks the current
channel, station configuration and radio readiness.

## Driving the link

```cpp
Ale2GLinkEvent on_frame(const Ale2GReceivedFrame& frame,
                       std::uint32_t now_ms) noexcept;
bool note_reply_word(std::uint32_t word24, std::uint32_t now_ms) noexcept;
Ale2GLinkEvent on_transmit_complete(std::uint32_t now_ms) noexcept;
Ale2GLinkEvent on_tick(std::uint32_t now_ms) noexcept;
```

**on_frame:** deliver validated frame data from the current receive
context. Handle its returned action immediately or copy the necessary
data into bounded application storage.

**note_reply_word:** report accepted reply words before the frame is
complete. True means a word counted toward the active reply wait.
It does not mean the handshake succeeded. Reply progress is capped and
does not extend a session indefinitely.

**on_transmit_complete:** report the matching actual transmission's
completion. Queuing audio is not completion. The application must correlate
device completions with its playback generation so an old completion
cannot advance a new exchange.

**on_tick:** call periodically even during receive silence. Dispatch
timeout, scheduled response-slot and inactivity actions just as actions
returned from `on_frame`.

**Example flow:** suspend scanning; begin a call; render/play; confirm
drain and required turnaround; report completion; feed reply words/frame;
render the returned acknowledgment; report its completion; process the
linked action. A failed device operation needs explicit application
recovery, not a false successful completion.

## Messages, activity and termination

**Header:** [link_station.hpp](../../modem/m141/link/link_station.hpp).

| Operation | Result and use |
| --- | --- |
| `send_linked_message(text)` | Result containing a transmit action; check before using outgoing frame |
| `cancel_linked_message()` | Status; only withdraw a message guaranteed not to have been and not to be transmitted |
| `linked_message_pending()` | Whether completion or cancellation is still required |
| `terminate_link()` | Result containing a termination action; transmit and report completion |
| `release()` | Void; clear local link state without RF termination |
| `note_link_traffic(peer, now_ms)` | True when traffic belongs to the current established peer |
| `set_lqa_report(report)` | Supply this station's measured report fields |
| `has_peer_lqa_report()` / `peer_lqa_report()` | Test availability, then inspect the peer's report |

**Example:** to end an established exchange, check
`terminate_link()`, transmit the returned frame under normal
permission and readiness gates, then report its completion. A pending
linked message must first complete or be validly cancelled. Do not replace
this sequence with `release()` and claim the peer was notified.

Inactivity timeout defaults to 30 seconds; zero disables it. Expiry
returns a local `link_ended` action. A `message_sent` action
means audio transmission completed, not remote delivery.

A directed-LQA-only application can terminate after its exchange policy
has been satisfied. The generic core does not automatically unlink merely
because one report exists.

## Scan engine lifecycle

**Header:** [scan_engine.hpp](../../modem/m141/scan/scan_engine.hpp).

```cpp
Status configure(std::string_view own_address, std::size_t channel_count,
                 const Ale2GScanConfig& config = {}) noexcept;
Ale2GScanEvent start(std::uint32_t now_ms) noexcept;
Ale2GScanEvent on_tick(std::uint32_t now_ms) noexcept;
Ale2GScanEvent on_transmit_complete(std::uint32_t now_ms) noexcept;
void suspend() noexcept;
Ale2GScanEvent resume(std::uint32_t now_ms) noexcept;
```

**Purpose:** select a channel index for listening and request scheduled
soundings. The application maps indices to permitted radio frequencies.

**Parameters:** channel count is 1..`ale_lqa_max_channels`; dwell
must be nonzero. A zero sounding period disables automatic soundings.
Choose sounding length for the intended listeners' scan cycle.

**Results:** configure returns validation errors. Other methods return
actions `none`, `listen` or `transmit_sounding`.
For transmit, use the engine's `outgoing()`; after actual completion,
feed its completion back to this engine.

**Example:**

```cpp
modem::m141::Ale2GScanConfig config;
config.dwell_ms = 1200U;
config.sounding_period_ms = 0U;
const auto configured = scan.configure("NORTH", 3U, config);
if (!configured.is_ok())
{
    return configured;
}
const auto first = scan.start(now_ms);
// Dispatch first.action and first.channel through the application's radio owner.
```

Here `scan` is an application-owned `Ale2GScanEngine`.
A listen event starts core dwell timing; it does not wait for a radio's
tune acknowledgment. Budget tuning/settling in the application and fence
input across channel changes.

Suspend before a handshake or manual radio operation. Resume only when
that operation has released the radio, and process the returned listen
action. The engine has no `stop()` method: permanent operator stop
is application state that withholds ticking/actions and uses suspension
as appropriate.

## Channel quality and call selection

```cpp
Status observe(const Ale2GLqaObservation& observation,
               std::uint32_t now_ms) noexcept;
Result<std::size_t> select_call_channel(std::uint32_t now_ms) const noexcept;
Status ranked_channels(std::span<Ale2GChannelRank> out,
                       std::uint32_t now_ms) const noexcept;
```

**Purpose:** add an observation for the current listening channel and
select or display ranked channel indices.

**Errors:** `observe` checks the observation and returns unavailable
when not listening. `ranked_channels` needs storage for at least
the configured channel count. Check every returned status/result.

**Example sequence:** obtain local quality from a valid reception,
associate it with the actual confirmed channel, call `observe`
before retuning, then use `select_call_channel` when initiating a
call. A selected index is not a guarantee of current propagation or peer
availability. Preserve unobserved/stale status in displays.

## Ale2GStation convenience facade

**Header:** [ale_station.hpp](../../modem/m141/station/ale_station.hpp).

`Ale2GStation` combines reception and link handling. Call `open`,
feed `process_audio`, drain `next_event`, and fulfill outgoing
transmit events using the application's device adapter.
`begin_call` returns a status. Check it before expecting events.

Its time advances from received audio and
`on_transmit_complete(samples_played)`. Its parameterless
`on_tick()` evaluates that sample clock without advancing it.
Do not count the same physical interval twice by feeding TX-time capture
and also adding those played samples without an intentional timeline
policy. For an independently scheduled clock, compose reception and
`Ale2GLinkStation` directly.

With linking protection enabled, `on_transmit_complete(samples_played)` resets LP
receive acquisition/tracking at the explicit local TX-to-RX boundary. It retains
the configured key and supplied TOD. Call it only after the requested local
transmission finishes, never to mark an audio block or message boundary. The
AL-1/AL-2 three-leg loopback tests cover this transition. Receive-only successive
transmissions, scanning-call TOD progression and protected AMD/AQC validity remain
unresolved. The facade does not keep spent-TOD history or enforce replay rejection;
this is not a complete LP station implementation.

The facade does not replace supervision of audio stalls, a radio owner,
scan arbitration or an operator's transmit permission.

## Common conversion helpers

**Header:** [convert.hpp](../../modem/common/convert.hpp).

`constexpr Real to_real(double value) noexcept` converts to the
project's Real type with intentional precision loss. It is a numeric
boundary, not a range validator.

`template<Integer I> constexpr double as_double(I value) noexcept`
checks wider integer values against the inclusive range -2^53..+2^53.
Outside that range it calls the critical-error handler rather than
silently losing precision. A violation during constant evaluation fails
to compile.

```cpp
static_assert(modem::common::as_double(42U) == 42.0);
static_assert(modem::common::to_real(0.5) == 0.5F);
```

## Running the complete example

The [package-consumer example](../../tests/package-consumer/ale_usage.cpp)
constructs one TWAS frame, renders it eight times into fixed buffers and
feeds the receiver 257 samples at a time. It returns nonzero on any
construction/open failure, count mismatch, wrong accepted word or absence
of an exact match. Successful output reports consumed samples and the
number of matching accepted words.

This checks public package linkage and a real encode/audio/decode path.
It does not open a sound card, key a radio, measure sensitivity or establish
independent protocol conformance. See the [standards notes](../../modem/m141/standards.md)
for those boundaries.
