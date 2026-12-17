# The streaming serial-tone receiver

## 50K view

`BodyReceiveStream` accepts successive PCM blocks, acquires a serial-tone
preamble and produces decoded payload events. Its buffers belong to the caller.
Its state survives from one block to the next, so a device callback does not
need to contain a complete preamble or interleaver block.

The receive pipeline is:

```text
48 kHz PCM
  -> carrier mixing, matched filtering and symbol timing
  -> preamble search, mode recognition and training
  -> equalization and soft bit metrics
  -> deinterleaving and Viterbi decode
  -> EOM detection, byte packing and copied events
```

Keep sample order and continuity intact. The modem's signal-processing state is
only meaningful for the sample stream that created it.

## Detailed view

### Owner and storage

The [API guide](../../docs/m110a/receive-api.md) lists exact workspace
requirements. The following owner layout uses persistent typed arrays. It is
an integration sketch; instantiate it in suitable persistent application memory
after checking its size against the target's memory map.

```cpp
#include "modem/m110a/body_receive_stream.hpp"

struct ReceiveStorage
{
    using IQ = modem::common::IQSample;
    using Stream = modem::m110a::BodyReceiveStream;
    std::array<IQ, 8192> ring{};
    std::array<IQ, 2 * Stream::maximum_training_symbols> training{};
    std::array<IQ, Stream::maximum_training_symbols + 16> symbols{};
    std::array<std::uint8_t, Stream::maximum_training_symbols> tribits{};
    std::array<IQ, 160> frames{};
    std::array<IQ, 64> equalized{};
    std::array<std::int8_t, 2 * modem::m110a::body_scratch_max.coded_bits> metrics{};
    std::array<std::uint64_t,
               modem::common::StreamingViterbiK7::minimum_traceback_depth> traceback{};

    modem::m110a::BodyReceiveWorkspace workspace() noexcept
    {
        return {ring, training, symbols, tribits, frames, equalized, metrics, traceback};
    }
};
```

The spans are references to these arrays; returning `workspace()` does not
copy the arrays. The owner must outlive the stream's use of them. Separate
streams need separate workspaces.

The traceback span must contain 32 through 145 entries. A decoded bit waits
`window.size() - 1` steps, and the transmitter supplies 144 flush bits after EOM.
A longer window could leave final payload and EOM undecided, so `initialize`
returns `invalid_argument`. For a larger backing array, pass an explicit span
such as `std::span(traceback_storage).first(96)`; no automatic truncation occurs.

A simple bounded sink can copy events into fixed storage:

```cpp
struct EventBatch final : modem::m110a::BodyReceiveEventSink
{
    std::array<modem::m110a::BodyReceiveEvent, 32> events{};
    std::size_t count{};

    modem::common::Status on_event(
        const modem::m110a::BodyReceiveEvent& event) noexcept override
    {
        if (count == events.size())
        {
            return {modem::common::StatusCode::buffer_too_small, "event batch is full"};
        }
        events[count++] = event;
        return modem::common::Status::success();
    }
};
```

After each processing call, the application consumes the copied batch before
resetting `count`. A batch size of 32 is an example capacity, not a guarantee
for arbitrarily large input spans. Choose and test an input-block limit and
event capacity together. If events are transferred to another task, use a
bounded queue with explicit overflow handling.

### Call sequence

1. Construct storage, stream and event sink.
2. Call `initialize(config, storage.workspace())` and check the status.
3. Feed PCM in producer order with `process_audio_block(block, sink)`.
4. Check every returned status and consume copied events.
5. On a known discontinuity, notify the stream before giving it subsequent data.
6. Before application transmit arbitration, call `abort_burst` and handle final
   events. It does not operate the radio.

The stream internally divides input into strides. This makes signal processing
independent of the caller's chunk boundaries, but it does not make an unlimited
input block cheap. The application still controls scheduling latency.

### DCD and completion

DCD asserts when the stream enters the body. `decoded_data` events can arrive
while DCD remains asserted. At the end, pending data is emitted before the
release event. If the sink rejects the terminal release, the stream remains
in tail and retries it later. A successful processing or `abort_burst` status
alone is not proof of completed release; observe the accepted event or search
state. Distinguish an EOM completion from loss of lock, duration limits,
new-preamble handoff and discontinuity.

The optional burst tap has a different purpose. It reports symbol pairs and
burst context to another receive engine. Its end callback occurs when
equalization stops; final bank draining can still improve the receiver's EOM
knowledge afterward. Use the documented final events for the simple stream,
and the hosted engine's own completion records for its output.

### Sample gaps

A device overrun is a discontinuity even if the next buffer has the expected
length. Detect it using the device's sequence or sample-position information,
not the array size alone.

`notify_discontinuity` invalidates synchronization and restarts acquisition.
`notify_capture_gap` supplies an estimated missing-frame count and permits
probe-based relock. Relock is a recovery attempt, not a reconstruction guarantee.
Keep the resulting fault, gap and relock diagnostics with the reception.

Never compensate for a lost buffer by presenting the following samples with
earlier timestamps. A hosted capture and any tapped symbol history must use
the same continuity information as the stream.

### Real-time integration

The processing call is allocation-free when its sink and optional tap honor
their contracts. It is synchronous and can perform different work while
searching, training and decoding. A passing host test says nothing about the
worst-case callback duration on a board.

If using cycle-based work budgeting, provide a valid cycle counter and measure
the resulting quotas and retained history on the target. Do not copy a clock
frequency or deadline from a different processor. Keep file I/O, logging
formatting, UI updates and hosted whole-burst decoding outside the sample path.

## Plain-language view

The receiver keeps unfinished work between audio blocks. It does not restart
its search every time the sound device delivers a buffer. The application gives
it the next samples and receives small copied messages when something changes
or data becomes available.

If a piece of audio disappears, the receiver needs that information. It can
start over or try to recover alignment, but the application must not hide the
missing piece.

## Maintainer checks

The imported receive-end tests use generated audio to check end-of-message and
loss-of-lock reporting. The preserved front-end and acquisition tests check
their earlier stages. For an integration, also test queue overflow, input
continuity and sink lifetime in the application that owns those resources.
