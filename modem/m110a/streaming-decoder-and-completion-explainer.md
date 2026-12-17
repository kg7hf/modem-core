# Hosted burst decoding and completion

## 50K view

`StreamingBurstDecoder` coordinates work that extends beyond the live
receiver's next audio block. It retains symbol history, schedules iterative
windows, handles capture requests and can hold output while whole-burst or
clock-corrected alternatives are evaluated.

It does not create threads. The application provides one serialized owner for
its state and an optional worker for expensive completion jobs. Captured audio
and decoded output remain separate from UI and radio control.

Use [buffered decode](../../docs/m110a/receive-api.md#buffered-receive) for a
single recording. Use the [allocation-free stream](receiver-orchestration-explainer.md)
for a simpler live path. This orchestration class is useful when an application
needs the additional hosted receive policies and can budget their memory and
CPU cost.

## Detailed view

### Buffered audio boundaries

`decode_serial_burst(audio, options)` accepts the exact rendered burst without
caller-appended silence. It supplies the receive filter's 80-sample group delay
internally so final retained symbols can leave the filter. A missing body block
remains incomplete. Its two acquisition paths index the periodic carrier table
with an integer sample position modulo 80, preserving phase in long recordings.
For a burst after a long lead, set `options.acquisition_start_symbols` to include
the preamble's position in the recording.

### Construct and retain

Construct the decoder with a `DecodeSink&` and
`StreamingBurstDecoderOptions`. The sink is borrowed and must outlive the
decoder and all delivery work. The class is neither copyable nor movable.

Call `validate_streaming_burst_options(options)` first. `history_symbols` must
be a nonzero power of two, and its doubled IQ-sample storage must fit the
addressable byte count. The validator returns `invalid_argument` for an invalid
shape without allocating or modifying it. The constructor enforces this
precondition through the existing `critical_error` handler before allocating
history; it never rounds or substitutes a setting.

```cpp
const auto status = modem::m110a::validate_streaming_burst_options(options);
if (!status.is_ok())
{
    return status;
}
modem::m110a::StreamingBurstDecoder decoder{sink, options};
```

Options define retained history, maximum stream symbols, capture capacity,
whole-burst options and completion behavior. Capture-dependent features need an
application capture ring. Setting `capture_enabled` without providing the
capture data requested by the decoder does not supply that ring.

Unlike the lower-level stream, this owner uses vectors, shared completion
objects and other dynamic storage. Provision it on a hosted receive path;
measure resource use before adopting it on an embedded target.

### Forward lane events

Events for each lane arrive in receiver order:

| Call | Required input and effect |
| --- | --- |
| `symbols(lane, first_index, half_symbols)` | Append early/on-time T/2 pairs at their absolute symbol positions |
| `input_gain(lane, first_index, factor)` | Apply the receiver's gain-domain change to retained history from that index |
| `begin(lane, burst, snapshot, history)` | Start a lane's burst using its plan, channel seed, geometry and sample context |
| `block_complete(lane, block)` | Mark a zero-based interleaver block complete |
| `append_lane_payload(lane, octets)` | Supply that lane's own decoded bytes before its end |
| `end(lane, end)` | Record EOM, lock boundary and capture-relative end position |
| `capture_gap(...)` and `capture_relock(...)` | Carry the receiver's gap and relock information into the same retained burst |
| `tick(capture_written)` | Advance capture-time waits and completion delivery deadlines |

Read the returned reports. In particular, a begin can select a route that
requires holding the adaptive payload. `take_adaptive_octets` handles the
corresponding 75 bit/s route; its false return means the bytes do not belong to
that held route and the application must use its ordinary delivery path.

`BurstSnapshot` can be constructed from a receiver context with
`snapshot_burst`. Preserve the timing-alignment seam and input-gain context,
not just the detected mode. Tapped data can have been produced before the
receiver committed its final sampling phase.

### Plan, run and commit a window

`plan_window()` reports the next available work. It waits for the required
blocks and look-ahead, considers a second lane's progress and bounds final
windows by the receiver's termination information.

For each job in one plan, call `run_job(job, result)`. Jobs for distinct lanes
in that plan may execute concurrently because each updates its own decoder and
carry state. This limited permission is not general thread safety.

After all jobs in the plan finish, call
`commit_window(plan, lane_results)` on the serialized owner. Preserve job
order in the result span. The method compares lane results, bounds output at the
message end and emits or retains the selected bytes. Check the returned report.

Do not mutate lanes, begin another overlapping plan or destroy the owner while
those jobs are using its storage. The application must enforce this ordering.

### Serve requested capture audio

`audio_request()` returns an optional request for a capture window.
The sample range is half open: `[first_sample, last_sample)`, in 48 kHz capture
samples. Wait for the requested data or the stated wait condition, then copy
from the application's ring and call
`complete_audio(request, audio, window)`.

The vector passed to `complete_audio` is mutable. A completion job can take
its storage by swapping it; a route can modify samples while correcting a
qualified gap. Do not continue reading the vector as if its contents and
ownership were unchanged. Inspect the returned route report.

Re-read `audio_request()` each time. It is derived from current state and
must not be cached across unrelated decoder changes.

With `SerialBurstAudioCapture`, `written()` is the absolute input position,
including samples dropped under a hold. `dropped()` is the cumulative diagnostic
count; do not subtract it from sample positions. A copy returns one contiguous
retained range. For loss diagnostics through its requested end, first observe
`written()` on the consumer and use an end at or below that position. Its acquire
read makes the producer's gap metadata visible through the observed boundary. A
request intersecting the latest held loss can be flagged as dropped, and
unavailable older data as truncated. After release, new samples keep their
original input positions, and a complete later window can be clean while the
lifetime drop count stays nonzero. Forward the returned range and both flags.
Reaching a requested input time does not prove every sample was retained.

An immediate request or an expired wait can still copy beyond the observed input
position. This is allowed, but `dropped == false` cannot certify that unobserved
suffix. Use the available range returned by `copy`; a missing suffix can shorten
the end without setting the prefix-truncation flag. Forward those bounds and both
flags to `complete_audio`, rather than treating a clear flag as complete capture.

### Run completion jobs

`runnable_job()` claims the oldest completion job with available audio.
It returns a shared pointer, or an empty pointer if nothing is runnable.

A worker runs:

```cpp
job->run(decoder.completion_workspace());
```

Include [burst_completion.hpp](burst_completion.hpp) for the complete job
type. Only one job may use that workspace at a time. Once the worker finishes,
marshal `job_done(job)` back to the decoder owner. Retain the job and decoder
until that handoff is complete.

`drain_deliveries()` offers queued deliveries to the sink in burst order and
retires finished work once its deliveries are handled. Its return is the number
of first-delivery octets accepted, not the number of jobs completed.

For a synchronous replay worker, `run_pending_jobs()` runs available jobs
inline. It can do substantial work; do not place it in a real-time audio
callback merely because it is convenient.

### Stop and reset

`reset()` resets the active burst state. It does not retire completion jobs
already queued. Preserve those jobs and their dependencies until the normal
completion or stop sequence handles them.

For shutdown, first stop and join the application's completion worker.
Then call `finish_jobs_now()` on the serialized owner. It offers outstanding
first deliveries, using the main product when a job has not completed, drains
while the sink accepts output and counts what remains undelivered.
Only then release the decoder, sink, capture and workspace.

A lost or rejected output must remain visible to the application. Do not report
success just because the worker exited or DCD became false.

### Read state without changing its meaning

| Accessors | Interpretation |
| --- | --- |
| `armed()`, `ended()`, `finalized()` | State of the active window schedule, not a guarantee that every delivery is complete |
| `owes_more()` | Work, a hold, a route or completion remains |
| `jobs_outstanding()` | Jobs not yet retired |
| `holding_for_selection()`, `holding_for_second_pass()` | Output retained for later comparison or clock-corrected decode |
| `selection_outcome()`, `second_pass_outcome()` | Outcome associated with current or retained completion state; inspect burst identity |
| `gap_damaged()`, `recorded_gaps()` | Capture continuity and recovery diagnostics |
| `selection_counters()` | Aggregate decisions, deliveries and failures |
| `emitted_payload()` | Borrowed view of output retained by the decoder |

Read these on the owner or copy them into an application snapshot. Do not expose
borrowed references to a UI thread while the decoder continues to mutate them.

## Plain-language view

The live receiver may finish receiving before the most expensive decode is
finished. The hosted decoder keeps the required samples, performs the remaining
work and delivers its result in order. That requires an owner for the samples
and a clear point at which each worker has finished using them.

Stopping reception and destroying all receive objects are different actions.
The latter is safe only after workers and pending deliveries have been handled.

## What to test

The imported streaming-decoder suite checks real generated bursts as well as
window, lane and completion transitions. Receive-decision tests cover EOM and
window selection rules. Application testing must additionally cover worker
handoff, capture retention, slow sinks and shutdown while a job is running.

These tests do not establish an application CPU deadline. Record execution
time and memory use on the intended deployment, including bursts that trigger
whole-capture or second-pass processing.
