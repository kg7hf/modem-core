# 2G ALE receiver

## 1. Scope

This article explains how 48 kHz samples become accepted 24-bit ALE words.
The main live entry point is [Ale2GReceiveStream](rx/receive_stream.hpp).
The [reception adapter](rx/reception_decoder.hpp) adds frame assembly,
sample positions, discontinuities and described reception callbacks.

It covers receiver architecture and integration decisions. It does not
publish an independently measured sensitivity or claim that a successful
decode establishes a usable two-way radio link.

## 2. The 50,000-foot view

The receiver must find symbol boundaries, measure eight tone energies,
find the word phase within the symbol stream and reject implausible words.
These are separate operations. A strong spectral peak can identify a tone
without identifying where its eight-millisecond interval begins.

The live stream maintains sample history for timing search and replay.
Once it has an alignment, it feeds symbol observations to the word tracker.
The tracker combines the three copies of a coded word and applies the
selected decoder and acceptance policy. A sink receives accepted words
synchronously.

## 3. Plain-language explanation

The receiver needs both the tone and its timing. A measurement window that
straddles a tone change includes parts of two symbols. Even correct tone
frequencies then produce less useful data.

After finding timing, the receiver checks repeated information and error
correction. It reports a word only when the configured checks pass.
A missing word remains missing; the frame layer must not join the text on
either side as though nothing was lost.

## 4. Modules and responsibilities

| Module | Responsibility |
| --- | --- |
| [tone_detector](rx/tone_detector.hpp) | Project a symbol-length window onto the eight tone frequencies |
| [symbol_timing](rx/symbol_timing.hpp) | Score candidate sample alignments |
| [tone_background](rx/tone_background.hpp) | Track persistent detector-band background for decoding |
| [soft_word_decoder](rx/soft_word_decoder.hpp) | Form soft word decisions from tone evidence |
| [word_tracker](rx/word_tracker.hpp) | Search/hold word phase and apply acceptance criteria |
| [receive_stream](rx/receive_stream.hpp) | Buffer arbitrary chunks, acquire/retime, emit words |
| [tone_snr](rx/tone_snr.hpp) | Estimate quality from qualified pre-burst noise |
| [reception_decoder](rx/reception_decoder.hpp) | Frame words and describe input boundaries |

The decoder background model and the SNR quiet baseline have different
purposes. Removing a persistent tone's bias during decoding does not make
that interference disappear from a valid quality measurement.

## 5. Tone energies and symbol timing

`ale_detect_tones` measures energy at the eight profile tones over one
384-sample window. The hard path selects a tone; the soft path retains
relative evidence across tones.

The whole-recording timing search keeps one double score total for each of
the 384 sample phases. It derives each phase's window count from the
contiguous sweep length, including an incomplete final symbol period.
This keeps score storage fixed at 3072 bytes without a per-phase counter
array or a heap allocation. The live search uses float totals for its
shorter window; both retain the first phase when scores tie.

The timing search compares candidate windows. It is not sufficient to
move alignment whenever a new score is slightly higher: each large change
can restart word acquisition. The stream therefore uses retiming margins
and a small tolerance. A limited nudge can adjust symbol boundaries while
preserving word phase; an adoption requiring new acquisition resets that
phase.

This explains a useful diagnostic distinction. Repeated timing acquisitions
with few words may indicate unstable alignment. Stable timing with rejected
words suggests examining word phase, interference, thresholds or coding.

## 6. Hard, soft and cross-word decoding

`Ale2GReceiveOptions::engine` chooses among:

- `Ale2GEngine::hard`: hard tone decisions, majority vote and
  bounded-distance Golay decoding.
- `Ale2GEngine::soft`: tone-derived likelihoods, combining and soft
  Golay decisions.
- `Ale2GEngine::soft_cross_word`: additional accumulation across
  repeated word hypotheses.

The default is soft. The extra cross-word state must distinguish an actual
word change from a damaged observation of the old word. A sufficiently
clean contradictory word resets accumulated evidence. This mode is not
equivalent to repeating the last decoded text.

No numerical sensitivity comparison follows from these descriptions.
Compare the engines with the same audio, acceptance policy and success
metric, including false accepts.

## 7. Accepted words and diagnostics

`Ale2GReceivedWord` contains the recovered word and several independent
diagnostics:

| Field | Meaning |
| --- | --- |
| `errors_a`, `errors_b` | Decoder diagnostics for the two Golay halves |
| `vote_disagreements` | Non-unanimous votes across 48 coded positions |
| `symbol_mismatches` | Disagreement between received symbols and re-encoding |
| `symbol_index` | Last symbol of the accepted window |
| `tone_snr` | Optional power measurement with baseline metadata |

The word tracker uses configurable acceptance thresholds because valid
Golay codewords alone do not establish a real transmission. Noise and
incorrect alignment can also produce valid candidate codewords.

Lower vote disagreement is better. The value is not interchangeable with
symbol mismatches or a calibrated residual BER. A zero value does not
prove every payload bit was correct.

`push` stores raw energies and advances the symbol counter before refreshing
the background estimate. It then decodes the ordered window and applies the
existing acceptance thresholds. `accept_candidate` performs the final locked
miss handling or acquisition ranking. This order keeps background estimation,
decoding and phase commitment separate without changing which symbols or
accumulated confidence each decision sees.

## 8. ReceiveStream lifecycle

`open(options, sink)` configures the stream and resets state. The sink
may be null for statistics-only processing. With a sink, its lifetime must
cover processing; `on_word` executes inside `process_audio`.

`process_audio(span)` consumes ordered contiguous samples and retains
only its own fixed working state. The caller may reuse the supplied span
after return. Any chunk size, including empty input, is allowed by this
low-level stream. All calls must be serialized by one owner.

`reset()` clears alignment, tracker state, sample history, statistics,
the input cursor and SNR learning. It preserves options and sink.
Use it between unrelated captures or after a source/channel discontinuity,
not at each audio callback.

`release_alignment()` ends the current timing acquisition while
preserving stream statistics, configuration and noise learning. It is
useful after the frame layer recognizes the end of a burst. It is not
a source-change fence.

## 9. Described frames and receive fences

`Ale2GReceptionDecoder` adds a nonzero segment identifier and sample
position. Its per-call input limit is 4096 samples, unlike the low-level
stream. It stages a symbol-sized block so frame/silence decisions do not
depend on the caller's chunk sizes.

`notify_gap(next_position)` drains staged old input, reports a
discontinuity, resets the receive stream and begins at the new position.
The position must be forward within the same segment or in a newer segment.
A retune, device restart or lost capture interval belongs at this boundary.
Do not let an old-channel prefix complete with new-channel samples.

`invalidate_snr_baseline()` is narrower. Use it for a known gain
change while the samples themselves remain continuous. Decode alignment
continues, while mixed-gain measurement evidence is excluded.

`finish()` processes residual staged input and flushes the final
frame. It marks the decoder closed. The sink's views are valid only during
its callback, so copy selected fields into application-owned storage before
returning if another task will consume them.

## 10. How estimated SNR is formed

The estimator measures the same eight tone bands during qualified quiet
and during an accepted word. It uses linear power:

```text
SNR = 10 * log10((P_signal_plus_noise - P_noise) / P_noise)
```

A quiet window must have finite positive power and sufficiently low tone
dominance. The learner retains fixed-size history. Sustained tonal activity
freezes a pre-burst baseline; a single spike does not. Freshness and
minimum-evidence checks can leave the measurement absent.

For example, with baseline power 2 and received power 10 in the same
measurement scale, the estimated signal power is 8 and SNR is
10 log10(8 / 2), about 6.02 dB. Using 10 log10(10 / 2) would instead
report signal-plus-noise to noise, about 6.99 dB.

For several words, sum their signal and noise powers with their symbol
weights before taking one logarithm. Averaging decibels gives a different
statistic.

## 11. Reusing a channel baseline

`export_snr_baseline_seed` exports qualified locally learned quiet.
`import_snr_baseline_seed` can make a previous visit's baseline
available when arrival occurs during a sounding.

The seed has no radio-channel identifier, gain state or wall clock. The
application must associate it with the receive device/path, channel,
gain/filter configuration and original observation time. Reusing it after
a gain or path change creates a false ratio even if import succeeds.

Do not refresh an observation's timestamp merely because it was exported
again or imported on another visit. The seed carries an observed sample
position and sample age for that bookkeeping. Imported data is not new
local quiet evidence. Unknown or stale observations should remain unknown.

This estimate can miss interference outside the eight measured bands.
AGC and compression between quiet and signal can bias it. It is neither
SINAD nor an antenna-port SNR measurement.

## 12. Debugging and test sequence

Start with the [compiled audio loopback](../../tests/package-consumer/ale_usage.cpp).
Then inspect timing acquisitions, sample counts, word counts and word
diagnostics. Change chunk sizes without changing sample order; output
differences can reveal a staging or callback-boundary defect.

Next test leading silence, start-phase changes and known gaps. For gaps,
assert that separate channel identities cannot form one valid frame.
For SNR, check both measured and unavailable cases, including gain changes
and late arrival during a burst.

Only then add noise, frequency error or fading. Record the exact channel
model and test metric. Complete reception and link success require more
than one accepted word.

## 13. Reading map and maintenance

Read the profile, tone detector, timing search, tracker and stream before
modifying acquisition. Read the reception adapter before changing flush
or rapid-turnaround behavior. The [framing article](ale-2g-framing-and-link-explainer.md)
covers the next layer.

Keep receive memory bounded, callbacks short and channel fences explicit.
Measure CPU and memory on the chosen target rather than repeating a
historical estimate from another compiler or processor.
