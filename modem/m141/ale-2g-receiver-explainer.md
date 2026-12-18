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
preserving word phase. A new search or a replacement of a held lock
starts fresh.

One word takes 49 symbols. The audio buffer holds 35. If timing improves
41 symbols into the first word, at least six symbols are already outside
the buffer. Before a candidate or lock exists, the tracker can retain those
older tone energies and replace just the overlap on replay. The SNR history
uses the same symbol positions. A measurement reset still excludes every
sample before it.

For windows spanning two alignments, the hard decode must account for
at least 44 of the 49 tones. A soft engine must agree on the word. This
extra check limits false starts and avoids expensive soft searches in
noise. Once a whole word is available at the new timing, the usual
acceptance rules apply.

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

The default is soft. A repeated TO address can look like a different valid
word if I start one symbol late. Before I let a new candidate lead the
search, I check the other rotations of those same 49 tones. If a valid
hard decode explains at least two more tones, I reject the candidate.
With just one fewer mismatch I also require a gain greater than the
mean of the 49 peak energies. I put each prediction back at its original
time before adding energies. I skip this search on an exact match. At one
mismatch I check rotations only to decide whether to wait. I never report
the rotated word. Its end and beginning came from opposite ends of the
window.

At the default settings, a candidate can miss ten tones during acquisition.
For a whole window at one timing, a soft candidate can miss 11 through 16
if every combined bit has a definite sign, neither Golay half needs a
correction and S49 favors zero. After a missed word, a tracked soft decode
with more than 16 mismatches needs another check. The predicted tones must
account for at least three quarters of the sum of the peak bin energies.
These are receiver choices. The configured limits still apply.

Once I have word sync, I check a candidate with more than 16 mismatches
against the same 49 sets of tone energies. I hold one Golay half fixed
and compare the strongest tones for keeping or changing each bit of the
other half. I add the differences across the three transmitted copies.
The stuff bit stays zero.

I decode that pattern of changes with the ordinary Golay decoder. At
distance four, six codewords tie. Each differs in four positions and the
six sets of positions are disjoint, since the minimum code distance is
eight. One trial bit per set suffices. I repeat the check with the other
half fixed. That first check costs at most twelve comparisons of complete words.

For each comparison I add the energies in the 49 bins each word predicts.
Normally I count a miss if a rival gains more than one mean peak.
All three modes use energy for that check, including the hard decoder.

In either soft mode I ask for more separation on the first weak word
after a miss (more than 16 mismatches) and on any tracked word with at
least 24 mismatches. I take the six least certain bit signs from this
slot in each half. For each of their 64 assignments I use the hard Golay
decoder. I keep a rival for comparison only if all its corrections fall
among the other 18 signs. That gives me one comparison per distinct
rival from this search. For both checks the proposed word must now lead
each rival by at least one mean peak.

I never deliver a rival. A veto counts as a miss. Three misses in a row
release word sync, so a rejected word can bring the next timing search
forward. The margins are receiver choices. The vote count stays the same.

When the repeated TO ends, the next word may be a TIS. If the current
slot disagrees with the accumulated result, the cross-word decoder starts
fresh when the slot misses at most eight tones, or when it fits better
and meets the configured mismatch limit. Otherwise it keeps combining.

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

For a clean word starting at the first symbol, I get the word on push 49
(392 ms) with `symbol_index` 48. All 49 tones agree with the re-encoding.
Only a smaller mismatch count can replace the leader, so a later tie cannot
change that choice.

What if Golay had to correct a bit? I keep the word in the running.
For a TO I can check it again before push 97 if the station repeats
it. I leave TIS and TWAS alone. They end a frame. If I report the
first one early, the short silence timer can expire before I get
the next one. One sounding then looks like two.

Take TO ABC. Number the bits and symbols from zero. I change two
copies of bit 2, in symbols 0 and 17. Half A needs a correction.
I do the same with bit 25 in symbols 8 and 24. This time I have also
hit the inverted check bits of half B. I have four wrong tones in
the first word. I still have to pass the usual tests to get that
word into the comparison.

After 16 more tones I have 48 bits. I am one bit short of a whole
frame. The next tone gives me the stuff bit S49 and two more bits.
On push 66 I check all 17 fresh tones against the start of another
TO ABC. Each predicted bin must have energy, and every other bin
must fall below three quarters of it. If my bin holds eight and
another holds six, I wait. A missing tone also makes me wait.

If the repeat checks out, I get the first word 31 symbols (248 ms)
sooner. Its end is still symbol 48. I still see the corrections in
both halves and the four wrong tones. I get the second word on push
98 as usual. I check once, counting from the end of the current
leader. A better cut takes precedence, and the original timing
deadline still applies.

I can also get TO ABC on push 49 when the first tone loses by one unit
of energy against a mean peak of eight. Both Golay halves must need zero
corrections, every symbol must have energy and the total loss must stay
below one mean peak. I count a symbol once if another bin reaches 75% of
the predicted energy. With up to five such symbols, each valid hard
rotation normally needs at least seven misses and must trail by at least two mean
peaks. The original ranking deadline must fit in the alignment grace period.

In a fade I can have six to ten close decisions in the quiet part of the
word. I add the peaks at those positions. Their sum must be less than five
mean peaks. Each other valid cut must miss at least two more tones than
the count of close decisions and trail by at least four mean peaks.
With more than ten close decisions I wait for the normal comparison.

The low bit of symbol zero comes around again 49 bits later as the high
bit of symbol 17, then as the middle bit of symbol 33. Suppose the first
two copies are in doubt and their peaks are 2.25 and 2. At symbol 33
I have eight in the predicted bin. The strongest bin with the opposite
middle bit holds 3.5. My lead of 4.5 covers both peaks with a quarter
unit to spare. I can take the word early. I check each disputed pair
this way. If I get a tie or all three copies are in doubt, I wait.

For an ordinary TO I can sometimes settle one miss against six. I use
this check only for letters and digits with optional trailing @ fill.
A shifted window can look like FROM or put a control character in a TO.
I leave those words and special calls on the existing path.

Take TO A0F. Number the symbols from zero. The cut at 15 disagrees with
my word at 7, 23, 24, 39 and 40. A mistake at 2 costs both words a miss.
I have one miss against six. Why wait for seven?

The cut at 15 starts with symbols 15 through 48. I used symbols 0
through 14 to finish the rotation, but I haven't heard the next 15
symbols yet. I check all five differences. At each one, every other bin
must fall below three quarters of the energy in my predicted bin. I count
only differences from 15 onward toward the decision. I need at least
three there, enough to put this rival two misses behind even if its
next 15 tones all match.

In the test I have four such differences. With eight in my bin and
four in the rival bin at each one, I lead by 16. The mean peak over
the word is eight. I need more than two mean peaks, so I wait. Lower
one rival bin to 3.75 and I lead by 16.25. I get the word on push 49.
If another bin at symbol 7 reaches six, I wait again. I still check
every other cut. This exception applies only with up to five uncertain
symbols and just one rival with seven or fewer misses.

I tried the same mistake at symbol 2 with TO HBM. The cut at 25 misses
six tones. Another cut at 17 misses seven. Even if I can rule out the
cut at 25 on the part I have heard, I still have two close rivals.
I wait. TO Z1C puts the seven-miss cut after the six-miss cut. I get
the same result whichever one I check first.

Why check the other rotations? In a test I start 15 symbols into a repeated
TO A0F and disturb four tones. A wrong cut fits 48 of 49 tones, but another
cut fits 45. I wait. The real word wins at symbol 82 with all 49 correct.

A window that needs all 48 comparisons can still win on push 97 with
index 48. The next word can arrive on push 98 with index 97. I use the
indices to measure the gap between words.

Two indices only tell me the spacing while the receiver keeps the same
timing. In a simulated fade I decoded TO N2D at index 97 and TIS KN4
at 130 after a new acquisition. That looks like a gap of 33 symbols. The
audio clock put the two deliveries 197 symbols apart. I check that clock
before I let the second word finish the address. If the indices look
adjacent but the deliveries are more than 73 symbols apart, I close the
old frame first. That keeps N2DX from turning into a call to N2D.

An exact word settles word phase. I may still need a small correction to
sample timing for the next word. During `in_ranking_period()` the stream
keeps the initial 17-symbol search interval even after early lock. The
196-symbol locked interval starts only after that comparison period.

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
