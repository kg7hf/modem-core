# 2G ALE standards and implementation boundaries

The waveform and protocol reference is MIL-STD-188-141D, Appendix A.
The [DLA document record](https://quicksearch.dla.mil/qsDocDetails.aspx?ident_number=67563)
provides the revision and change notices; use that record to select the edition
required by a project. FED-STD-1045A is a related public reference available from
the [HFLINK standards collection](https://hflink.com/standards/FED_STD_1045A.pdf).

## Reading the implementation against the standard

| Subject | Appendix A location | Implementation |
| --- | --- | --- |
| Tone mapping and modulation | A.5.1.2 | [profile](profiles/ale_2g_profile.hpp), [synthesizer](modulation/tone_synth.cpp) |
| Symbol and redundant-word timing | A.5.1.3 | [profile](profiles/ale_2g_profile.hpp) |
| Word coding, interleaving and repetition | A.5.2.2.3 and A.5.2.2.4 | [word coding](fec/word_coding.cpp) |
| Preambles and conclusions | A.5.2.3, Table A-VIII | [word representation](words/ale_word.hpp) |
| Address recognition | A.5.2.4 | [address operations](words/ale_address.hpp) |
| Scanning call and sounding | A.5.2.5 and A.5.3 | [frame builders](words/ale_frame.cpp), [scan engine](scan/scan_engine.cpp) |
| Coarse BER / vote disagreement | A.5.4.1.1 | [word decoding](fec/word_coding.cpp) |
| LQA report fields | A.5.4.2 | [LQA orderwire](orderwire/ale_lqa.hpp) |
| Linking and inactivity timeout | A.5.5, including A.5.5.3.5.2 | [link station](link/link_station.cpp) |

These references identify the subject being implemented. They do not establish
that every optional feature or performance requirement in the appendix has
been satisfied.

## Choices the implementation makes

The internal audio interface uses 48 kHz `float` samples. Radio-side sample
formats, gain, USB scheduling and resampling are application responsibilities.
The protocol defines the symbol rate; 48 kHz is this library's processing rate.

The receiver's acquisition search, soft-decision scoring, acceptance thresholds
and noise-baseline policy are implementation choices. They can change without
changing the transmitted word format. The receive engine selector makes the
hard, soft and cross-word paths explicit.

The default individual reply window is calculated from tune time, two maximum
address chains and propagation allowance. It is configurable application
timing, not a quoted universal requirement for every installation. Receiving
reply words can extend a wait under a separate finite cap. Consult
`Ale2GLinkTiming` before adapting a slow radio or buffered audio device.

The default established-link inactivity period is 30 seconds. A zero
`wait_for_activity_ms` disables it. Timer expiry reports local link departure;
it does not guarantee the peer has received a termination.

Estimated tone-band SNR compares accepted-signal power with a quiet baseline
in the same eight detector bands. It is not an RF S-meter reading, a
full-passband SNR measurement, SINAD, or a replacement definition for an LQA
report field. Missing quality measurements remain absent.

## What the tests establish

The exported tests exercise word arithmetic, coding, synthesis, decoding and
protocol decisions with controlled inputs. The package consumer verifies that
installed headers and libraries can be used outside the source tree. Its
audio loopback also detects disagreement between this transmitter and this
receiver.

A matching transmitter and receiver can share the same defect. Independent
vectors, controlled channel impairments and external equipment are separate
validation steps. The
[NIST ALE tones database description](https://www.nist.gov/publications/nist-special-database-17-nist-automatic-link-establishment-ale-tones-fed-std-1045a-and)
and [NTIA clean-tone test report](https://www.its.ntia.gov/publications/details?pub=2359)
describe independent test material and methods; they are references, not a
claim that this release has run those campaigns.

For a performance result, record the exact input, sample rate, channel model,
noise bandwidth, decoder settings, sample timing and success definition.
Word recovery, complete-frame recovery and completed linking are different
metrics. This package does not publish an unqualified sensitivity number.
