# 2G ALE coding and modulation

## 1. Scope

This article follows one basic ALE word through forward error correction,
interleaving, repetition, tribit formation and 48 kHz audio synthesis.
It covers [word_coding.cpp](fec/word_coding.cpp),
[golay.cpp](fec/golay.cpp), [tone_synth.cpp](modulation/tone_synth.cpp)
and [ale_tx_render.cpp](modulation/ale_tx_render.cpp).
For frame meaning, begin with [words and frames](ale-2g-word-and-frame-explainer.md).

## 2. The 50,000-foot view

A 24-bit basic word becomes two extended Golay codewords. Interleaving
alternates bits from those codewords. A stuff bit extends the resulting
48-bit sequence to 49 bits, and the sequence is transmitted three times.
Grouping the resulting 147 bits into tribits produces 49 tone symbols.

The receiver reverses these steps. Repetition supplies independent
observations of each coded bit; Golay decoding corrects remaining errors
within its supported decision rule. The two mechanisms address different
error patterns.

## 3. Plain-language explanation

Extra check bits make a word longer but help recover damaged bits. Sending
the coded information three times provides additional observations. The
transmitter converts groups of three bits into one of eight tones. The
receiver measures those tones, reconstructs the repeated information and
checks whether a plausible word remains.

This protection has limits. A fade can damage all copies, and a decoder can
occasionally select a wrong but valid codeword. Frame identity and protocol
validation are still required.

## 4. Sizes and rates

| Representation | Size |
| --- | ---: |
| Basic word | 24 bits |
| A and B input halves | 12 bits each |
| Extended Golay A and B | 24 bits each |
| Interleaved sequence plus S49 | 49 bits |
| Three repeated sequences | 147 bits |
| Transmitted tribits | 49 symbols |
| Samples per symbol at 48 kHz | 384 |
| Samples per redundant word | 18,816 |
| Airtime per redundant word | 392 ms |

The arithmetic is exact: 48,000 / 125 = 384 samples per symbol, and
49 / 125 = 0.392 seconds per word. A symbol is an eight-millisecond interval,
not an eight-millisecond block chosen by the caller. Input chunk boundaries
need not coincide with it.

## 5. Golay coding

`golay_encode` maps one 12-bit value to an extended 24-bit codeword.
The implementation's polynomial and parity convention must be used together;
a different Golay table with a different bit ordering is not interchangeable.

`golay_decode` returns data, corrected-error count and whether bounded
correction succeeded. Extended Golay bounded-distance decoding can correct
up to three erroneous bits per codeword. That is a per-half condition after
voting, not permission for any arbitrary six damaged symbols on the channel.

The soft decoder uses likelihoods to select codewords. Its decisions are
evaluated with receive acceptance checks; the hard decoder's correction
radius should not be quoted as a universal performance guarantee for that
different decision process.

## 6. ale_encode_word, step by step

1. Split the basic word into its upper 12-bit A half and lower 12-bit B half.
2. Encode each half with `golay_encode`.
3. XOR B with `0x0FFF`, inverting its check bits only.
4. Interleave in MSB-first order: A1, B1, A2, B2 through A24, B24.
5. Append the zero S49 stuff bit.
6. Repeat the complete 49-bit sequence three times.
7. Read the resulting stream in groups of three bits, MSB first.

The B inversion must not include B's data bits. On reception it is reversed
before Golay decoding. Inverting the full 24-bit B word would produce a
different payload even with perfect audio.

A boundary detail matters in step 7: 49 is not a multiple of three.
The second repeated sequence begins partway through a tribit. Repeating
sixteen tribits plus a padding tribit is therefore not the same operation
as repeating the 49-bit sequence.

## 7. ale_decode_word and the quality count

`ale_decode_word` takes exactly 49 tribits. It expands them into 147
bits, votes corresponding positions across the three 49-bit copies,
de-interleaves the result, reverses B check-bit inversion and decodes both
Golay halves.

For each of the 48 coded positions, a vote contributes one disagreement if
the three received bits are not unanimous. S49 is excluded. The result is
a count from zero through 48; lower means more agreement. It is not the
number of corrected Golay errors and is not a measured residual payload BER.

A useful arithmetic check is a unanimous sequence of three zeros:
its vote is zero and disagreement count does not increase. For 0, 1, 0,
the vote is still zero but disagreement increases by one. For 1, 0, 1,
the vote is one and disagreement again increases by one. This count
describes uncertainty in repetition, regardless of which voted value wins.

## 8. Tone mapping

The frequency-ordered mapping uses adjacent tribits differing by one bit:

| Frequency, Hz | Tribit | Numeric symbol |
| ---: | --- | ---: |
| 750 | 000 | 0 |
| 1000 | 001 | 1 |
| 1250 | 011 | 3 |
| 1500 | 010 | 2 |
| 1750 | 110 | 6 |
| 2000 | 111 | 7 |
| 2250 | 101 | 5 |
| 2500 | 100 | 4 |

`ale_tone_for_symbol` indexes the inverse table by tribit value.
The implementation masks the symbol to three bits; callers should still
treat generated symbols as values 0..7. `ale_symbol_for_tone` is the
checked reverse operation and returns `ale_invalid_symbol` for a
frequency outside the table.

Do not sort the inverse table by frequency. That changes the bits carried
by four of the tones while leaving a spectrum display looking reasonable.

## 9. Producing audio

The synthesizer uses the tone selected for each symbol over 384 samples.
Every listed frequency completes an integer number of cycles in eight
milliseconds. For example, 750 Hz completes six cycles and 2500 Hz completes
twenty. Starting the next symbol with the specified phase is therefore
consistent across tone transitions in this sample-rate representation.

The exported rendering layer accepts `AleTxStorage`: one span for
audio samples and one for temporary tribit symbols. Both belong to the
caller. `ale_playback_sample_count` calculates the required audio
length; `render_ale_playback_into` fills the provided spans and returns
the actual length. Check both results.

The returned samples are baseband audio. Radio gain, clipping, PTT lead,
tuner completion and output drain are device-level responsibilities.

## 10. Worked storage example

A one-word `TWAS ABC` sounding repeated eight times contains:

```text
8 * 49 symbols = 392 symbols of audio
392 * 384 samples = 150,528 samples
150,528 * sizeof(float) = 602,112 bytes when float is four bytes
```

The temporary symbol span needs the complete repeated sequence: 392 entries
for this transmission. The renderer first encodes the 49-symbol frame, copies
that sequence into the remaining symbol storage, then renders all symbols
to audio. Sizing only the first frame's symbols returns buffer_too_small.

The [compiled example](../../tests/package-consumer/ale_usage.cpp) uses
this arrangement with static storage. It sends 257-sample chunks through
the receiver and requires at least one exact word match. Acquisition may
consume initial words, so it does not assert that eight words are emitted.

This is a host integration example. Six hundred kilobytes of complete
waveform storage may be unsuitable for a small MCU. A board integration
must choose a buffer strategy within its memory budget; the example does
not establish a streaming-DMA transmitter API.

## 11. Duration helpers and bounded failures

`ale_sounding_repetitions` converts a requested sounding duration into
whole repetitions of its complete frame. Rounding can make the actual
audio longer than the requested duration by part of one address chain.

`ale_scanning_call_sample_count` and
`render_ale_scanning_call_into` extend only the frame's scanning
prefix to the requested interval, then append the remaining frame once.
Repeating the entire call instead would also repeat its message and
conclusion, changing the protocol sequence.

The duration helpers currently accept five through sixty seconds.
The renderers validate size before writing output. A
`buffer_too_small` result is a construction failure, not a partial
transmission to play. Do sizing and rendering before granting a device
the complete transmission.

## 12. Debugging order

First compare packed words. Then compare coded A/B values and the 49-bit
sequence. Next compare tribits, tone mapping and sample count. Only then
investigate waveform samples.

A perfect-tone failure often points to bit order, S49 placement, B
check-bit inversion or phase assumptions. A noise-dependent failure needs
separate checks of hard decisions, soft metrics and acceptance thresholds.
Always state the noise reference bandwidth when reporting SNR.

## 13. Reading map and validation limits

Read the [profile](profiles/ale_2g_profile.hpp), Golay code, word coding,
tone synthesizer and render wrapper in that order. The
[exported tests](../../tests/ale_import/m141) cover these boundaries.
The [receiver article](ale-2g-receiver-explainer.md) explains the reverse
path and its acceptance gates.

A successful local round trip establishes agreement within this
implementation. Independent vectors and external receivers are needed to
detect shared transmitter/receiver mistakes. See [standards.md](standards.md)
for the distinction between these checks and conformance.
