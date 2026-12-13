# 2G ALE words and frames

## 1. Scope

This article follows the transmit representation from a 24-bit word to a
bounded sequence of protocol words. It explains the code in
[ale_word.hpp](words/ale_word.hpp), [ale_address.hpp](words/ale_address.hpp)
and [ale_frame.cpp](words/ale_frame.cpp). The next article covers
[coding and modulation](ale-2g-coding-and-modulation-explainer.md).

The relevant protocol subjects are Appendix A word representation, addresses,
scanning calls and sounding. See the [standards map](standards.md) for clauses
and public documents. Frame construction alone does not establish a link.

## 2. The 50,000-foot view

Each basic word contains a three-bit type and a 21-bit data field. Textual
words divide that field into three seven-bit characters. A frame arranges
these words into destination, message and origin elements. Longer addresses
continue across words.

A caller first repeats the destination long enough for a scanning receiver
to visit the channel. The leading call and optional message follow, then a
conclusion containing the caller's identity. A reply omits the scanning
prefix because the intended receiver is already listening.

The frame class stores protocol words. It does not store coded bits, audio,
radio settings or receive timing. Keeping those representations separate
lets a frame be inspected before rendering or transmitted by a different
audio adapter.

## 3. Plain-language explanation

A word carries a short label and up to three letters. The label indicates
whether the letters name a destination, extend earlier letters, contain a
command, or identify the sender at the end. Longer names require several
words, in the right order.

A station that is scanning may miss the start of a transmission. Repeating
the destination gives it more time to hear its name. Repetition cannot repair
an incorrect address or guarantee reception through a fade.

## 4. Data layout and constants

```text
bits    23..21       20..14       13..7         6..0
        word type   character 1  character 2   character 3
```

| Type | Value | Role |
| --- | ---: | --- |
| DATA | 0 | Continue the previous element or carry command-defined data |
| THRU | 1 | Routing, including group addressing |
| TO | 2 | Destination |
| TWAS | 3 | Sender conclusion that rejects a response |
| FROM | 4 | Identification without conclusion |
| TIS | 5 | Sender conclusion that invites a response |
| CMD | 6 | Orderwire command |
| REP | 7 | Alternating continuation |

`ale_max_frame_words` bounds a frame at 64 words.
`ale_max_address_characters` bounds an address at 15 characters.
One transmitted redundant word occupies 49 symbols, or 392 ms.
These are different limits: a 15-character address uses five basic words,
each of which still needs its complete coded transmission.

## 5. Packing and inspecting one word

`ale_pack_word(type, c1, c2, c3)` shifts the preamble into bits 23..21
and masks each character to seven bits before insertion. Masking is not
validation of the protocol alphabet. Validate external addresses with the address helpers before building a frame.
The low-level frame appenders check length/capacity but do not enforce the
complete address alphabet. Arbitrary Unicode bytes are not ALE characters.

`ale_pack_word_raw(type, data21)` handles command fields that are not
three text characters. It masks the field to 21 bits.

`ale_word_type(word)` indexes the eight-entry type table from the
preamble. `ale_word_type_name` supplies display text, while
`ale_parse_word_type` parses an ASCII mnemonic without changing its
output on failure.

For example, `TO ABC` has preamble 2:

```text
(2 << 21) | ('A' << 14) | ('B' << 7) | 'C'
= 0x400000 | 0x104000 | 0x002100 | 0x000043
= 0x506143
```

This value describes a basic word. Sending its three bytes directly as
three modem symbols would omit coding, repetition and modulation.

## 6. Appending words and address chains

`Ale2GFrame::add_word` appends a raw word within the fixed capacity.
`add` accepts one type and exactly three characters.
`add_address` divides an address into three-character groups, pads the
last group with `@`, and uses DATA/REP continuation words after the
lead type.

For `NORTH`, an address element consists of the lead carrying
`NOR` and a continuation carrying `TH@`. The padding completes the
word; it is not part of the station's visible address. A received continuation
must belong to the same intact chain before its letters can be joined.

Check the returned `Status` from every append. If construction fails,
discard or clear the frame rather than transmitting whatever prefix remains.
The frame's `words()` span refers to its own array. It is valid only
while the frame exists and has not been changed.

## 7. Building a sounding

`ale_build_sounding(frame, conclusion, own_address, repeats)` builds
repeated complete own-address chains. The conclusion must be TIS or TWAS.
An address that spans two words must repeat as a two-word chain; repeating
only its first word would advertise an incomplete identity.

```cpp
modem::m141::Ale2GFrame frame;
const auto built = modem::m141::ale_build_sounding(
    frame, modem::m141::Ale2GWordType::twas, "NORTH", 3U);
if (!built.is_ok())
{
    return built;
}
// The complete chain contains two words. Three repetitions contain six.
```

This fragment belongs in a function returning `modem::common::Status`.
After successful construction, `word_count()` is six and
`duration_ms()` is 2352. The latter describes this frame once; further
playback repetition adds airtime.

A sounding has no destination. TIS versus TWAS affects its conclusion
semantics, but does not by itself turn the sounding into an individual call.

## 8. Building a call or reply

`ale_build_individual_call` accepts destination, origin, scanning-word
count, conclusion and an optional single message word. The message word
supports a compact orderwire such as an LQA request. Longer AMD content
uses `ale_build_message`.

`ale_build_reply` creates the addressed leading call and conclusion
without an extended scanning prefix. The complete destination address chain is
repeated for the leading call. With three-character destination
and origin, a reply therefore contains three words: TO, repeated TO,
and conclusion.

Use `ale_build_reply_message` for an addressed reply with text.
Check the builder's result before rendering. These functions express frame
shape; the link state machine determines which frame is appropriate for the
current exchange.

## 9. Sizing a scanning call

There are two related helpers with different inputs:

- `ale_scanning_call_words(scan_period_ms)` rounds a supplied duration
  up to redundant words.
- `ale_scanning_call_words_for_channels(channels)` applies the
  implementation's scan-period calculation and its two-word margin.

The profile represents the detection period as 784 ms. For five channels:

```text
scan period = 5 * 784 ms = 3920 ms
base words  = ceil(3920 / 392) = 10
with margin = 10 + 2 = 12 words = 4704 ms
```

The intended listener's scan cycle is the relevant input. A local list of
two channels does not justify a short call to a station scanning twenty.
Radio tuning and settling can lengthen the real cycle. Measure those delays
when selecting the application policy.

## 10. From frame words to symbols

`ale_encode_frame(frame, symbols)` calls word coding for each stored
word and returns the number of symbols written. Allocate at least
`frame.symbol_count()` symbol entries. The output entries are tribit
values, not tone frequencies.

At this boundary inspect the frame before investigating audio. A correct
decoder can faithfully recover the wrong destination if it was built into
the transmitted frame.

## 11. Failure and debugging examples

An unexpected response to every sounding usually belongs in the protocol
consumer's address/response gating. A complete TIS origin alone is not a
call addressed to this station.

An address visible as `NOR` instead of `NORTH` suggests a missing
continuation, an incorrect flush boundary, or a display of partial data.
Do not compensate by accepting prefix matches for an individual identity.

A call heard only when both stations are parked suggests checking the
scanning prefix and the listener's revisit time. It does not by itself
establish a decoder sensitivity problem.

For every frame log its raw word count, decoded word types, complete
destination/origin, selected scan duration and builder status. Avoid adding
logging inside sample callbacks.

## 12. Reading map and useful tests

Read the word header, address header, frame builders and encoder in that order.
Then inspect the exported [ALE tests](../../tests/ale_import/m141) for
packing, continuation, capacity and call/reply cases. The
[package example](../../tests/package-consumer/ale_usage.cpp) constructs
a TWAS word and runs it through coding, modulation and reception.

## 13. Maintenance boundaries

Keep protocol constants in the profile and word headers. Do not duplicate
tone rate or word duration in a UI or device driver. Keep address validation
separate from display formatting, and retain explicit failure handling as
new frame builders are added. Tests should check observable words and errors,
not depend on a private frame-array layout.
