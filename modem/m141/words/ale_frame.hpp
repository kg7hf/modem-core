// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/words/ale_word.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

// =============================================================================
// ale_frame.hpp - 2G ALE frames: calls, soundings and messages
// =============================================================================
// An ALE transmission is a FRAME of 24-bit words, not a single word. A.5.2.5
// (printed pp.79-80) gives it three sections:
//
//   [ calling cycle Tcc ]            [ message ]        [ conclusion ]
//     scanning call Tsc                CMD / DATA         TIS or TWAS
//     + leading call Tlc               orderwire          + own address
//     TO (first word) repeated
//     then TO (+DATA/REP) full address
//
//   - Scanning call: the TO first word repeated long enough to exceed the
//     receivers' scan period - a scanning station only dwells ~200 ms (5 ch/s) or
//     ~500 ms (2 ch/s) per channel, so the call must outlast a whole scan cycle.
//   - Leading call: the TO word plus DATA/REP words carrying the WHOLE address.
//   - Conclusion: TIS invites a response, TWAS rejects one (A.5.2.3.3).
//   - There is no unique sync word: a receiver self-synchronizes on word phase and
//     may begin reading anywhere after the start (A.5.2.5).
//
// Sounding (A.5.3, printed p.96) is the degenerate frame: a unilateral, one-way
// transmission that is just a repeated TIS/TWAS conclusion. It is not interactive;
// its purpose is to let other stations update their LQA of the sounder's channels.
//
// LQA (A.5.4.1, printed p.103) is carried by a CMD LQA orderwire word in the message
// section. The orderwire CONTENT after the first CMD is a higher layer that the mined
// standard text does not fix, so this header builds the CMD/DATA carrier and leaves
// the payload characters to the caller - see the note on ale_build_message.
//
// Bounded: a frame is a fixed-capacity array, no heap, so it is safe on the embedded
// targets. Extended addressing follows A.5.2.3.2 - the alternating
// TO, DATA, REP, DATA, REP chain, at most 5 address words (15 characters).
// =============================================================================

namespace modem::m141
{

inline constexpr std::size_t ale_max_frame_words = 64U;
inline constexpr std::size_t ale_max_address_words = 5U;       // A.5.2.3.2
inline constexpr std::size_t ale_max_address_characters = 15U; // 5 x 3

// The whole words an address of `characters` characters occupies (the last one fill-padded).
[[nodiscard]] constexpr std::size_t ale_address_words(std::size_t characters) noexcept
{
    return (characters + ale_characters_per_word - 1U) / ale_characters_per_word;
}

// A.5.5.4.3 group-call limits: at most twelve address words across all members, and at most
// five UNIQUE first address words (the set rotated through the scanning call).
inline constexpr std::size_t ale_max_group_address_words = 12U;
inline constexpr std::size_t ale_max_group_first_words = 5U;

// The ALE fill character used to pad an address up to a multiple of three
// characters. '@' is the STUFF character in Table A-XI; the address codec uses it
// to pad the final word of an address.
inline constexpr char ale_address_fill = '@';

// A bounded sequence of 24-bit ALE words, in transmit order.
class Ale2GFrame
{
public:
    [[nodiscard]] ::modem::common::Status add_word(std::uint32_t word24) noexcept;

    // One word from a type and exactly three characters.
    [[nodiscard]] ::modem::common::Status add(Ale2GWordType type, std::string_view characters) noexcept;

    // An address of 1..15 characters as the A.5.2.3.2 chain: `lead` carries the first
    // three characters, then DATA, REP, DATA, REP carry the rest. Padded to a
    // multiple of three with ale_address_fill.
    [[nodiscard]] ::modem::common::Status add_address(Ale2GWordType lead, std::string_view address) noexcept;

    [[nodiscard]] std::span<const std::uint32_t> words() const noexcept { return std::span<const std::uint32_t>{mWords.data(), mCount}; }

    // A mutable view of the frame's words, for in-place transforms that keep the word count
    // fixed - notably linking protection (Appendix B), which encrypts each 24-bit word in place.
    // The frame stays the single source of truth; no copy is made.
    [[nodiscard]] std::span<std::uint32_t> mutable_words() noexcept { return std::span<std::uint32_t>{mWords.data(), mCount}; }

    [[nodiscard]] std::size_t word_count() const noexcept { return mCount; }

    // Symbols this frame puts on the air, and how long that takes.
    [[nodiscard]] std::size_t symbol_count() const noexcept { return mCount * ale_symbols_per_word; }
    [[nodiscard]] std::size_t duration_ms() const noexcept { return mCount * ale_redundant_word_ms; }

    void clear() noexcept { mCount = 0U; }

private:
    std::array<std::uint32_t, ale_max_frame_words> mWords{};
    std::size_t mCount{};
};

// How many redundant words are needed to outlast a scan period, so a scanning
// receiver catches the call (A.5.2.5 + the dwell times in `scanning-sounding`).
// Each redundant word is 392 ms; rounds up and always returns at least one.
[[nodiscard]] std::size_t ale_scanning_call_words(std::size_t scan_period_ms) noexcept;

// Ts, the scan period a call has to outlast. Table A-XV (printed p.113):
//   "Scan period: Ts >= C x Tdrw"    with Tdrw = 784 ms
// C is the only deployment term; the per-channel figure is normative. This is NOT
// C x the 200/500 ms minimum dwell - that error makes Ts a third of its real value.
[[nodiscard]] constexpr std::size_t ale_scan_period_ms(std::size_t channels) noexcept
{
    return channels * ale_detect_redundant_word_ms;
}

// A.5.2.5.1 requires the scanning call (Tsc) to EXCEED the scan period, and the
// A.5.3 worked example shows by how much: the scanning sound is "computed to exceed
// B's ... scan period (Ts) by at least a redundant sound time (Trs)". Trs is one
// leading redundant word, 2 Trw - so the margin is two words.
inline constexpr std::size_t ale_scanning_call_margin_words = 2U;

// Scanning-call length for a network of `channels` channels, in redundant words:
// ceil(Ts / Trw) + margin, which is 2C + 2 because Tdrw is exactly 2 Trw.
//
// Checked by the standard's own arithmetic (A.5.3, printed p.112): "In this
// five-channel example, with 'B' scanning at 5 chps, 'A' sounds for at least 12 Trw
// (4704 ms)."  C = 5 -> Ts = 3920 ms -> 10 words -> +2 -> 12. Asserted below.
[[nodiscard]] constexpr std::size_t ale_scanning_call_words_for_channels(std::size_t channels) noexcept
{
    const std::size_t period = ale_scan_period_ms(channels);
    const std::size_t words = (period + ale_redundant_word_ms - 1U) / ale_redundant_word_ms;
    return (words == 0U ? 1U : words) + ale_scanning_call_margin_words;
}

// The standard works this one example; if the formula stops reproducing it, the
// formula is wrong.
static_assert(ale_scanning_call_words_for_channels(5U) == 12U, "A.5.3 five-channel example: at least 12 Trw (4704 ms)");
static_assert(ale_scanning_call_words_for_channels(5U) * ale_redundant_word_ms == 4704U, "A.5.3 five-channel example: 12 Trw = 4704 ms");

// Sounding (A.5.3): a repeated conclusion carrying the sounder's own address.
// `conclusion` must be tis (invites responses) or twas (rejects them).
[[nodiscard]] ::modem::common::Status ale_build_sounding(Ale2GFrame& frame, Ale2GWordType conclusion, std::string_view own_address, std::size_t repeats) noexcept;

// An individual call (A.5.2.5 + A.5.5): scanning call, leading call, conclusion.
//
// `message_word`, when non-zero, is spliced in as a MESSAGE SECTION between the leading call
// and the conclusion - the position A.5.6 gives it, and the same parameter ale_build_reply
// takes. The caller today is the LQA REQUEST: A.5.4.2 says a call whose message section
// carries a CMD LQA word with KA1 set means the receiving station shall answer with an LQA
// report in the handshake, so the request and the local channel figures travel as one word
// (ale_build_lqa_word, orderwire/ale_lqa.hpp). One word is enough for that; a longer
// orderwire needs the CMD/DATA continuation chain, which is ale_build_message's job.
[[nodiscard]] ::modem::common::Status ale_build_individual_call(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion,
                                                                std::uint32_t message_word = 0U) noexcept;

// A reply inside an established exchange: the second and third legs of the A.5.5
// three-way handshake (response, then acknowledgment).
//
// NO SCANNING CALL, and that is the whole difference from ale_build_individual_call.
// The scanning call exists to catch a receiver that is stepping through channels
// (A.5.2.5); the peer in a handshake is already stopped and listening, so the reply carries
// no scanning call. It DOES carry the standard leading redundant word (Tlrw = 2 Trw): the
// first address word is doubled, so a one-word-address reply is [TO][TO][conclusion] - 3
// words, within A.4.2.3's <= 3-redundant-word cap for the response/acknowledgment. Under
// fading a single 392 ms word can be lost to a spectral null and the caller must acquire
// "TO <caller>" to accept (A.5.5.3.3), so the redundant copy is the one within-budget
// transmit lever against the CCIR-Poor linking floor; the assembler collapses the repeat.
//
// `conclusion` chooses which leg this is: TIS invites the next transmission (a
// response, which still needs the caller's acknowledgment), TWAS rejects one (an
// acknowledgment, which completes the handshake) - A.5.2.3.3.
// `message_word`, when non-zero, is spliced in as a MESSAGE SECTION between the address
// and the conclusion - the position A.5.6 gives it. The one caller today is the LQA
// report a station owes when the call that reached it set KA1 (A.5.4.2), which is why a
// single word is enough; a longer orderwire needs a span and a continuation chain.
[[nodiscard]] ::modem::common::Status ale_build_reply(Ale2GFrame& frame, std::string_view destination, std::string_view origin, Ale2GWordType conclusion, std::uint32_t message_word = 0U) noexcept;

// The same response with a whole message section: `message_words` are spliced in, in order, between
// the leading call and the conclusion. The caller builds them with their own preambles (CMD, then DATA
// and REP alternating, as ale_encode_amd and ale_encode_capabilities_report do). Used for a response
// that carries several orderwire functions at once, such as an LQA word, a capabilities report and a
// version message. An empty span is an ordinary reply.
[[nodiscard]] ::modem::common::Status ale_build_reply_words(Ale2GFrame& frame, std::string_view destination, std::string_view origin, Ale2GWordType conclusion,
                                                            std::span<const std::uint32_t> message_words) noexcept;

// A call carrying a message section. `orderwire` is placed in a CMD word (plus DATA
// continuation words for longer text). The characters are passed through verbatim, so a
// caller may send any controller-specific orderwire. For the FORMAL AMD message encoding
// (the ASCII-64 character subset, A.5.7.2) and the message CRC (A.5.6.1), see
// `orderwire/ale_orderwire.hpp` (`ale_encode_amd`, `ale_orderwire_fcs`).
[[nodiscard]] ::modem::common::Status ale_build_message(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::string_view orderwire, std::size_t scanning_words,
                                                        Ale2GWordType conclusion) noexcept;

// A REPLY-SHAPED frame carrying a message section: the leading call only (the whole
// destination twice, R3-09 - no scanning call, because the peer is linked or already
// stopped and listening), the same CMD/DATA orderwire chain and space padding as
// ale_build_message, then the conclusion. For a linked message, a station
// with an established individual link sends its AMD in this shape, concluded TIS -
// never TWAS, which this implementation treats as the A.5.5.3.5 termination.
// This frame-shape interpretation requires interoperability checking with the peer.
[[nodiscard]] ::modem::common::Status ale_build_reply_message(Ale2GFrame& frame, std::string_view destination, std::string_view origin, std::string_view orderwire, Ale2GWordType conclusion) noexcept;

// A broadcast call. An AllCall (A.5.2.4.7 / A.5.5.4.4) requests no response; an AnyCall
// (A.5.2.4.8 / A.5.5.4.5) requests slotted responses. Structurally each is an individual call
// to the special broadcast address, which must be the exclusive member of the calling cycle -
// so these validate the address KIND and then build that frame. `broadcast_address` is a global
// or selective pattern from ale_address.hpp (e.g. `ale_global_allcall_address`, or "@@F").
[[nodiscard]] ::modem::common::Status ale_build_allcall(Ale2GFrame& frame, std::string_view broadcast_address, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion) noexcept;
[[nodiscard]] ::modem::common::Status ale_build_anycall(Ale2GFrame& frame, std::string_view broadcast_address, std::string_view origin, std::size_t scanning_words, Ale2GWordType conclusion) noexcept;

// A group call (A.5.2.4.6, A.5.5.4.3): one call to an ad-hoc set of individually-addressed
// stations. The scanning call sends the UNIQUE first words in rotation, alternating THRU/REP;
// the leading call sends every full address TWICE with a TO lead (a REP where a TO would follow
// another TO); the conclusion carries the caller. Limits (A.5.5.4.3): at most
// ale_max_group_address_words address words in total and at most ale_max_group_first_words
// unique first words. `destinations` are individual addresses, 1..15 characters each.
[[nodiscard]] ::modem::common::Status ale_build_group_call(Ale2GFrame& frame, std::span<const std::string_view> destinations, std::string_view origin, std::size_t scanning_words,
                                                           Ale2GWordType conclusion) noexcept;

// A group acknowledgment (A.5.5.4.3.6, reached from A.5.5.4.5): the reply that acknowledges SEVERAL
// responders to a one-to-many call at once, addressed to "any subset of the members originally
// called". Its leading call carries "the full addresses of the stations addressed, sent twice,
// using the same syntax as in the call (A.5.5.4.3.2)": every address led by TO, a TO that would
// follow another TO becoming REP, the whole list twice, then the conclusion. There is no scanning
// call, because the responders are already stopped and listening, and no THRU, because the
// standard puts THRU only in a group scanning call. A receiver tells a REP-led member from a lost
// DATA word by the spacing of the words, which the assembler measures. The single-responder case
// is an ordinary ale_build_reply, which keeps that builder's leading redundant word (Tlrw); this
// builder is for two or more responders. `destinations` are the responders to acknowledge, 1..15
// characters each, with at most ale_max_group_first_words unique first words and
// ale_max_group_address_words address words in total.
[[nodiscard]] ::modem::common::Status ale_build_group_reply(Ale2GFrame& frame, std::span<const std::string_view> destinations, std::string_view origin, Ale2GWordType conclusion) noexcept;

// A null call (A.5.2.4.11): a calling cycle to the null address `@@@`, which is addressed to NOBODY
// and - by definition - carries NO conclusion (the null address is "calling cycle only, never a
// conclusion"). It therefore invites no response and links no one; a conformant receiver ignores it
// twice over (the null address pertains to no station, and an unconcluded frame states no intent).
// Its uses are a deliberate non-linking presence on a channel and, as `@@@` inside a group call's
// member list, the marker for an empty response slot (A.5.5.4.3). `scanning_words` is the length of
// the TO `@@@` calling cycle (>= 1). The frame has no origin, because it has no conclusion to carry
// one.
[[nodiscard]] ::modem::common::Status ale_build_null_call(Ale2GFrame& frame, std::size_t scanning_words) noexcept;

// Encode every word of the frame to its 49 tribits, back to back (a frame's words are
// contiguous on the air). Returns the symbol count written.
[[nodiscard]] ::modem::common::Result<std::size_t> ale_encode_frame(const Ale2GFrame& frame, std::span<std::uint8_t> symbols) noexcept;

} // namespace modem::m141
