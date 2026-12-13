// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Linking-protection framing tests (MIL-STD-188-141D Appendix B): the 64-bit seed (figure B-3),
// the application-level protection intervals, per-word protect/unprotect, and word-number
// sequencing. The seed is pinned to the standard's worked example (8 May, 15:57:34, w=0,
// 1755 kHz -> 54 3B D8 80 00 01 75 50), which is the same seed the HALFLOOP-24 example uses.

#include "modem/m141/lp/halfloop.hpp"
#include "modem/m141/lp/linking_protection.hpp"
#include "modem/m141/lp/lp_receiver.hpp"
#include "modem/m141/profiles/ale_2g_profile.hpp"
#include "modem/m141/rx/frame_assembler.hpp"
#include "modem/m141/rx/receive_types.hpp"
#include "modem/m141/words/ale_frame.hpp"
#include "modem/m141/words/ale_word.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace modem_test
{

using ::modem::m141::Ale2GFrame;
using ::modem::m141::Ale2GFrameAssembler;
using ::modem::m141::Ale2GFrameElement;
using ::modem::m141::Ale2GHalfloopKey;
using ::modem::m141::Ale2GHalfloopSeed;
using ::modem::m141::Ale2GLpApplicationLevel;
using ::modem::m141::Ale2GLpHypothesis;
using ::modem::m141::Ale2GLpPhase;
using ::modem::m141::Ale2GLpReceiver;
using ::modem::m141::Ale2GLpSeedFields;
using ::modem::m141::Ale2GReceivedFrame;
using ::modem::m141::Ale2GReceivedWord;
using ::modem::m141::Ale2GWordType;
using ::modem::m141::ale_build_individual_call;
using ::modem::m141::ale_build_reply;
using ::modem::m141::ale_halfloop24_encrypt;
using ::modem::m141::ale_lp_acquisition_capacity;
using ::modem::m141::ale_lp_acquisition_seeds;
using ::modem::m141::ale_lp_advance_word;
using ::modem::m141::ale_lp_build_seed;
using ::modem::m141::ale_lp_fine_time_unknown;
using ::modem::m141::ale_lp_pi_seconds;
using ::modem::m141::ale_lp_protect_frame;
using ::modem::m141::ale_lp_protect_word;
using ::modem::m141::ale_lp_protect_words;
using ::modem::m141::ale_lp_successor_capacity;
using ::modem::m141::ale_lp_successors;
using ::modem::m141::ale_lp_unprotect_frame;
using ::modem::m141::ale_lp_unprotect_word;
using ::modem::m141::ale_lp_wmax;
using ::modem::m141::ale_lp_word_plausible;
using ::modem::m141::ale_max_frame_words;
using ::modem::m141::ale_pack_word;
using ::modem::m141::ale_symbols_per_word;

namespace
{

using namespace modem::m141;

constexpr Ale2GHalfloopKey lp_key = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6, 0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};

[[nodiscard]] Ale2GLpSeedFields example_fields() noexcept
{
    Ale2GLpSeedFields fields{};
    fields.month = 5U; // May
    fields.day = 8U;
    fields.coarse_minutes = (15U * 60U) + 57U; // 15:57
    fields.fine_seconds = 34U;
    fields.word = 0U;
    fields.frequency_hz = 1755000U; // 1755 kHz
    return fields;
}

void test_lp_seed_format() noexcept
{
    // Figure B-3 worked example.
    const Ale2GHalfloopSeed seed = ale_lp_build_seed(example_fields());
    const Ale2GHalfloopSeed expected = {0x54, 0x3B, 0xD8, 0x80, 0x00, 0x01, 0x75, 0x50};
    CHECK(seed == expected);

    // The word number lands in bits 27-34; bumping it changes byte 3 (bits 25-32) / byte 4.
    Ale2GLpSeedFields other = example_fields();
    other.word = 1U;
    CHECK(ale_lp_build_seed(other) != seed);

    // A different frequency changes the low four bytes (the BCD field), not the TOD bytes.
    Ale2GLpSeedFields freq = example_fields();
    freq.frequency_hz = 14109000U; // 14109 kHz
    const Ale2GHalfloopSeed freq_seed = ale_lp_build_seed(freq);
    CHECK(freq_seed[0] == seed[0]); // date byte unchanged
    CHECK(freq_seed[1] == seed[1]);
    CHECK(freq_seed != seed); // frequency field differs
}

void test_lp_application_levels() noexcept
{
    CHECK(ale_lp_pi_seconds(Ale2GLpApplicationLevel::al0_unprotected) == 0U);
    CHECK(ale_lp_pi_seconds(Ale2GLpApplicationLevel::al1_unclassified) == 60U);
    CHECK(ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced) == 2U);
    // wmax per protection interval (B.5.3.1.c).
    CHECK(ale_lp_wmax(1U) == 2U);
    CHECK(ale_lp_wmax(2U) == 5U);
    CHECK(ale_lp_wmax(60U) == 153U);
    CHECK(ale_lp_wmax(3U) == 0U); // undefined PI
}

void test_lp_protect_unprotect() noexcept
{
    const Ale2GLpSeedFields fields = example_fields();

    // Protect == HALFLOOP-24 under the built seed; and it matches the standard's vector.
    const std::uint32_t protectedw = ale_lp_protect_word(0x010203U, lp_key, fields);
    CHECK(protectedw == 0xF28C1EU);
    CHECK(protectedw == ale_halfloop24_encrypt(0x010203U, lp_key, ale_lp_build_seed(fields)));
    CHECK(ale_lp_unprotect_word(protectedw, lp_key, fields) == 0x010203U);

    // Different word numbers protect the same plaintext differently (per-word seeding).
    Ale2GLpSeedFields w0 = fields;
    w0.word = 0U;
    Ale2GLpSeedFields w1 = fields;
    w1.word = 1U;
    CHECK(ale_lp_protect_word(0x123456U, lp_key, w0) != ale_lp_protect_word(0x123456U, lp_key, w1));
}

void test_lp_word_sequencing() noexcept
{
    // A 2 s PI (wmax = 5): word increments to 5, then rolls over, advancing the TOD by 2 s.
    Ale2GLpSeedFields fields{};
    fields.coarse_minutes = 100U;
    fields.fine_seconds = 0U;
    fields.word = 0U;

    for (std::uint8_t step = 1U; step <= 5U; ++step)
    {
        ale_lp_advance_word(fields, 2U, 5U);
        CHECK(fields.word == step);
        CHECK(fields.fine_seconds == 0U); // TOD unchanged while w <= wmax
    }

    ale_lp_advance_word(fields, 2U, 5U); // w was 5 = wmax -> reset, TOD += 2 s
    CHECK(fields.word == 0U);
    CHECK(fields.fine_seconds == 2U);
    CHECK(fields.coarse_minutes == 100U);

    // Fine time rolls into coarse time at 60 s.
    Ale2GLpSeedFields roll{};
    roll.coarse_minutes = 100U;
    roll.fine_seconds = 58U;
    roll.word = 5U;
    ale_lp_advance_word(roll, 2U, 5U); // 58 + 2 = 60 -> fine 0, coarse +1
    CHECK(roll.fine_seconds == 0U);
    CHECK(roll.coarse_minutes == 101U);

    // A 60 s PI (wmax = 153) advances whole minutes and keeps fine time all ones.
    Ale2GLpSeedFields coarse{};
    coarse.coarse_minutes = 100U;
    coarse.fine_seconds = ale_lp_fine_time_unknown;
    coarse.word = 153U;
    ale_lp_advance_word(coarse, 60U, 153U);
    CHECK(coarse.word == 0U);
    CHECK(coarse.coarse_minutes == 101U);
    CHECK(coarse.fine_seconds == ale_lp_fine_time_unknown);

    // Midnight rolls the date: 23:59 + 1 minute -> 00:00 on the next day.
    Ale2GLpSeedFields midnight{};
    midnight.month = 5U;
    midnight.day = 8U;
    midnight.coarse_minutes = 1439U; // 23:59
    midnight.fine_seconds = ale_lp_fine_time_unknown;
    midnight.word = 153U;
    ale_lp_advance_word(midnight, 60U, 153U);
    CHECK(midnight.coarse_minutes == 0U);
    CHECK(midnight.day == 9U);
    CHECK(midnight.month == 5U);
}

// Reassemble a run of 24-bit words the way the receiver would, at the real on-air spacing, and
// return the completed frame. Used to prove that a PROTECTED transmission does not reassemble
// into the plaintext call, while an UNPROTECTED one does.
[[nodiscard]] Ale2GReceivedFrame reassemble(std::span<const std::uint32_t> words) noexcept
{
    Ale2GFrameAssembler assembler{};
    std::size_t symbol = 100U;

    for (const std::uint32_t value : words)
    {
        Ale2GReceivedWord received{};
        received.word = value;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;
        (void)assembler.add(received);
    }

    (void)assembler.flush();
    return assembler.completed();
}

[[nodiscard]] bool identity_is(const Ale2GReceivedFrame& frame, std::string_view destination, std::string_view origin) noexcept
{
    const Ale2GFrameElement* to = frame.destination();
    const Ale2GFrameElement* from = frame.origin();
    return (to != nullptr) && (from != nullptr) && (to->view() == destination) && (from->view() == origin);
}

void test_lp_protect_frame_roundtrip() noexcept
{
    const Ale2GLpSeedFields fields = example_fields();
    const std::uint8_t pi = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced); // 2 s

    // A reply carries no scanning call, so tsc_words = 0 (B.5.3.1.d).
    Ale2GFrame plain{};
    CHECK(ale_build_reply(plain, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());

    std::array<std::uint32_t, ale_max_frame_words> original{};
    const std::size_t count = plain.word_count();
    for (std::size_t index = 0U; index < count; ++index)
    {
        original[index] = plain.words()[index];
    }

    // An unprotected receiver reassembles the plaintext reply cleanly.
    CHECK(identity_is(reassemble(plain.words()), "BRAVO", "KG7HF"));

    // Protect in place. Word 0 is the body's first word (tsc = 0), so it must equal the single-word
    // cipher under the base TOD with w = 0 - the one numeric anchor (G.10.5.3) carried to the frame.
    Ale2GFrame protectedf = plain;
    ale_lp_protect_frame(protectedf, lp_key, fields, pi, 0U);

    Ale2GLpSeedFields w0 = fields;
    w0.word = 0U;
    CHECK(protectedf.words()[0] == ale_lp_protect_word(original[0], lp_key, w0));
    CHECK(protectedf.words()[0] != original[0]);

    // A receiver with no key (or the wrong key) cannot reassemble the call: the protected words do
    // not carry the plaintext TO/TIS identity.
    CHECK(!identity_is(reassemble(protectedf.words()), "BRAVO", "KG7HF"));

    // Unprotect inverts protect exactly: every word returns, and the call reassembles again.
    Ale2GFrame recovered = protectedf;
    ale_lp_unprotect_frame(recovered, lp_key, fields, pi, 0U);
    for (std::size_t index = 0U; index < count; ++index)
    {
        CHECK(recovered.words()[index] == original[index]);
    }
    CHECK(identity_is(reassemble(recovered.words()), "BRAVO", "KG7HF"));

    // The wrong key does not recover the plaintext.
    constexpr Ale2GHalfloopKey wrong_key = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    Ale2GFrame wrong = protectedf;
    ale_lp_unprotect_frame(wrong, lp_key, fields, pi, 0U); // right key -> plaintext (checked above)
    Ale2GFrame wrong2 = protectedf;
    ale_lp_unprotect_frame(wrong2, wrong_key, fields, pi, 0U);
    bool any_differs = false;
    for (std::size_t index = 0U; index < count; ++index)
    {
        any_differs = any_differs || (wrong2.words()[index] != original[index]);
    }
    CHECK(any_differs);
}

void test_lp_protect_frame_scanning_call() noexcept
{
    const Ale2GLpSeedFields fields = example_fields();
    const std::uint8_t pi = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced);

    // An individual call HAS a scanning call: those leading words alternate w = 0/1 (B.5.3.1.a).
    Ale2GFrame plain{};
    const std::size_t scanning = 3U; // odd -> the Tsc sequence starts at w = 1 and ends at w = 1
    CHECK(ale_build_individual_call(plain, "BRAVO", "KG7HF", scanning, Ale2GWordType::tis).is_ok());

    std::array<std::uint32_t, ale_max_frame_words> original{};
    const std::size_t count = plain.word_count();
    CHECK(count > scanning);
    for (std::size_t index = 0U; index < count; ++index)
    {
        original[index] = plain.words()[index];
    }

    Ale2GFrame protectedf = plain;
    ale_lp_protect_frame(protectedf, lp_key, fields, pi, scanning);

    // Last scanning word is w = 1; first body word is w = 0 (B.5.3.1.a-b).
    Ale2GLpSeedFields w1 = fields;
    w1.word = 1U;
    Ale2GLpSeedFields w0 = fields;
    w0.word = 0U;
    CHECK(protectedf.words()[scanning - 1U] == ale_lp_protect_word(original[scanning - 1U], lp_key, w1));
    CHECK(protectedf.words()[scanning] == ale_lp_protect_word(original[scanning], lp_key, w0));

    // First scanning word: scanning = 3 is odd, so it also starts at w = 1.
    CHECK(protectedf.words()[0] == ale_lp_protect_word(original[0], lp_key, w1));

    // Full round-trip with the same tsc_words returns the original frame.
    Ale2GFrame recovered = protectedf;
    ale_lp_unprotect_frame(recovered, lp_key, fields, pi, scanning);
    for (std::size_t index = 0U; index < count; ++index)
    {
        CHECK(recovered.words()[index] == original[index]);
    }

    // A mismatched tsc_words mis-sequences the frame: unprotect with tsc_words = 0 does NOT recover it.
    Ale2GFrame mis = protectedf;
    ale_lp_unprotect_frame(mis, lp_key, fields, pi, 0U);
    bool any_differs = false;
    for (std::size_t index = 0U; index < count; ++index)
    {
        any_differs = any_differs || (mis.words()[index] != original[index]);
    }
    CHECK(any_differs);
}

void test_lp_word_plausible() noexcept
{
    // A legal ALE address/calling-cycle word (Basic-38 characters) is plausible (B.4.4/B.4.5).
    CHECK(ale_lp_word_plausible(ale_pack_word(Ale2GWordType::to, 'B', 'R', 'A')));
    CHECK(ale_lp_word_plausible(ale_pack_word(Ale2GWordType::tis, 'K', 'G', '7')));
    CHECK(ale_lp_word_plausible(ale_pack_word(Ale2GWordType::data, 'V', 'O', '@'))); // '@' is Basic-38 fill

    // The G.10.5.3 ciphertext 0xF28C1E is NOT plausible (char1 = 0x14, a control char).
    CHECK(!ale_lp_word_plausible(0xF28C1EU));
    // Lowercase is outside Basic-38.
    CHECK(!ale_lp_word_plausible(ale_pack_word(Ale2GWordType::cmd, 'a', 'b', 'c')));
}

void test_lp_acquisition_seeds() noexcept
{
    Ale2GLpSeedFields base = example_fields();
    base.word = 0U;
    std::array<Ale2GLpSeedFields, ale_lp_acquisition_capacity> seeds{};

    CHECK(ale_lp_acquisition_seeds(base, 2U, false, seeds) == 6U); // three adjacent TODs x w in {0,1}
    CHECK(ale_lp_acquisition_seeds(base, 2U, true, seeds) == 8U);  // + coarse-only TOD x w in {0,1}

    // A word protected at the base TOD with w = 1 is recovered by exactly one acquisition seed.
    Ale2GLpSeedFields at_w1 = base;
    at_w1.word = 1U;
    const std::uint32_t protectedw = ale_lp_protect_word(0x123456U, lp_key, at_w1);
    const std::size_t count = ale_lp_acquisition_seeds(base, 2U, false, seeds);
    std::size_t recoveries = 0U;
    for (std::size_t index = 0U; index < count; ++index)
    {
        if (ale_lp_unprotect_word(protectedw, lp_key, seeds[index]) == 0x123456U)
        {
            ++recoveries;
        }
    }
    CHECK(recoveries == 1U);

    // A TOD two PIs away has no seed in the set that recovers it.
    Ale2GLpSeedFields far = base;
    far.fine_seconds += 4U; // +2 PI (2 s each)
    far.word = 1U;
    const std::uint32_t far_word = ale_lp_protect_word(0x123456U, lp_key, far);
    std::size_t far_recoveries = 0U;
    for (std::size_t index = 0U; index < count; ++index)
    {
        if (ale_lp_unprotect_word(far_word, lp_key, seeds[index]) == 0x123456U)
        {
            ++far_recoveries;
        }
    }
    CHECK(far_recoveries == 0U);
}

void test_lp_successors() noexcept
{
    Ale2GLpSeedFields base = example_fields();
    std::array<Ale2GLpHypothesis, ale_lp_successor_capacity> out{};

    // Tsc N/1 -> {N/0, (N+1)/0, N/2(leading)} (B.5.3.2 worked narrative).
    Ale2GLpHypothesis tsc1{};
    tsc1.fields = base;
    tsc1.fields.word = 1U;
    tsc1.phase = Ale2GLpPhase::scanning_call;
    CHECK(ale_lp_successors(tsc1, 2U, out) == 3U);
    CHECK((out[0].fields.word == 0U) && (out[0].phase == Ale2GLpPhase::scanning_call));
    CHECK((out[1].fields.word == 0U) && (out[1].phase == Ale2GLpPhase::scanning_call)); // (N+1)/0
    CHECK(out[1].fields.fine_seconds == base.fine_seconds + 2U);
    CHECK((out[2].fields.word == 2U) && (out[2].phase == Ale2GLpPhase::leading_call));

    // Tsc N/0 -> N/1.
    Ale2GLpHypothesis tsc0{};
    tsc0.fields = base;
    tsc0.fields.word = 0U;
    tsc0.phase = Ale2GLpPhase::scanning_call;
    CHECK(ale_lp_successors(tsc0, 2U, out) == 1U);
    CHECK((out[0].fields.word == 1U) && (out[0].phase == Ale2GLpPhase::scanning_call));

    // Tlc N/w -> N/(w+1) until wmax (5 for a 2 s PI), then (N+1)/0.
    Ale2GLpHypothesis tlc{};
    tlc.fields = base;
    tlc.fields.word = 3U;
    tlc.phase = Ale2GLpPhase::leading_call;
    CHECK(ale_lp_successors(tlc, 2U, out) == 1U);
    CHECK((out[0].fields.word == 4U) && (out[0].phase == Ale2GLpPhase::leading_call));
    tlc.fields.word = 5U; // wmax
    CHECK(ale_lp_successors(tlc, 2U, out) == 1U);
    CHECK((out[0].fields.word == 0U) && (out[0].phase == Ale2GLpPhase::leading_call));
    CHECK(out[0].fields.fine_seconds == base.fine_seconds + 2U);
}

// Feed a protected frame's words through Ale2GLpReceiver and collect the forwarded plaintext, at the
// real on-air spacing so the symbol_index carried through the decrypt is realistic.
[[nodiscard]] std::size_t receive_lp(Ale2GLpReceiver& receiver, std::span<const std::uint32_t> cipher, std::span<std::uint32_t> out) noexcept
{
    std::size_t total = 0U;
    std::size_t symbol = 100U;
    for (const std::uint32_t word : cipher)
    {
        Ale2GReceivedWord received{};
        received.word = word;
        received.symbol_index = symbol;
        symbol += ale_symbols_per_word;

        std::array<Ale2GReceivedWord, 2U> forwarded{};
        const std::size_t count = receiver.on_cipher_word(received, forwarded);
        for (std::size_t index = 0U; (index < count) && (total < out.size()); ++index)
        {
            out[total] = forwarded[index].word;
            ++total;
        }
    }
    return total;
}

void test_lp_receiver_reply() noexcept
{
    const std::uint8_t pi = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced);

    Ale2GFrame plain{};
    CHECK(ale_build_reply(plain, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());

    std::array<std::uint32_t, ale_max_frame_words> cipher{};
    const std::size_t count = plain.word_count();
    for (std::size_t index = 0U; index < count; ++index)
    {
        cipher[index] = plain.words()[index];
    }
    ale_lp_protect_words(std::span<std::uint32_t>{cipher.data(), count}, lp_key, example_fields(), pi, 0U);

    Ale2GLpReceiver receiver{};
    receiver.configure(lp_key, pi, false);
    receiver.set_tod(example_fields());

    std::array<std::uint32_t, ale_max_frame_words> recovered{};
    const std::size_t forwarded = receive_lp(receiver, std::span<const std::uint32_t>{cipher.data(), count}, recovered);
    CHECK(forwarded == count);
    CHECK(receiver.synced());
    CHECK(identity_is(reassemble(std::span<const std::uint32_t>{recovered.data(), forwarded}), "BRAVO", "KG7HF"));
}

void test_lp_receiver_call_with_scanning() noexcept
{
    const std::uint8_t pi = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced);

    // An individual call HAS a scanning call (Tsc), so the receiver must track the w=0/1 alternation
    // and hand off to the Tlc body.
    Ale2GFrame plain{};
    const std::size_t scanning = 3U;
    CHECK(ale_build_individual_call(plain, "BRAVO", "KG7HF", scanning, Ale2GWordType::tis).is_ok());

    std::array<std::uint32_t, ale_max_frame_words> cipher{};
    const std::size_t count = plain.word_count();
    for (std::size_t index = 0U; index < count; ++index)
    {
        cipher[index] = plain.words()[index];
    }
    ale_lp_protect_words(std::span<std::uint32_t>{cipher.data(), count}, lp_key, example_fields(), pi, scanning);

    Ale2GLpReceiver receiver{};
    receiver.configure(lp_key, pi, false);
    receiver.set_tod(example_fields());

    std::array<std::uint32_t, ale_max_frame_words> recovered{};
    const std::size_t forwarded = receive_lp(receiver, std::span<const std::uint32_t>{cipher.data(), count}, recovered);
    CHECK(forwarded == count);
    CHECK(identity_is(reassemble(std::span<const std::uint32_t>{recovered.data(), forwarded}), "BRAVO", "KG7HF"));
}

void test_lp_receiver_wrong_key() noexcept
{
    const std::uint8_t pi = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al2_unclassified_enhanced);

    Ale2GFrame plain{};
    CHECK(ale_build_reply(plain, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());
    std::array<std::uint32_t, ale_max_frame_words> cipher{};
    const std::size_t count = plain.word_count();
    for (std::size_t index = 0U; index < count; ++index)
    {
        cipher[index] = plain.words()[index];
    }
    ale_lp_protect_words(std::span<std::uint32_t>{cipher.data(), count}, lp_key, example_fields(), pi, 0U);

    constexpr Ale2GHalfloopKey wrong_key = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    Ale2GLpReceiver receiver{};
    receiver.configure(wrong_key, pi, false);
    receiver.set_tod(example_fields());

    std::array<std::uint32_t, ale_max_frame_words> recovered{};
    const std::size_t forwarded = receive_lp(receiver, std::span<const std::uint32_t>{cipher.data(), count}, recovered);
    // The wrong key cannot recover the plaintext identity.
    CHECK(!identity_is(reassemble(std::span<const std::uint32_t>{recovered.data(), forwarded}), "BRAVO", "KG7HF"));
}

void test_lp_al1_fine_time_clamp() noexcept
{
    // AL-1 (60 s PI) forces the seed's fine-time field all-ones regardless of the caller's value
    // (B.5.2.3), so the ciphertext is independent of the supplied fine time - a spec-compliant AL-1
    // peer (whose fine is always all-ones) then builds the same seed.
    const std::uint8_t pi60 = ale_lp_pi_seconds(Ale2GLpApplicationLevel::al1_unclassified);
    CHECK(pi60 == 60U);

    Ale2GFrame plain{};
    CHECK(ale_build_reply(plain, "BRAVO", "KG7HF", Ale2GWordType::tis).is_ok());
    const std::size_t count = plain.word_count();

    std::array<std::uint32_t, ale_max_frame_words> with_real{};
    std::array<std::uint32_t, ale_max_frame_words> with_ones{};
    for (std::size_t index = 0U; index < count; ++index)
    {
        with_real[index] = plain.words()[index];
        with_ones[index] = plain.words()[index];
    }

    Ale2GLpSeedFields real = example_fields(); // fine_seconds = 34
    Ale2GLpSeedFields ones = example_fields();
    ones.fine_seconds = ale_lp_fine_time_unknown;

    ale_lp_protect_words(std::span<std::uint32_t>{with_real.data(), count}, lp_key, real, pi60, 0U);
    ale_lp_protect_words(std::span<std::uint32_t>{with_ones.data(), count}, lp_key, ones, pi60, 0U);
    for (std::size_t index = 0U; index < count; ++index)
    {
        CHECK(with_real[index] == with_ones[index]); // the caller's fine value made no difference
    }

    // A receiver at AL-1, given the same (unclamped) TOD, still recovers the call.
    Ale2GLpReceiver receiver{};
    receiver.configure(lp_key, pi60, false);
    receiver.set_tod(real);
    std::array<std::uint32_t, ale_max_frame_words> recovered{};
    const std::size_t forwarded = receive_lp(receiver, std::span<const std::uint32_t>{with_real.data(), count}, recovered);
    CHECK(identity_is(reassemble(std::span<const std::uint32_t>{recovered.data(), forwarded}), "BRAVO", "KG7HF"));
}

} // namespace

void run_ale_2g_linking_protection_tests() noexcept
{
    test_lp_seed_format();
    test_lp_application_levels();
    test_lp_protect_unprotect();
    test_lp_word_sequencing();
    test_lp_protect_frame_roundtrip();
    test_lp_protect_frame_scanning_call();
    test_lp_word_plausible();
    test_lp_acquisition_seeds();
    test_lp_successors();
    test_lp_receiver_reply();
    test_lp_receiver_call_with_scanning();
    test_lp_receiver_wrong_key();
    test_lp_al1_fine_time_clamp();
}

} // namespace modem_test
