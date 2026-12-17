// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/m141/lp/halfloop.hpp"
#include "modem/m141/lp/linking_protection.hpp"
#include "modem/m141/rx/receive_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// =============================================================================
// lp_receiver.hpp - the stateful linking-protection receive layer (Appendix B.5.3.2)
// =============================================================================
// linking_protection.* is deliberately STATELESS - it builds seeds and decrypts one word. A
// protected receiver, though, has no supplied word seed: it must try a small set of seed
// hypotheses on each post-Golay word, accept the one whose plaintext is a legal ALE word
// (ale_lp_word_plausible), and then TRACK the transmitter's word-number progression (figure B-4)
// so later words need only their (<=3) successors rather than the whole acquisition set. That
// state - the surviving hypotheses and the acquisition buffer - lives here, composed from the
// three pure helpers (ale_lp_acquisition_seeds, ale_lp_word_plausible, ale_lp_successors).
//
// ACQUISITION is confirmed over TWO words (B.4.4: a single word can decrypt plausibly under more
// than one seed by chance ~2.6% each; a second word makes a false lock vanishingly unlikely), so
// on_cipher_word buffers up to two ciphertext words before it forwards, then forwards both at once.
// TRACKING forwards each word as it arrives. Sync is dropped after ale_sync_loss_words consecutive
// implausible words, and the object re-acquires. Everything is bounded and allocation-free: a
// fixed hypothesis set and a two-word buffer, so this can be an automatic member of the station.
//
// The object is a pure transform: ciphertext words in, plaintext words out. It owns no clock; the
// application supplies the base TOD (set_tod), which the ALE entity maintains (B.4.5.a). AL-0
// (unprotected) never uses this - the station routes words straight to the assembler instead.
//
// ANTI-REPLAY (B.5.3.2, PI <= 2 s: "never accept two transmissions under one TOD") is the TOD
// OWNER's responsibility, not this per-word receiver's: replay defence needs a trusted, monotonic
// clock, which the ALE entity holds and advances via set_tod - it must not re-set an already-spent
// TOD. This object deliberately re-runs the +/-1 acquisition search on each transmission relative to
// whatever TOD it was last given, so it cannot itself distinguish a replay from a legitimate call at
// the same clock; enforcing monotonic TOD upstream is what closes that (kept out of the pure layer).
// =============================================================================

namespace modem::m141
{

// The most hypotheses held at once: three adjacent TODs x {w=0,w=1} x two phase interpretations,
// capped. In practice the set collapses to one within two words.
inline constexpr std::size_t ale_lp_receiver_max_hypotheses = 8U;

class Ale2GLpReceiver
{
public:
    // Configure the cipher key, the protection interval (ale_lp_pi_seconds(level)), and whether the
    // station accepts coarse-time requests (adds the two coarse-TOD acquisition seeds, B.5.3.2).
    void configure(const Ale2GHalfloopKey& key, std::uint8_t pi_seconds, bool accept_coarse_time) noexcept;

    // Set the current TOD hypothesis (date / coarse / fine time + frequency; the word field is
    // ignored). The application owns TOD and keeps it within +/-1 PI of the peer (B.4.5).
    void set_tod(const Ale2GLpSeedFields& base) noexcept;

    // Feed one post-Golay ciphertext word (its diagnostics/symbol_index preserved). Writes the
    // recovered plaintext word(s) to `out` - each a copy of the corresponding cipher word with its
    // `word` field decrypted - returning how many (0, 1, or 2; two when a buffered acquisition pair
    // confirms at once). `out` must hold at least two words.
    [[nodiscard]] std::size_t on_cipher_word(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept;

    [[nodiscard]] bool synced() const noexcept { return mSynced; }

    void reset() noexcept;

private:
    [[nodiscard]] std::uint32_t decrypt(std::uint32_t cipher_word, const Ale2GLpSeedFields& fields) const noexcept;
    void add_hypothesis(const Ale2GLpHypothesis& hypothesis) noexcept;
    void seed_tracking_from(const Ale2GLpHypothesis& confirmed) noexcept;
    [[nodiscard]] std::size_t track(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept;
    [[nodiscard]] std::size_t acquire(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept;

    Ale2GHalfloopKey mKey{};
    std::uint8_t mPiSeconds{};
    bool mAcceptCoarseTime{};
    bool mConfigured{};

    Ale2GLpSeedFields mBase{};

    bool mSynced{};
    std::array<Ale2GLpHypothesis, ale_lp_receiver_max_hypotheses> mHyps{}; // the expected-next states
    std::size_t mHypCount{};
    std::uint8_t mMissStreak{};

    std::array<Ale2GReceivedWord, 2U> mBuffer{}; // ciphertext words held during a two-word acquisition
    std::size_t mBufferCount{};
};

} // namespace modem::m141
