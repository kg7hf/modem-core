// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m141/lp/lp_receiver.hpp"

#include "modem/m141/rx/receive_types.hpp"

// =============================================================================
// lp_receiver.cpp - the LP receive FSM: acquisition seed search + figure B-4 tracking.
// =============================================================================

namespace modem::m141
{
namespace
{

// Two seeds have the same time-of-day when their date and coarse/fine time match (the word number
// is not part of the TOD). Used to prefer the on-time acquisition hypothesis.
[[nodiscard]] bool same_tod(const Ale2GLpSeedFields& lhs, const Ale2GLpSeedFields& rhs) noexcept
{
    return (lhs.month == rhs.month) && (lhs.day == rhs.day) && (lhs.coarse_minutes == rhs.coarse_minutes) && (lhs.fine_seconds == rhs.fine_seconds);
}

[[nodiscard]] bool same_hypothesis(const Ale2GLpHypothesis& lhs, const Ale2GLpHypothesis& rhs) noexcept
{
    return (lhs.phase == rhs.phase) && same_tod(lhs.fields, rhs.fields) && (lhs.fields.word == rhs.fields.word);
}

} // namespace

void Ale2GLpReceiver::configure(const Ale2GHalfloopKey& key, std::uint8_t pi_seconds, bool accept_coarse_time) noexcept
{
    mKey = key;
    mPiSeconds = pi_seconds;
    mAcceptCoarseTime = accept_coarse_time;
    mConfigured = true;
    reset();
}

void Ale2GLpReceiver::set_tod(const Ale2GLpSeedFields& base) noexcept
{
    mBase = base;
    mBase.word = 0U;
}

void Ale2GLpReceiver::reset() noexcept
{
    mSynced = false;
    mHypCount = 0U;
    mMissStreak = 0U;
    mBufferCount = 0U;
}

std::uint32_t Ale2GLpReceiver::decrypt(std::uint32_t cipher_word, const Ale2GLpSeedFields& fields) const noexcept
{
    return ale_lp_unprotect_word(cipher_word, mKey, fields);
}

void Ale2GLpReceiver::add_hypothesis(const Ale2GLpHypothesis& hypothesis) noexcept
{
    for (std::size_t index = 0U; index < mHypCount; ++index)
    {
        if (same_hypothesis(mHyps[index], hypothesis))
        {
            return; // already present
        }
    }

    if (mHypCount < mHyps.size())
    {
        mHyps[mHypCount] = hypothesis;
        ++mHypCount;
    }
}

void Ale2GLpReceiver::seed_tracking_from(const Ale2GLpHypothesis& confirmed) noexcept
{
    std::array<Ale2GLpHypothesis, ale_lp_successor_capacity> successors{};
    const std::size_t count = ale_lp_successors(confirmed, mPiSeconds, successors);

    for (std::size_t index = 0U; index < count; ++index)
    {
        add_hypothesis(successors[index]);
    }
}

std::size_t Ale2GLpReceiver::track(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept
{
    std::array<Ale2GLpHypothesis, ale_lp_receiver_max_hypotheses> plausible{};
    std::array<std::uint32_t, ale_lp_receiver_max_hypotheses> plaintexts{};
    std::size_t plausible_count = 0U;

    for (std::size_t index = 0U; index < mHypCount; ++index)
    {
        const std::uint32_t plaintext = decrypt(cipher_word.word, mHyps[index].fields);

        if (ale_lp_word_plausible(plaintext) && (plausible_count < plausible.size()))
        {
            plausible[plausible_count] = mHyps[index];
            plaintexts[plausible_count] = plaintext;
            ++plausible_count;
        }
    }

    if (plausible_count > 0U)
    {
        // The true word's seed usually appears in more than one surviving hypothesis (the same
        // (TOD, w) reached by different phase paths), so they agree on the plaintext; a wrong-seed
        // false-plausible collision (~2.6%) is a lone dissenter. Forward the plaintext the MOST
        // hypotheses agree on (ties keep the first). Any residual single-word error is self-limiting:
        // the collided hypothesis's successors fail the next word and are pruned, so tracking recovers
        // and the assembler tolerates the one bad word like a fade.
        std::uint32_t forwarded = plaintexts[0];
        std::size_t best_votes = 0U;

        for (std::size_t index = 0U; index < plausible_count; ++index)
        {
            std::size_t votes = 0U;

            for (std::size_t other = 0U; other < plausible_count; ++other)
            {
                if (plaintexts[other] == plaintexts[index])
                {
                    ++votes;
                }
            }

            if (votes > best_votes)
            {
                best_votes = votes;
                forwarded = plaintexts[index];
            }
        }

        // Advance to the union of the plausible hypotheses' successors.
        mHypCount = 0U;

        for (std::size_t index = 0U; index < plausible_count; ++index)
        {
            seed_tracking_from(plausible[index]);
        }

        mMissStreak = 0U;
        out[0] = cipher_word;
        out[0].word = forwarded;
        return 1U;
    }

    // No plausible decrypt: a faded/lost word, or sync is slipping.
    ++mMissStreak;

    if (mMissStreak >= ale_sync_loss_words)
    {
        mSynced = false;
        mHypCount = 0U;
        mMissStreak = 0U;
        mBufferCount = 0U;
        return acquire(cipher_word, out); // re-acquire starting from this word
    }

    // Keep word-number progression in step through the gap: advance each hypothesis by its primary
    // successor (the alternation / increment continues even when a word is dropped).
    for (std::size_t index = 0U; index < mHypCount; ++index)
    {
        std::array<Ale2GLpHypothesis, ale_lp_successor_capacity> successors{};
        const std::size_t count = ale_lp_successors(mHyps[index], mPiSeconds, successors);

        if (count > 0U)
        {
            mHyps[index] = successors[0];
        }
    }

    return 0U;
}

std::size_t Ale2GLpReceiver::acquire(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept
{
    if (mBufferCount < mBuffer.size())
    {
        mBuffer[mBufferCount] = cipher_word;
        ++mBufferCount;
    }

    // Resolve the buffer against the acquisition seed set, retrying once after dropping a stale
    // first word (bounded: the buffer never holds more than two words).
    for (int attempt = 0; attempt < 2; ++attempt)
    {
        std::array<Ale2GLpSeedFields, ale_lp_acquisition_capacity> seeds{};
        const std::size_t seed_count = ale_lp_acquisition_seeds(mBase, mPiSeconds, mAcceptCoarseTime, seeds);

        // Seeds under which the FIRST buffered word decrypts plausibly.
        std::array<Ale2GLpSeedFields, ale_lp_acquisition_capacity> matches{};
        std::size_t match_count = 0U;

        for (std::size_t index = 0U; index < seed_count; ++index)
        {
            if (ale_lp_word_plausible(decrypt(mBuffer[0].word, seeds[index])))
            {
                matches[match_count] = seeds[index];
                ++match_count;
            }
        }

        if (mBufferCount == 1U)
        {
            if (match_count == 0U)
            {
                mBufferCount = 0U; // not an LP word (noise): drop it
                return 0U;
            }

            if (match_count > 1U)
            {
                return 0U; // ambiguous: wait for a second word to confirm
            }

            // A single plausible seed: sync now. The phase is unknown from one word, so seed the
            // tracking set from both interpretations (their w=0 successors coincide).
            out[0] = mBuffer[0];
            out[0].word = decrypt(mBuffer[0].word, matches[0]);
            mHypCount = 0U;
            seed_tracking_from(Ale2GLpHypothesis{matches[0], Ale2GLpPhase::scanning_call});
            seed_tracking_from(Ale2GLpHypothesis{matches[0], Ale2GLpPhase::leading_call});
            mSynced = true;
            mMissStreak = 0U;
            mBufferCount = 0U;
            return 1U;
        }

        // mBufferCount == 2: confirm a first-word seed by decrypting the second word under one of
        // its figure-B-4 successors. Prefer the on-time (TOD == base) chain.
        bool have_chain = false;
        Ale2GLpSeedFields chain_first{};
        Ale2GLpHypothesis chain_second{};
        bool chain_on_time = false;

        for (std::size_t index = 0U; index < match_count; ++index)
        {
            for (const Ale2GLpPhase phase : {Ale2GLpPhase::scanning_call, Ale2GLpPhase::leading_call})
            {
                std::array<Ale2GLpHypothesis, ale_lp_successor_capacity> successors{};
                const Ale2GLpHypothesis start{matches[index], phase};
                const std::size_t count = ale_lp_successors(start, mPiSeconds, successors);

                for (std::size_t s = 0U; s < count; ++s)
                {
                    if (!ale_lp_word_plausible(decrypt(mBuffer[1].word, successors[s].fields)))
                    {
                        continue;
                    }

                    const bool on_time = same_tod(matches[index], mBase);

                    if (!have_chain || (on_time && !chain_on_time))
                    {
                        have_chain = true;
                        chain_first = matches[index];
                        chain_second = successors[s];
                        chain_on_time = on_time;
                    }
                }
            }
        }

        if (have_chain)
        {
            out[0] = mBuffer[0];
            out[0].word = decrypt(mBuffer[0].word, chain_first);
            out[1] = mBuffer[1];
            out[1].word = decrypt(mBuffer[1].word, chain_second.fields);
            mHypCount = 0U;
            seed_tracking_from(chain_second);
            mSynced = true;
            mMissStreak = 0U;
            mBufferCount = 0U;
            return 2U;
        }

        // No chain: the first buffered word was a false lock. Drop it, keep the second, and retry.
        mBuffer[0] = mBuffer[1];
        mBufferCount = 1U;
    }

    return 0U;
}

std::size_t Ale2GLpReceiver::on_cipher_word(const Ale2GReceivedWord& cipher_word, std::span<Ale2GReceivedWord> out) noexcept
{
    if (!mConfigured || out.empty())
    {
        if (!out.empty())
        {
            out[0] = cipher_word; // safety passthrough when not configured for LP
            return 1U;
        }

        return 0U;
    }

    if (mSynced)
    {
        return track(cipher_word, out);
    }

    return acquire(cipher_word, out);
}

} // namespace modem::m141
