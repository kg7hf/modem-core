// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// completion_gate_tests.cpp - the no-message gate on a burst's completion
// =============================================================================
// a detection at the correlation floor in a clip's trailing
// audio, which the stream released by loss of lock with no locked block and no message
// bits, still handed the operator 720 octets: main's windowed product, at agreement 0.489
// of 11520 bits, with no EOM and the clock unconverged, delivered by the completion job as
// the burst's octets. The job now refuses every delivery of a burst that carries no sign
// of a message: all four signs must be absent at once (no locked block with no message
// bits, no exact EOM, agreement under one half plus two over the square root of the bits
// compared, the clock unconverged), and one sign keeps the delivery, so a weak real burst
// is never refused. The refusal is counted and recorded with its figures; nothing is let
// go silently.
// =============================================================================

#include "modem/m110a/burst_completion.hpp"
#include "modem/m110a/burst_events.hpp"
#include "modem/m110a/streaming_burst_decoder.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <print>
#include <vector>

using ::modem::m110a::BodyReceiveFault;
using ::modem::m110a::BurstCompletion;
using ::modem::m110a::CompletionDelivery;
using ::modem::m110a::CompletionSeed;
using ::modem::m110a::CompletionWorkspace;
using ::modem::m110a::StreamingBurstDecoderOptions;

namespace
{

constexpr std::size_t product_octets = 720U;   // the false burst's delivery
constexpr std::size_t compared_bits = 11520U;  // the bits the product's re-encode compared
constexpr std::size_t chance_agreeing = 5635U; // 0.489 of them: a fair coin
constexpr std::size_t weak_agreeing = 6912U;   // 0.600: a weak real burst
constexpr std::size_t clock_windows = 41U;
constexpr float four_sigma_bound = 0.5F + 2.0F / 107.33F; // 0.5186 at 11520 bits (sqrt 107.33)

// The seed of the false burst as the live decoder handed it over: the windows' output held
// for the second pass, the stream's end, and the clock the selection measured.
CompletionSeed no_message_seed()
{
    CompletionSeed seed{};
    seed.burst = 7U;
    seed.ended = true;
    seed.end.reason = BodyReceiveFault::loss_of_lock;
    seed.end.eom_found = false;
    seed.end.blocks_completed = 1U;
    seed.end.message_bits = 0U;
    seed.end.locked_blocks = 0U;
    seed.end_locked_blocks = 0U;
    seed.hold_for_second_pass = true;
    seed.second_pass_option = true;
    seed.held_output.assign(product_octets, 0x5AU);
    seed.held_figure.add_agreement(chance_agreeing, compared_bits);
    seed.held_figure.set_exact_eom(false);
    seed.held_message_ended = false;
    seed.second_pass.clock_windows = clock_windows;
    seed.second_pass.clock_converged = false;
    seed.second_pass.clock_windows_any = clock_windows; // one pass's reading: the gate's figures are the same
    seed.second_pass.clock_converged_any = false;
    return seed;
}

struct Outcome
{
    std::vector<CompletionDelivery> deliveries;
    bool refused{};
    std::size_t refused_octets{};
    float bound{};
    std::uint32_t counted_refusals{};
    std::uint64_t counted_octets{};
};

// The job run as the host runs it (the selection, then the passes it armed), with no audio:
// the pass cannot run, so the product goes out as it is, or is refused.
Outcome run(CompletionSeed seed)
{
    StreamingBurstDecoderOptions options{};
    options.lane_selection = false;
    seed.lane_selection_option = false;
    CompletionWorkspace workspace{};
    auto job = std::make_unique<BurstCompletion>(std::move(seed), options);
    job->run_selection(workspace);
    job->run_passes(workspace);
    Outcome outcome{};
    job->take_deliveries(outcome.deliveries);
    outcome.refused = job->refused();
    outcome.refused_octets = job->second_pass_outcome().refused_octets;
    outcome.bound = job->second_pass_outcome().refusal_bound;
    outcome.counted_refusals = job->counters().completion_refused;
    outcome.counted_octets = job->counters().completion_refused_octets;
    return outcome;
}

} // namespace

TEST_CASE("A burst with no sign of a message is refused: no delivery, counted and recorded with its figures", "[completion][gate]")
{
    const auto outcome = run(no_message_seed());
    CHECK(outcome.deliveries.empty());
    CHECK(outcome.refused);
    CHECK(outcome.refused_octets == product_octets);
    CHECK(std::fabs(outcome.bound - four_sigma_bound) < 1.0e-3F);
    CHECK(outcome.counted_refusals == 1U);
    CHECK(outcome.counted_octets == product_octets);
    std::println("refused: {} octets, agreement {:.4f} under the bound {:.4f}", outcome.refused_octets, static_cast<double>(chance_agreeing) / static_cast<double>(compared_bits), outcome.bound);
}

// item 7: with the lanes' passes each pass records its own clock, the product's last
// (run order stream, best, product). A clock that converged against any pass's reference is
// a sign of a message; the product's pass reading last must not hide it.
TEST_CASE("A clock that converged on an earlier pass keeps the burst's delivery when the last pass's did not", "[completion][gate]")
{
    auto seed = no_message_seed(); // no locked block, no message bits, no exact EOM, chance agreement
    ::modem::m110a::ClockEstimate converged{};
    converged.windows = clock_windows;
    converged.quality = 6.0F;
    converged.converged = true;
    ::modem::m110a::ClockEstimate not_converged{};
    not_converged.windows = clock_windows;
    not_converged.converged = false;
    seed.second_pass = ::modem::m110a::SecondPassOutcome{};
    ::modem::m110a::record_pass_clock(seed.second_pass, converged, 0U);     // the best candidate's pass
    ::modem::m110a::record_pass_clock(seed.second_pass, not_converged, 0U); // the product's, read last
    const auto outcome = run(std::move(seed));
    CHECK_FALSE(outcome.refused);
    REQUIRE(outcome.deliveries.size() == 1U);
    CHECK(outcome.deliveries[0].octets.size() == product_octets);

    SECTION("no pass's clock converged: still refused")
    {
        auto none = no_message_seed();
        none.second_pass = ::modem::m110a::SecondPassOutcome{};
        ::modem::m110a::record_pass_clock(none.second_pass, not_converged, 0U);
        ::modem::m110a::record_pass_clock(none.second_pass, not_converged, 0U);
        CHECK(run(std::move(none)).refused);
    }
}

TEST_CASE("One sign of a message keeps the delivery: a locked block, message bits, an exact EOM, agreement above chance, or a converged clock", "[completion][gate]")
{
    SECTION("a weak burst with one locked block")
    {
        auto seed = no_message_seed();
        seed.end_locked_blocks = 1U;
        seed.end.locked_blocks = 1U;
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(outcome.deliveries[0].index == 0U);
        CHECK(outcome.deliveries[0].octets.size() == product_octets);
        CHECK(!outcome.refused);
        CHECK(outcome.counted_refusals == 0U);
    }
    SECTION("message bits read by the stream")
    {
        auto seed = no_message_seed();
        seed.end.message_bits = 944U;
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
    SECTION("an exact EOM in the product")
    {
        auto seed = no_message_seed();
        seed.held_figure.set_exact_eom(true);
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
    SECTION("agreement above chance")
    {
        auto seed = no_message_seed();
        seed.held_figure = {};
        seed.held_figure.add_agreement(weak_agreeing, compared_bits);
        seed.held_figure.set_exact_eom(false);
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
    SECTION("a converged clock")
    {
        auto seed = no_message_seed();
        seed.second_pass.clock_converged = true;
        seed.second_pass.clock_converged_any = true;
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
    SECTION("a clock never measured")
    {
        auto seed = no_message_seed();
        seed.second_pass.clock_windows = 0U;
        seed.second_pass.clock_windows_any = 0U;
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
    SECTION("a burst that did not end")
    {
        auto seed = no_message_seed();
        seed.ended = false;
        const auto outcome = run(std::move(seed));
        REQUIRE(outcome.deliveries.size() == 1U);
        CHECK(!outcome.refused);
    }
}

// item 2: the host's deadline (or a closed slot, or the stop) and the job race for the
// first delivery. The duplicate rule drops a job's copy equal to main's product only when main's
// product went out as the first delivery; a deadline that passed but lost the claim sent nothing.
TEST_CASE("A copy equal to main's product is dropped only when main's product went out first", "[completion][deadline]")
{
    auto seed = no_message_seed();
    seed.end_locked_blocks = 1U; // a sign of a message: the deliveries are kept
    seed.end.locked_blocks = 1U;
    const std::vector<std::uint8_t> main_product(product_octets, 0x5AU); // the held output, as no_message_seed sets it
    const std::vector<std::uint8_t> own_copy(product_octets, 0x3CU);     // the job's own decision, other octets
    StreamingBurstDecoderOptions options{};
    options.lane_selection = false;
    seed.lane_selection_option = false;

    SECTION("the deadline passed, but the job claimed first: main's product is offered as an alternate")
    {
        BurstCompletion job{std::move(seed), options};
        job.mark_deadline_hit();                 // the deadline's tick: past the bound, the claim still free
        job.offer_copy(own_copy, true);          // the job claims on the completion thread, in between
        CHECK_FALSE(job.claim_first_delivery()); // the deadline's claim loses: nothing of main's goes out
        job.offer_copy(main_product, false);     // the job's later copy, equal to main's product
        std::vector<CompletionDelivery> deliveries;
        job.take_deliveries(deliveries);
        REQUIRE(deliveries.size() == 2U);
        CHECK(deliveries[0].index == 0U);
        CHECK(deliveries[0].octets == own_copy);
        CHECK(deliveries[1].index != 0U);
        CHECK(deliveries[1].octets == main_product); // the host never received it
    }

    SECTION("main's product went out first: the same copy again is not offered, another is")
    {
        BurstCompletion job{std::move(seed), options};
        job.mark_deadline_hit();
        REQUIRE(job.claim_first_delivery_for_main()); // the deadline won: main's product is the burst's
        job.offer_copy(main_product, true);
        job.offer_copy(own_copy, false);
        std::vector<CompletionDelivery> deliveries;
        job.take_deliveries(deliveries);
        REQUIRE(deliveries.size() == 1U);
        CHECK(deliveries[0].index != 0U);
        CHECK(deliveries[0].octets == own_copy);
    }
}
