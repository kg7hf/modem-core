// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// turbo_equalizer_tests - the turbo equalizer (modem/m110a/turbo_equalizer.hpp): the
// decoder's agreement figure as counts, and the noiseless whole-block cases moved to
// Catch2 from the portable suite.
// -----------------------------------------------------------------------------
// The agreement figure (TurboIterationReport::decoder_agreement) is the fraction of the
// rate-1/2 coded bits on which the decoder's extrinsic agrees in sign with the channel
// observation. AgreementCount carries it as two counts so the windows of a burst can pool
// them over the blocks each delivers: the pure
// cases pin the counting on hand-built spans, and the whole-burst case pins that
// decode_serial_burst reports exactly the figure an observer saw last.
//
// The noiseless cases (c), (c1) and (c2) of the portable suite's turbo equalizer group
// move here with the 20% rule's port of phase 3: a 600S block through a static
// two-path T/2 channel decodes exactly in iteration 1, the next iteration exits early,
// the probe-row rule picks the clean rows on this geometry, and the seed-frequency
// arbitration survives either source 35 Hz off. They need the CIR engine.
// =============================================================================

#include "modem/m110a/turbo_equalizer.hpp"

#include "modem/common/bits.hpp"
#include "modem/common/cir_equalizer.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/receiver.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/synchronization.hpp"
#include "tests/m110_import/m110a/two_pass_test_signals.hpp"
#include "tests/m110_import/support/impairments.hpp"
#include "tests/m110_import/support/test_channel.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#if M110_BODY_RECEIVER_CIR_ENGINE

using ::modem::common::BodyInterleave;
using ::modem::common::DataRate;
using ::modem::common::IQSample;
using ::modem::common::low_bits;
using ::modem::m110a::acquire_body_preamble;
using ::modem::m110a::AgreementCount;
using ::modem::m110a::BodyAcquisition;
using ::modem::m110a::BodyAcquisitionConfig;
using ::modem::m110a::BodyAdaptiveReceiver;
using ::modem::m110a::BodyBlockPlan;
using ::modem::m110a::BodyDataEqualizer;
using ::modem::m110a::BodyDecodeScratch;
using ::modem::m110a::BodyEncodeScratch;
using ::modem::m110a::BodyEncodeState;
using ::modem::m110a::BodyMode;
using ::modem::m110a::count_decoder_agreement;
using ::modem::m110a::decode_serial_burst;
using ::modem::m110a::SerialBurstDecodeOptions;
using ::modem::m110a::TurboAnchor;
using ::modem::m110a::TurboEqualizer;
using ::modem::m110a::TurboEqualizerOptions;
using ::modem::m110a::TurboEqualizerResult;
using ::modem::m110a::TurboEqualizerWorkspace;
using ::modem::m110a::TurboIterationObserver;
using ::modem::m110a::TurboIterationReport;
using ::modem::m110a::TurboProbeRows;
using ::modem::m110a::TurboSeedFrequency;
using ::modem_test::ChannelSpec;
using ::modem_test::DeterministicRng;
using ::modem_test::make_clocked_capture;

namespace
{

// The last agreement an engine reported to its observer, and how many reports came.
struct AgreementTrace final : TurboIterationObserver
{
    float last_agreement{};
    std::size_t reports{};

    void on_iteration(const TurboIterationReport& report) noexcept override
    {
        last_agreement = report.decoder_agreement;
        ++reports;
    }
};

// The pure cases read the counts off hand-built figures: bit pair i is the coded indices
// 2 i and 2 i + 1.
constexpr std::size_t bit_pairs = 4U;
constexpr std::size_t coded_indices = 2U * bit_pairs;

// The ratios the counts give, and the agreement of a decode of noise: a decode of a real
// signal is above it.
constexpr float one_half = 0.5F;
constexpr float three_quarters = 0.75F;
constexpr float chance_agreement = 0.5F;

// The decoder's extrinsic against an all-positive channel: it agrees at coded indices 0,
// 2, 3 and 6 and disagrees at 1, 4, 5 and 7.
constexpr std::array<float, coded_indices> positive_channel{1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F};
constexpr std::array<float, coded_indices> mixed_extrinsic{2.0F, -2.0F, 2.0F, 2.0F, -2.0F, -2.0F, 2.0F, -2.0F};

// The whole-burst case: a 2400S burst of a few blocks, at an SNR low enough that the
// decoder disagrees with the channel on some bits (a figure of exactly one would make the
// equality with the observer's last report hold for the wrong reasons).
constexpr BodyMode burst_mode{DataRate::bps2400, BodyInterleave::short_block};
constexpr std::size_t burst_octets = 900U;
constexpr std::uint64_t burst_seed = 31U;
constexpr double no_clock_error_ppm = 0.0;
constexpr std::size_t burst_lead_samples = 12000U; // a quarter second of line, inside the default acquisition scan
constexpr std::size_t burst_tail_samples = 12000U;
constexpr float burst_snr_db = 10.0F;
constexpr std::uint64_t channel_seed = 77U;

ChannelSpec noisy_channel()
{
    ChannelSpec channel{};
    channel.snr_db = burst_snr_db;
    channel.seed = channel_seed;
    return channel;
}

} // namespace

TEST_CASE("A bit where either figure is exactly zero is not counted", "[turbo_equalizer][agreement]")
{
    // Index 0: both figures nonzero and agreeing. Index 1: the channel figure zero. Index 2: the
    // extrinsic zero. Index 3: the channel zero again. Index 4: both zero. Index 5: both nonzero
    // and disagreeing. Indices 6 and 7: both nonzero and agreeing.
    constexpr std::array<float, coded_indices> channel{1.0F, 0.0F, -2.0F, 0.0F, 0.0F, 3.0F, 1.0F, 1.0F};
    constexpr std::array<float, coded_indices> extrinsic{4.0F, 5.0F, 0.0F, -1.0F, 0.0F, -6.0F, 7.0F, 8.0F};
    const auto count = count_decoder_agreement(channel, extrinsic, 0U, bit_pairs);
    CHECK(count.counted == 4U);  // indices 0, 5, 6 and 7
    CHECK(count.agreeing == 3U); // all but index 5

    // A figure that is tiny but not zero is counted.
    constexpr float tiny = std::numeric_limits<float>::min();
    const std::array<float, 2U> small_channel{tiny, -tiny};
    const std::array<float, 2U> small_extrinsic{tiny, tiny};
    const auto small = count_decoder_agreement(small_channel, small_extrinsic, 0U, 1U);
    CHECK(small.counted == 2U);
    CHECK(small.agreeing == 1U);

    // Nothing but zeros counts nothing.
    const std::array<float, 4U> zeros{};
    const auto none = count_decoder_agreement(zeros, zeros, 0U, 2U);
    CHECK(none.counted == 0U);
    CHECK(none.agreeing == 0U);
}

TEST_CASE("Agreement is the sign match, whatever the magnitudes", "[turbo_equalizer][agreement]")
{
    const std::array<float, 8U> channel{1.0F, -1.0F, 1.0F, -1.0F, 0.001F, -250.0F, 9.0F, -0.5F};
    const std::array<float, 8U> extrinsic{5.0F, -5.0F, -5.0F, 5.0F, 400.0F, -0.002F, -1.0F, 1.0F};
    const auto count = count_decoder_agreement(channel, extrinsic, 0U, 4U);
    CHECK(count.counted == 8U);
    CHECK(count.agreeing == 4U); // indices 0, 1, 4 and 5; the signs differ at 2, 3, 6 and 7
}

TEST_CASE("The range is information bits: bit b covers coded indices 2 b and 2 b + 1", "[turbo_equalizer][agreement]")
{
    const auto count = [](std::size_t first_bit, std::size_t last_bit) { return count_decoder_agreement(positive_channel, mixed_extrinsic, first_bit, last_bit); };

    const auto whole = count(0U, bit_pairs);
    CHECK(whole.counted == coded_indices);
    CHECK(whole.agreeing == 4U);

    // One bit is both of its coded indices.
    CHECK(count(0U, 1U).counted == 2U);
    CHECK(count(0U, 1U).agreeing == 1U); // index 0 agrees, index 1 does not
    CHECK(count(1U, 2U).agreeing == 2U); // indices 2 and 3
    CHECK(count(2U, 3U).agreeing == 0U); // indices 4 and 5
    CHECK(count(3U, 4U).agreeing == 1U); // indices 6 and 7

    // Two bits from the middle: indices 2 to 5.
    const auto middle = count(1U, 3U);
    CHECK(middle.counted == 4U);
    CHECK(middle.agreeing == 2U);

    // An empty range and an inverted one count nothing, as does one that starts past the data.
    CHECK(count(2U, 2U).counted == 0U);
    CHECK(count(3U, 1U).counted == 0U);
    CHECK(count(coded_indices, 2U * coded_indices).counted == 0U);
}

TEST_CASE("The range is clipped to what both spans hold", "[turbo_equalizer][agreement]")
{
    // A last bit past the data reads to its end, the same as asking for the end.
    const auto past = count_decoder_agreement(positive_channel, mixed_extrinsic, 1U, 100U);
    const auto to_end = count_decoder_agreement(positive_channel, mixed_extrinsic, 1U, bit_pairs);
    CHECK(past.counted == to_end.counted);
    CHECK(past.agreeing == to_end.agreeing);
    CHECK(past.counted == 6U);

    // The shorter span sets the end, element by element, not by whole bit pairs: five figures in
    // one span (bit 2 only half there) and eight in the other count five coded bits, whichever is short.
    const auto short_extrinsic = std::span<const float>{mixed_extrinsic}.first(5U);
    const auto extrinsic_short = count_decoder_agreement(positive_channel, short_extrinsic, 0U, 100U);
    CHECK(extrinsic_short.counted == 5U);
    CHECK(extrinsic_short.agreeing == 3U); // indices 0, 2 and 3
    const auto short_channel = std::span<const float>{positive_channel}.first(5U);
    const auto channel_short = count_decoder_agreement(short_channel, mixed_extrinsic, 0U, 100U);
    CHECK(channel_short.counted == 5U);
    CHECK(channel_short.agreeing == 3U);

    // Empty spans count nothing.
    CHECK(count_decoder_agreement({}, {}, 0U, 100U).counted == 0U);
}

TEST_CASE("Pooled counts equal the count over the union of their ranges", "[turbo_equalizer][agreement]")
{
    const auto first = count_decoder_agreement(positive_channel, mixed_extrinsic, 0U, 1U);
    const auto second = count_decoder_agreement(positive_channel, mixed_extrinsic, 1U, 4U);
    const auto whole = count_decoder_agreement(positive_channel, mixed_extrinsic, 0U, bit_pairs);
    AgreementCount pooled{};
    pooled.add(first);
    pooled.add(second);
    CHECK(pooled.counted == whole.counted);
    CHECK(pooled.agreeing == whole.agreeing);
    CHECK(pooled.ratio() == whole.ratio());

    // Pooling weighs each range by what it counted: it is not the mean of the two ratios.
    const AgreementCount quarter{1U, 4U};
    const AgreementCount full{2U, 2U};
    AgreementCount mixed = quarter;
    mixed.add(full);
    CHECK(mixed.agreeing == 3U);
    CHECK(mixed.counted == 6U);
    CHECK(mixed.ratio() == one_half);

    // An empty count adds nothing.
    mixed.add(AgreementCount{});
    CHECK(mixed.agreeing == 3U);
    CHECK(mixed.counted == 6U);
}

TEST_CASE("The ratio is the agreeing share of what was counted, and zero when nothing was", "[turbo_equalizer][agreement]")
{
    CHECK(AgreementCount{}.ratio() == 0.0F);
    CHECK(AgreementCount{0U, 5U}.ratio() == 0.0F);
    CHECK(AgreementCount{1U, 2U}.ratio() == one_half);
    CHECK(AgreementCount{3U, 4U}.ratio() == three_quarters);
    CHECK(AgreementCount{5U, 5U}.ratio() == 1.0F);
}

TEST_CASE("The whole-burst turbo decode reports the agreement its observer saw last, as counts", "[turbo_equalizer][agreement]")
{
    const auto signal = make_clocked_capture(burst_mode, burst_octets, burst_seed, no_clock_error_ppm, burst_lead_samples, burst_tail_samples, noisy_channel());
    AgreementTrace trace;
    SerialBurstDecodeOptions options{};
    options.turbo_payload = true;
    options.turbo.engine.observer = &trace;
    const auto decoded = decode_serial_burst(signal.capture, options);
    REQUIRE(decoded.has_value());
    const auto& result = decoded.value();
    REQUIRE(result.turbo_decoded);
    REQUIRE(trace.reports > 0U);

    CHECK(result.agreement.counted > 0U);
    CHECK(result.agreement.agreeing <= result.agreement.counted);
    // The same figure the engine's last report carried, bit for bit.
    CHECK(result.agreement.ratio() == trace.last_agreement);
    // A decode of a real burst agrees with its channel past chance.
    CHECK(result.agreement.ratio() > chance_agreement);
    CHECK(result.agreement.ratio() <= 1.0F);
}

TEST_CASE("Without the turbo payload the whole-burst agreement is empty", "[turbo_equalizer][agreement]")
{
    const auto signal = make_clocked_capture(burst_mode, burst_octets, burst_seed, no_clock_error_ppm, burst_lead_samples, burst_tail_samples, noisy_channel());
    const auto decoded = decode_serial_burst(signal.capture, SerialBurstDecodeOptions{});
    REQUIRE(decoded.has_value());
    CHECK_FALSE(decoded.value().turbo_decoded);
    CHECK(decoded.value().agreement.counted == 0U);
    CHECK(decoded.value().agreement.agreeing == 0U);
    CHECK(decoded.value().agreement.ratio() == 0.0F);
}

// ----------------------------------------------------------------------------------
// The portable suite's turbo equalizer group, cases (c), (c1) and (c2), moved here.
// ----------------------------------------------------------------------------------

namespace
{

constexpr BodyMode mode_600s{DataRate::bps600, BodyInterleave::short_block};
// The 600S block frames 1440 transmitted symbols (720 data symbols at one bit each
// behind 20-symbol probes) and carries 360 information bits in 720 coded bits. The
// fixture holds up to two blocks behind the 1440-symbol preamble.
constexpr std::size_t preamble_symbols = 1440U;
constexpr std::size_t block_symbols = 1440U;
constexpr std::size_t block_coded_bits = 720U;
constexpr std::size_t block_information_bits = 360U;
constexpr std::size_t fixture_blocks_max = 2U;
constexpr std::size_t total_symbols_max = preamble_symbols + fixture_blocks_max * block_symbols;
constexpr std::size_t half_symbols_per_symbol = 2U;
constexpr std::size_t anchors_max = 73U;  // the anchors two blocks hold: the seed and 36 frames a block
constexpr std::size_t alpha_states = 64U; // the K=7 trellis
constexpr std::size_t preamble_tail_symbols = 64U;
constexpr std::uint64_t payload_seed = 0x5A4D00ULL;

// The static two-path T/2 channel: the cursor samples carry the symbol plus a 4-symbol
// echo, the even samples the half-symbol mean.
constexpr float direct_gain = 0.8F;
constexpr IQSample echo_gain{0.30F, -0.25F};
constexpr std::size_t echo_delay_symbols = 4U;
constexpr float half_symbol_mean_weight = 0.5F;

// Preamble acquisition of the stream: the symbol rate, the correlation floor, the
// frequency window in hertz and the latest start symbol.
constexpr BodyAcquisitionConfig acquisition_config{2400.0F, 0.35F, 40.0F, 1U};

// The adaptive receiver that trains on the preamble, seeding the engine.
constexpr std::size_t receiver_feedforward_taps = 24U;
constexpr std::size_t receiver_feedback_taps = 8U;
constexpr float receiver_step_size = 0.10F;
constexpr float receiver_carrier_proportional_gain = 0.02F;
constexpr float receiver_carrier_integral_gain = 0.0002F;
constexpr std::size_t receiver_cursor = 12U;

// The seed-frequency arbitration case pushes one source 35 Hz away, in radians a symbol; the
// pick has to win by this score margin.
constexpr float seed_error_hz = 35.0F;
constexpr float seed_symbol_rate_hz = 2400.0F;
constexpr float seed_error_radians_per_symbol = 2.0F * std::numbers::pi_v<float> * seed_error_hz / seed_symbol_rate_hz;
constexpr float arbitration_score_margin = 0.2F;

// A random payload encoded as one continuous FEC stream across the blocks, as the
// transmitter emits it, sent through the channel above with no noise; and the turbo
// engine's workspace for up to two 600S blocks.
struct TurboFixture
{
    BodyBlockPlan plan{};
    std::size_t blocks{1U};
    std::vector<std::uint8_t> information = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<std::uint8_t> coded = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<std::uint8_t> matrix = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<std::uint8_t> block_interleaved = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<std::uint8_t> interleaved = std::vector<std::uint8_t>(fixture_blocks_max * block_coded_bits);
    std::vector<std::uint8_t> body_tribits = std::vector<std::uint8_t>(fixture_blocks_max * block_symbols);
    std::vector<std::uint8_t> preamble_tribits = std::vector<std::uint8_t>(preamble_symbols);
    std::vector<IQSample> clean = std::vector<IQSample>(total_symbols_max);
    std::vector<IQSample> half_symbols = std::vector<IQSample>(half_symbols_per_symbol * total_symbols_max);
    std::vector<IQSample> symbol_spaced = std::vector<IQSample>(total_symbols_max);
    BodyAcquisition acquisition{};
    bool acquired{};

    // The engine's workspace, sized for fixture_blocks_max blocks (the 300S block needs less).
    std::vector<float> apriori_bits = std::vector<float>(fixture_blocks_max * block_coded_bits);
    std::vector<float> demapper_extrinsic = std::vector<float>(fixture_blocks_max * block_coded_bits);
    std::vector<float> coded_extrinsic = std::vector<float>(fixture_blocks_max * block_coded_bits);
    std::vector<float> coded_apriori = std::vector<float>(block_coded_bits);
    std::vector<float> interleaver_scratch = std::vector<float>(block_coded_bits);
    std::vector<float> decoder_channel = std::vector<float>(fixture_blocks_max * block_coded_bits);
    std::vector<float> decoder_extrinsic = std::vector<float>(fixture_blocks_max * block_coded_bits);
    std::vector<float> alpha_scratch = std::vector<float>((block_information_bits * fixture_blocks_max + 1U) * alpha_states);
    std::vector<std::uint8_t> previous_decoded = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<std::uint8_t> scramble = std::vector<std::uint8_t>(block_symbols);
    std::vector<IQSample> symbol_mean = std::vector<IQSample>(fixture_blocks_max * block_symbols);
    std::vector<float> symbol_variance = std::vector<float>(fixture_blocks_max * block_symbols);
    std::vector<IQSample> anchor_channel = std::vector<IQSample>(anchors_max * ::modem::common::cir_maximum_taps);
    std::vector<TurboAnchor> anchors = std::vector<TurboAnchor>(anchors_max);
    std::vector<std::uint8_t> decoded = std::vector<std::uint8_t>(block_coded_bits);
    std::vector<IQSample> equalized = std::vector<IQSample>(fixture_blocks_max * block_symbols);
    std::vector<TurboEqualizer> engine = std::vector<TurboEqualizer>(1U); // ~30 KiB of solver scratch: off the stack

    [[nodiscard]] TurboEqualizerWorkspace workspace() noexcept
    {
        return {apriori_bits,  demapper_extrinsic, coded_extrinsic, coded_apriori, interleaver_scratch, decoder_channel, decoder_extrinsic,
                alpha_scratch, previous_decoded,   scramble,        symbol_mean,   symbol_variance,     anchor_channel,  anchors};
    }

    // The channel, noiseless, under a random payload of `block_count` blocks of `build_plan`.
    void build_samples(const BodyBlockPlan& build_plan, std::size_t block_count, std::uint64_t seed)
    {
        plan = build_plan;
        blocks = block_count;
        const auto information_bits = build_plan.information_bits;
        DeterministicRng payload{payload_seed + seed};

        for (std::size_t index = 0U; index < blocks * information_bits; ++index)
        {
            information[index] = low_bits<1>(payload.next_u64());
        }

        BodyEncodeState state{};

        for (std::size_t block = 0U; block < blocks; ++block)
        {
            CHECK(::modem::m110a::encode_body_block(std::span<const std::uint8_t>{information}.subspan(block * information_bits, information_bits), build_plan,
                                                    BodyEncodeScratch{coded, matrix, block_interleaved}, std::span<std::uint8_t>{body_tribits}.subspan(block * block_symbols, block_symbols), state)
                      .is_ok());

            for (std::size_t index = 0U; index < block_interleaved.size(); ++index)
            {
                interleaved[block * block_interleaved.size() + index] = block_interleaved[index];
            }
        }

        CHECK(::modem::m110a::generate_body_preamble(build_plan.mode, preamble_tribits).is_ok());
        const auto total = preamble_symbols + blocks * block_symbols;
        CHECK(::modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<IQSample>{clean}.first(preamble_symbols)).is_ok());
        CHECK(
            ::modem::m110a::body_tribits_to_iq(std::span<const std::uint8_t>{body_tribits}.first(blocks * block_symbols), std::span<IQSample>{clean}.subspan(preamble_symbols, blocks * block_symbols))
                .is_ok());
        std::ranges::fill(half_symbols, IQSample{});
        std::ranges::fill(symbol_spaced, IQSample{});

        for (std::size_t symbol = 0U; symbol < total; ++symbol)
        {
            const auto echo = symbol < echo_delay_symbols ? IQSample{} : clean[symbol - echo_delay_symbols];
            const auto previous = symbol == 0U ? IQSample{} : clean[symbol - 1U];
            const auto previous_echo = symbol < echo_delay_symbols + 1U ? IQSample{} : clean[symbol - echo_delay_symbols - 1U];
            const auto cursor = direct_gain * clean[symbol] + echo_gain * echo;
            const auto before = direct_gain * previous + echo_gain * previous_echo;
            half_symbols[symbol * half_symbols_per_symbol + 1U] = cursor;
            half_symbols[symbol * half_symbols_per_symbol] = half_symbol_mean_weight * (cursor + before);
        }

        for (std::size_t symbol = 0U; symbol < total; ++symbol)
        {
            symbol_spaced[symbol] = half_symbols[symbol * half_symbols_per_symbol + 1U];
        }
    }

    // The stream, with the preamble acquired from it.
    void build_stream(const BodyBlockPlan& build_plan, std::size_t block_count, std::uint64_t seed)
    {
        build_samples(build_plan, block_count, seed);
        const auto found = acquire_body_preamble(std::span<const IQSample>{symbol_spaced}.first(preamble_symbols + block_count * block_symbols), acquisition_config);
        CHECK(found.has_value());
        acquired = found.has_value();
        acquisition = acquired ? found.value() : BodyAcquisition{};
    }

    [[nodiscard]] std::size_t count_bit_errors(std::span<const std::uint8_t> bits) const noexcept
    {
        std::size_t errors{};

        for (std::size_t index = 0U; index < blocks * plan.information_bits; ++index)
        {
            errors += bits[index] == information[index] ? 0U : 1U;
        }

        return errors;
    }

    [[nodiscard]] std::span<const std::uint8_t> preamble_tail() const noexcept { return std::span<const std::uint8_t>{preamble_tribits}.last(preamble_tail_symbols); }

    // Trains an adaptive receiver on the preamble, with the lmmse_siso engine selected, to seed the turbo engine.
    [[nodiscard]] bool train_siso(BodyAdaptiveReceiver& receiver)
    {
        if (!acquired)
        {
            return false;
        }

        CHECK(receiver.select_data_equalizer(BodyDataEqualizer::lmmse_siso).is_ok());
        CHECK(receiver.data_equalizer() == BodyDataEqualizer::lmmse_siso);
        CHECK(receiver
                  .configure_fractionally_spaced(receiver_feedforward_taps, receiver_feedback_taps, receiver_step_size, receiver_carrier_proportional_gain, receiver_carrier_integral_gain,
                                                 receiver_cursor)
                  .is_ok());
        CHECK(receiver.train_preamble_fractional(std::span<const IQSample>{half_symbols}.first(half_symbols_per_symbol * preamble_symbols), preamble_tribits, acquisition).is_ok());
        const auto seed = receiver.cir_channel_seed();
        CHECK(seed.seeded);
        return seed.seeded;
    }

    // configure() is also the memo reset: a re-configured engine is fresh.
    [[nodiscard]] bool configure_engine(const BodyAdaptiveReceiver::CirChannelSeed& seed, const BodyAdaptiveReceiver& receiver)
    {
        const auto status = engine.front().configure(seed, receiver.equalizer().feedforward_taps(), receiver.equalizer().cursor(), plan, blocks, workspace());
        CHECK(status.is_ok());
        return status.is_ok();
    }

    [[nodiscard]] bool configure_engine(const BodyAdaptiveReceiver& receiver) { return configure_engine(receiver.cir_channel_seed(), receiver); }

    [[nodiscard]] bool run_turbo(std::size_t block_count, const TurboEqualizerOptions& options, TurboEqualizerResult& result)
    {
        const auto status = engine.front().run(half_symbols, preamble_symbols, preamble_tail(), block_count, options, decoded, equalized, result);
        CHECK(status.is_ok());
        return status.is_ok();
    }
};

BodyBlockPlan plan_600s()
{
    const auto plan = ::modem::m110a::body_block_plan(mode_600s);
    REQUIRE(plan.has_value());
    return plan.value();
}

} // namespace

// (c) noiseless: iteration 1 decodes exactly, extrinsics all correct, and a second
// iteration has nothing left to change (early exit). The decoder's agreement is in the
// engine too, as the figure its observer reported last.
TEST_CASE("Noiseless: iteration 1 decodes the block exactly, every extrinsic has the right sign, and the next iteration exits early", "[turbo_equalizer]")
{
    const auto plan = plan_600s();
    CHECK(plan.transmitted_symbols == block_symbols);
    CHECK(plan.coded_bits == block_coded_bits);
    CHECK(plan.information_bits == block_information_bits);
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    REQUIRE(fixture.configure_engine(receiver));
    AgreementTrace trace;
    TurboEqualizerResult result{};
    TurboEqualizerOptions options{};
    options.iterations = 1U;
    options.observer = &trace;

    REQUIRE(fixture.run_turbo(1U, options, result));
    CHECK(result.iterations_run == 1U);
    CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
    std::size_t wrong_sign{};

    for (std::size_t index = 0U; index < block_coded_bits; ++index)
    {
        wrong_sign += (fixture.demapper_extrinsic[index] > 0.0F) == (fixture.interleaved[index] == 0U) ? 0U : 1U;
    }

    CHECK(wrong_sign == 0U);
    std::size_t symbol_errors{};

    for (std::size_t index = 0U; index < block_symbols; ++index)
    {
        symbol_errors += ::modem::m110a::psk8_hard_demapper(fixture.equalized[index]) == fixture.body_tribits[index] ? 0U : 1U;
    }

    CHECK(symbol_errors == 0U);
    // The CSI-scaled outputs decode through the shipped block decoder too (compatibility path).
    std::vector<float> interleaved_soft(block_coded_bits);
    std::vector<float> soft_matrix(block_coded_bits);
    std::vector<float> coded_soft(block_coded_bits);
    std::vector<float> rate_half_soft(block_coded_bits);
    std::vector<std::uint8_t> survivors(block_information_bits * alpha_states);
    std::array<std::uint8_t, block_information_bits> block_bits{};
    CHECK(::modem::m110a::decode_body_block(std::span<const IQSample>{fixture.equalized}.first(block_symbols), plan,
                                            BodyDecodeScratch{interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, block_bits)
              .is_ok());
    CHECK(fixture.count_bit_errors(block_bits) == 0U);

    // The agreement as counts: a decode of this block agrees past chance, and the engine's
    // counts give the figure its observer reported.
    const auto agreement = fixture.engine.front().decoder_agreement_count();
    CHECK(agreement.counted > 0U);
    CHECK(agreement.ratio() > chance_agreement);
    CHECK(agreement.ratio() <= 1.0F);
    REQUIRE(trace.reports > 0U);
    CHECK(agreement.ratio() == trace.last_agreement);

    options.iterations = 4U;
    trace = AgreementTrace{};
    REQUIRE(fixture.run_turbo(1U, options, result));
    CHECK(result.early_exit);
    CHECK(result.iterations_run == 2U);
    CHECK(result.changed_bits == 0U);
    CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
    const auto early = fixture.engine.front().decoder_agreement_count();
    CHECK(early.ratio() > chance_agreement);
    CHECK(early.ratio() <= 1.0F);
    REQUIRE(trace.reports > 0U);
    CHECK(early.ratio() == trace.last_agreement);
}

// (c1) probe-row rule: on this 2 ms geometry the 16-symbol probe leaves
// seven clean rows per polyphase, so the automatic rule selects the clean rows and the
// no-prior pass is bit-exact against an explicit `clean`; an explicit `weighted` solves a
// different anchor (every probe row, soft-weighted) and must still decode the noiseless
// block exactly.
TEST_CASE("Noiseless: the automatic probe-row rule picks the clean rows, and the weighted rows still decode exactly", "[turbo_equalizer]")
{
    const auto plan = plan_600s();
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    TurboEqualizerResult result{};
    TurboEqualizerOptions options{};
    std::vector<IQSample> equalized_automatic(fixture.equalized.size());
    options.iterations = 1U;
    options.probe_rows = TurboProbeRows::automatic;

    REQUIRE(fixture.configure_engine(receiver));
    REQUIRE(fixture.run_turbo(1U, options, result));
    equalized_automatic = fixture.equalized;
    options.probe_rows = TurboProbeRows::clean;

    REQUIRE(fixture.configure_engine(receiver));
    REQUIRE(fixture.run_turbo(1U, options, result));
    bool identical = true;

    for (std::size_t index = 0U; index < block_symbols; ++index)
    {
        identical = identical && fixture.equalized[index] == equalized_automatic[index];
    }

    CHECK(identical);
    CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
    options.probe_rows = TurboProbeRows::weighted;

    REQUIRE(fixture.configure_engine(receiver));
    REQUIRE(fixture.run_turbo(1U, options, result));
    CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
}

// (c2) seed-frequency arbitration: the tracker's seed-epoch frequency and
// the preamble-wide training frequency can each be tens of Hz off on a real burst (a joint
// fade at the preamble tail runs the tracker away; a fading-biased race winner misleads
// the training estimate), and the engine's 40-symbol anchor spacing aliases a rotation
// nudge that far off onto the wrong frequency. With either source pushed 35 Hz away the
// arbitration must pick the other one, decode the noiseless stream exactly, and report
// the pick and a clear score margin; the single-source options reproduce the collapse.
TEST_CASE("Noiseless: with either seed frequency 35 Hz off the arbitration picks the other, and a single source collapses", "[turbo_equalizer]")
{
    const auto plan = plan_600s();
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    const auto seed_true = receiver.cir_channel_seed();

    for (const bool tracker_wrong : {true, false})
    {
        auto seed = seed_true;

        if (tracker_wrong)
        {
            seed.carrier_frequency = seed_true.acquisition_frequency + seed_error_radians_per_symbol;
        }
        else
        {
            seed.acquisition_frequency = seed_true.carrier_frequency - seed_error_radians_per_symbol;
        }

        TurboEqualizerResult result{};
        TurboEqualizerOptions options{};
        options.iterations = 4U;
        REQUIRE(fixture.configure_engine(seed, receiver));
        REQUIRE(fixture.run_turbo(1U, options, result));
        CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
        CHECK(result.seed_frequency_used == (tracker_wrong ? TurboSeedFrequency::acquisition : TurboSeedFrequency::tracker));
        CHECK(result.seed_arbitration_score > result.seed_arbitration_other + arbitration_score_margin);
        CHECK(fixture.anchors[0].frequency == (tracker_wrong ? seed.acquisition_frequency : seed.carrier_frequency));

        options.seed_frequency = tracker_wrong ? TurboSeedFrequency::tracker : TurboSeedFrequency::acquisition;
        REQUIRE(fixture.configure_engine(seed, receiver));
        REQUIRE(fixture.run_turbo(1U, options, result));
        CHECK(fixture.count_bit_errors(fixture.decoded) > 0U);
        CHECK(result.seed_frequency_used == options.seed_frequency);
    }
}

// -----------------------------------------------------------------------------
// The erasure mask (TurboEqualizerOptions::erasure_mask), the measurement seam of the fade
// erasure bound (terminal fade case): a masked data symbol's demapper extrinsic is
// zero on every iteration and nothing else moves. On the noiseless fixture: an all-zero
// mask is the shipped decode byte for byte; a contiguous erasure of a tenth of the block
// leaves every masked extrinsic at exactly zero and every unmasked one with the right sign,
// and the block still decodes exactly; the whole block erased gives the decoder nothing.
// -----------------------------------------------------------------------------
namespace
{

constexpr std::size_t erased_tenth_symbols = block_symbols / 10U;

// The channel-order coded bit a data symbol of the 600S block carries (one bit a symbol),
// or nothing for a probe symbol.
std::optional<std::size_t> data_bit_of(const BodyBlockPlan& plan, std::size_t block_symbol)
{
    const auto frame = block_symbol / plan.frame_symbols();
    const auto within = block_symbol % plan.frame_symbols();

    if (within >= plan.unknown_symbols_per_probe)
    {
        return std::nullopt;
    }

    return (frame * plan.unknown_symbols_per_probe + within) * plan.information_bits_per_channel_symbol;
}

} // namespace

TEST_CASE("Noiseless: an all-zero erasure mask is the shipped decode byte for byte", "[turbo_equalizer][erasure]")
{
    const auto plan = plan_600s();
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    REQUIRE(fixture.configure_engine(receiver));
    TurboEqualizerResult result{};
    TurboEqualizerOptions options{};
    options.iterations = 4U;
    REQUIRE(fixture.run_turbo(1U, options, result));
    const auto decoded = fixture.decoded;
    const auto equalized = fixture.equalized;
    const auto extrinsic = fixture.demapper_extrinsic;
    const auto iterations = result.iterations_run;

    const std::vector<std::uint8_t> zeros(block_symbols, 0U);
    options.erasure_mask = zeros;
    REQUIRE(fixture.configure_engine(receiver));
    REQUIRE(fixture.run_turbo(1U, options, result));
    CHECK(result.iterations_run == iterations);
    CHECK(fixture.decoded == decoded);
    CHECK(fixture.equalized == equalized);
    CHECK(fixture.demapper_extrinsic == extrinsic);
}

TEST_CASE("Noiseless: a tenth of the block erased decodes exactly, the masked extrinsic at zero and the rest with the right sign", "[turbo_equalizer][erasure]")
{
    const auto plan = plan_600s();
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    REQUIRE(fixture.configure_engine(receiver));
    std::vector<std::uint8_t> mask(block_symbols, 0U);
    std::ranges::fill(std::span<std::uint8_t>{mask}.first(erased_tenth_symbols), std::uint8_t{1U});
    TurboEqualizerResult result{};
    TurboEqualizerOptions options{};
    options.iterations = 4U;
    options.erasure_mask = mask;
    REQUIRE(fixture.run_turbo(1U, options, result));
    CHECK(fixture.count_bit_errors(fixture.decoded) == 0U);
    std::size_t masked_bits{};
    std::size_t masked_nonzero{};
    std::size_t open_bits{};
    std::size_t open_wrong_sign{};

    for (std::size_t symbol = 0U; symbol < block_symbols; ++symbol)
    {
        const auto bit = data_bit_of(plan, symbol);

        if (!bit)
        {
            continue;
        }

        if (mask[symbol] != 0U)
        {
            ++masked_bits;
            masked_nonzero += fixture.demapper_extrinsic[*bit] == 0.0F ? 0U : 1U;
        }
        else
        {
            ++open_bits;
            open_wrong_sign += (fixture.demapper_extrinsic[*bit] > 0.0F) == (fixture.interleaved[*bit] == 0U) ? 0U : 1U;
        }
    }

    CHECK(masked_bits > 0U);
    CHECK(masked_nonzero == 0U);
    CHECK(open_bits + masked_bits == block_coded_bits);
    CHECK(open_wrong_sign == 0U);
}

TEST_CASE("Noiseless: the whole block erased gives the decoder nothing", "[turbo_equalizer][erasure]")
{
    const auto plan = plan_600s();
    TurboFixture fixture;
    fixture.build_stream(plan, 1U, 0U);
    BodyAdaptiveReceiver receiver;
    REQUIRE(fixture.train_siso(receiver));
    REQUIRE(fixture.configure_engine(receiver));
    const std::vector<std::uint8_t> everything(block_symbols, 1U);
    TurboEqualizerResult result{};
    TurboEqualizerOptions options{};
    options.iterations = 2U;
    options.erasure_mask = everything;
    REQUIRE(fixture.run_turbo(1U, options, result));
    std::size_t nonzero{};

    for (std::size_t index = 0U; index < block_coded_bits; ++index)
    {
        nonzero += fixture.demapper_extrinsic[index] == 0.0F ? 0U : 1U;
    }

    CHECK(nonzero == 0U);
    CHECK(fixture.count_bit_errors(fixture.decoded) > 0U);
    CHECK(fixture.engine.front().decoder_agreement_count().counted == 0U);
}

#endif
