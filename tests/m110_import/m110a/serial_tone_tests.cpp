// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/common/bits.hpp"
#include "modem/common/convert.hpp"
#include "modem/common/dsp/dsp.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/common/fec/convolutional_k7.hpp"
#include "modem/common/fec/siso_decoder.hpp"
#include "modem/common/types.hpp"
#include "modem/common/waveform/waveform.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/demapper.hpp"
#include "modem/m110a/equalizer.hpp"
#include "modem/m110a/interleaver.hpp"
#include "modem/m110a/receiver.hpp"
#include "modem/m110a/scrambler.hpp"
#include "modem/m110a/synchronization.hpp"
#include "modem/m110a/turbo_burst_decoder.hpp"
#include "modem/m110a/turbo_equalizer.hpp"
#include "tests/m110_import/support/impairments.hpp"
#include "tests/m110_import/test_suite.hpp"
#include "tests/m110_import/test_support.hpp"

#include "tests/m110_import/test_groups.hpp"
#include "tests/m110_import/test_helpers.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <span>
#include <tuple>

// MIL-STD-188-110A - the 75-2400 bps serial tone (plus the uncoded 4800 row).
// Body waveform tables and symbol regressions, the body interleaver and
// scramblers, acquisition and timing, the streaming receiver lifecycle, and the
// whole-burst turbo engine.

using ::modem::common::as_real;
using ::modem::common::floor_to;
using ::modem::common::low_bits;
using ::modem::common::narrow;
using ::modem::common::shift_in_bit;
using ::modem::common::widen;
using ::modem::m110a::tribit_add;
using ::modem_test::close;
namespace
{

std::uint8_t reference_body_75_tribit(std::uint8_t dibit, bool exceptional_set, std::size_t spread_index) noexcept
{
    constexpr std::array<std::array<std::uint8_t, 8>, 4> normal_patterns{{
        {{0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}},
        {{0U, 4U, 0U, 4U, 0U, 4U, 0U, 4U}},
        {{0U, 4U, 4U, 0U, 0U, 4U, 4U, 0U}},
        {{0U, 0U, 4U, 4U, 0U, 0U, 4U, 4U}},
    }};
    constexpr std::array<std::array<std::uint8_t, 8>, 4> exceptional_patterns{{
        {{0U, 0U, 0U, 0U, 4U, 4U, 4U, 4U}},
        {{0U, 4U, 0U, 4U, 4U, 0U, 4U, 0U}},
        {{0U, 4U, 4U, 0U, 4U, 0U, 0U, 4U}},
        {{0U, 0U, 4U, 4U, 4U, 4U, 0U, 0U}},
    }};
    const auto& patterns = exceptional_set ? exceptional_patterns : normal_patterns;
    return patterns[dibit & 3U][spread_index % 8U];
}

std::uint8_t reference_channel_symbol_tribit(std::uint8_t channel_symbol, std::size_t spread_index) noexcept
{
    constexpr std::array<std::array<std::uint8_t, 8>, 8> table_xvii{{
        {{0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}},
        {{0U, 4U, 0U, 4U, 0U, 4U, 0U, 4U}},
        {{0U, 0U, 4U, 4U, 0U, 0U, 4U, 4U}},
        {{0U, 4U, 4U, 0U, 0U, 4U, 4U, 0U}},
        {{0U, 0U, 0U, 0U, 4U, 4U, 4U, 4U}},
        {{0U, 4U, 0U, 4U, 4U, 0U, 4U, 0U}},
        {{0U, 0U, 4U, 4U, 4U, 4U, 0U, 0U}},
        {{0U, 4U, 4U, 0U, 4U, 0U, 0U, 4U}},
    }};
    return table_xvii[channel_symbol & 7U][spread_index % 8U];
}

std::uint8_t reference_mapped_tribit(std::uint8_t value, std::uint8_t width) noexcept
{
    constexpr std::array<std::uint8_t, 2> table_xi{0U, 1U};
    constexpr std::array<std::uint8_t, 4> table_xiii{0U, 1U, 3U, 2U};
    constexpr std::array<std::uint8_t, 8> table_xii{0U, 1U, 3U, 2U, 7U, 6U, 4U, 5U};

    if (width == 1U)
    {
        return table_xi[value & 1U];
    }

    if (width == 2U)
    {
        return low_bits<3>(table_xiii[value & 3U] << 1U);
    }

    return table_xii[value & 7U];
}

std::uint8_t reference_bit_group(std::span<const std::uint8_t> bits, std::size_t offset, std::uint8_t width) noexcept
{
    std::uint8_t value{};

    for (std::uint8_t bit = 0U; bit < width; ++bit)
    {
        value = shift_in_bit(value, (bits[offset + bit] & 1U) != 0U);
    }

    return value;
}

// M110-WFM-009
void test_body_scramblers_and_mgd() noexcept
{
    constexpr std::array<std::uint8_t, 32> sync_expected{7U, 4U, 3U, 0U, 5U, 1U, 5U, 0U, 2U, 2U, 1U, 1U, 5U, 7U, 4U, 3U, 5U, 0U, 2U, 6U, 2U, 1U, 6U, 2U, 0U, 0U, 5U, 0U, 5U, 2U, 6U, 6U};
    modem::m110a::SyncRandomizer sync;

    for (const auto expected : sync_expected)
    {
        CHECK(sync.next_tribit() == expected);
    }

    CHECK(sync.next_tribit() == 7U);
    constexpr std::array<std::uint8_t, 20> body_expected{0U, 2U, 4U, 3U, 3U, 6U, 4U, 5U, 7U, 6U, 7U, 0U, 5U, 5U, 4U, 3U, 5U, 4U, 3U, 7U};
    modem::m110a::BodyDataRandomizer body;

    for (const auto expected : body_expected)
    {
        CHECK(body.next_tribit() == expected);
    }

    body.reset();
    const auto first = body.next_tribit();

    for (std::size_t index = 1U; index < 160U; ++index)
    {
        body.advance();
    }

    CHECK(body.next_tribit() == first);
    constexpr std::array<std::uint8_t, 8> mgd3{0U, 1U, 3U, 2U, 7U, 6U, 4U, 5U};

    for (std::uint8_t index = 0U; index < mgd3.size(); ++index)
    {
        CHECK(modem::m110a::modified_gray_decode(index, 3U) == mgd3[index]);
    }
}

// MIL-STD-188-110B Tables XIII, XIVa, XIVb, and XV. These vectors are
// transcribed independently of the production lookup tables so that a shared
// TX/RX mapping defect cannot pass as a self-consistent loopback.
void test_phase3_body_normative_tables() noexcept
{
    constexpr std::array<std::uint8_t, 4> table_xiii{0U, 1U, 3U, 2U};

    for (std::uint8_t dibit = 0U; dibit < table_xiii.size(); ++dibit)
    {
        CHECK(modem::m110a::modified_gray_decode(dibit, 2U) == table_xiii[dibit]);
    }

    struct ExpectedDesignators
    {
        modem::common::DataRate rate;
        modem::m110a::BodyDesignators short_code;
        modem::m110a::BodyDesignators long_code;
    };

    constexpr std::array<ExpectedDesignators, 7> table_xv{{
        {modem::common::DataRate::bps75, {7U, 5U}, {5U, 5U}},
        {modem::common::DataRate::bps150, {7U, 4U}, {5U, 4U}},
        {modem::common::DataRate::bps300, {6U, 7U}, {4U, 7U}},
        {modem::common::DataRate::bps600, {6U, 6U}, {4U, 6U}},
        {modem::common::DataRate::bps1200, {6U, 5U}, {4U, 5U}},
        {modem::common::DataRate::bps2400, {6U, 4U}, {4U, 4U}},
        {modem::common::DataRate::bps4800, {7U, 6U}, {7U, 6U}},
    }};

    for (const auto& expected : table_xv)
    {
        const auto short_code =
            modem::m110a::body_designators({expected.rate, expected.rate == modem::common::DataRate::bps4800 ? modem::common::BodyInterleave::zero : modem::common::BodyInterleave::short_block});
        CHECK(short_code);

        if (short_code)
        {
            CHECK(short_code.value().d1 == expected.short_code.d1);
            CHECK(short_code.value().d2 == expected.short_code.d2);
        }

        if (expected.rate != modem::common::DataRate::bps4800)
        {
            const auto long_code = modem::m110a::body_designators({expected.rate, modem::common::BodyInterleave::long_block});
            CHECK(long_code);

            if (long_code)
            {
                CHECK(long_code.value().d1 == expected.long_code.d1);
                CHECK(long_code.value().d2 == expected.long_code.d2);
            }
        }
    }

    constexpr std::array<std::array<std::uint8_t, 8>, 4> table_xiva{{
        {{0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}},
        {{0U, 4U, 0U, 4U, 0U, 4U, 0U, 4U}},
        {{0U, 0U, 4U, 4U, 0U, 0U, 4U, 4U}},
        {{0U, 4U, 4U, 0U, 0U, 4U, 4U, 0U}},
    }};
    constexpr std::array<std::array<std::uint8_t, 8>, 4> table_xivb{{
        {{0U, 0U, 0U, 0U, 4U, 4U, 4U, 4U}},
        {{0U, 4U, 0U, 4U, 4U, 0U, 4U, 0U}},
        {{0U, 0U, 4U, 4U, 4U, 4U, 0U, 0U}},
        {{0U, 4U, 4U, 0U, 4U, 0U, 0U, 4U}},
    }};

    for (std::uint8_t information_dibit = 0U; information_dibit < table_xiva.size(); ++information_dibit)
    {
        const auto channel_symbol = table_xiii[information_dibit];

        for (std::size_t spread = 0U; spread < 32U; ++spread)
        {
            CHECK(modem::m110a::body_75_spread_tribit(information_dibit, false, spread) == table_xiva[channel_symbol][spread % 8U]);
            CHECK(modem::m110a::body_75_spread_tribit(information_dibit, true, spread) == table_xivb[channel_symbol][spread % 8U]);
        }
    }
}

void test_phase3_body_boundary_symbols() noexcept
{
    const auto plan_75_result = modem::m110a::body_block_plan({modem::common::DataRate::bps75, modem::common::BodyInterleave::short_block});
    CHECK(plan_75_result);

    if (!plan_75_result)
    {
        return;
    }

    const auto plan_75 = plan_75_result.value();
    std::array<std::uint8_t, 45> information_75{};
    std::array<std::uint8_t, 90> coded_75{};
    std::array<std::uint8_t, 90> matrix_75{};
    std::array<std::uint8_t, 90> interleaved_75{};
    std::array<std::uint8_t, 1440> transmitted_75{};
    const modem::m110a::BodyEncodeScratch scratch_75{coded_75, matrix_75, interleaved_75};
    CHECK(modem::m110a::encode_body_block(information_75, plan_75, scratch_75, transmitted_75).is_ok());
    const auto first_dibit = shift_in_bit(interleaved_75[0], interleaved_75[1] != 0U);
    const auto last_dibit = shift_in_bit(interleaved_75[88], interleaved_75[89] != 0U);
    modem::m110a::BodyDataRandomizer randomizer_75;

    for (std::size_t symbol = 0U; symbol < transmitted_75.size(); ++symbol)
    {
        const auto plain = low_bits<3>(transmitted_75[symbol] + 8U - randomizer_75.next_tribit());

        if (symbol < 32U)
        {
            CHECK(plain == reference_body_75_tribit(first_dibit, false, symbol));
        }

        if (symbol >= transmitted_75.size() - 32U)
        {
            CHECK(plain == reference_body_75_tribit(last_dibit, true, symbol - (transmitted_75.size() - 32U)));
        }
    }

    const auto plan_600_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_600_result);

    if (!plan_600_result)
    {
        return;
    }

    const auto plan_600 = plan_600_result.value();
    std::array<std::uint8_t, 360> information_600{};
    std::array<std::uint8_t, 720> coded_600{};
    std::array<std::uint8_t, 720> matrix_600{};
    std::array<std::uint8_t, 720> interleaved_600{};
    std::array<std::uint8_t, 1440> transmitted_600{};
    const modem::m110a::BodyEncodeScratch scratch_600{coded_600, matrix_600, interleaved_600};
    CHECK(modem::m110a::encode_body_block(information_600, plan_600, scratch_600, transmitted_600).is_ok());
    const auto frames = plan_600.data_channel_symbols / plan_600.unknown_symbols_per_probe;
    modem::m110a::BodyDataRandomizer randomizer_600;

    for (std::size_t frame = 0U; frame < frames; ++frame)
    {
        for (std::size_t symbol = 0U; symbol < plan_600.unknown_symbols_per_probe; ++symbol)
        {
            randomizer_600.advance();
        }

        const std::uint8_t known_value = frame + 2U == frames ? plan_600.designators.d1 : frame + 1U == frames ? plan_600.designators.d2 : std::uint8_t{0U};

        for (std::size_t symbol = 0U; symbol < plan_600.known_symbols_per_probe; ++symbol)
        {
            const auto transmitted_index = frame * (plan_600.unknown_symbols_per_probe + plan_600.known_symbols_per_probe) + plan_600.unknown_symbols_per_probe + symbol;
            const auto plain = low_bits<3>(transmitted_600[transmitted_index] + 8U - randomizer_600.next_tribit());
            const auto expected = symbol < 16U ? modem::m110a::body_channel_symbol_tribit(known_value, symbol) : 0U;
            CHECK(plain == expected);
        }
    }
}

void test_phase3_body_full_symbol_regressions() noexcept
{
    const auto plan_1200_result = modem::m110a::body_block_plan({modem::common::DataRate::bps1200, modem::common::BodyInterleave::short_block});
    CHECK(plan_1200_result);

    if (plan_1200_result)
    {
        const auto plan = plan_1200_result.value();
        std::array<std::uint8_t, 720> information{};

        for (std::size_t index = 0U; index < information.size(); ++index)
        {
            information[index] = low_bits<1>((index * 11U) + 3U);
        }

        std::array<std::uint8_t, 1440> coded{};
        std::array<std::uint8_t, 1440> matrix{};
        std::array<std::uint8_t, 1440> interleaved{};
        std::array<std::uint8_t, 1440> transmitted{};
        CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, transmitted).is_ok());
        modem::m110a::BodyDataRandomizer randomizer;
        std::size_t bit_index{};
        std::size_t transmitted_index{};
        const auto frames = plan.data_channel_symbols / plan.unknown_symbols_per_probe;

        for (std::size_t frame = 0U; frame < frames; ++frame)
        {
            for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
            {
                const auto value = reference_bit_group(interleaved, bit_index, 2U);
                const auto expected = tribit_add(reference_mapped_tribit(value, 2U), randomizer.next_tribit());
                CHECK(transmitted[transmitted_index++] == expected);
                bit_index += 2U;
            }

            const std::uint8_t known_value = frame + 2U == frames ? plan.designators.d1 : frame + 1U == frames ? plan.designators.d2 : std::uint8_t{0U};

            for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
            {
                const auto plain = symbol < 16U ? reference_channel_symbol_tribit(known_value, symbol) : 0U;
                const auto expected = tribit_add(plain, randomizer.next_tribit());
                CHECK(transmitted[transmitted_index++] == expected);
            }
        }

        CHECK(bit_index == plan.coded_bits);
        CHECK(transmitted_index == plan.transmitted_symbols);
    }

    const auto plan_2400_result = modem::m110a::body_block_plan({modem::common::DataRate::bps2400, modem::common::BodyInterleave::short_block});
    CHECK(plan_2400_result);

    if (plan_2400_result)
    {
        const auto plan = plan_2400_result.value();
        std::array<std::uint8_t, 1440> information{};

        for (std::size_t index = 0U; index < information.size(); ++index)
        {
            information[index] = low_bits<1>((index * 7U) + 1U);
        }

        std::array<std::uint8_t, 2880> coded{};
        std::array<std::uint8_t, 2880> matrix{};
        std::array<std::uint8_t, 2880> interleaved{};
        std::array<std::uint8_t, 1440> transmitted{};
        CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, transmitted).is_ok());
        modem::m110a::BodyDataRandomizer randomizer;
        std::size_t bit_index{};
        std::size_t transmitted_index{};
        const auto frames = plan.data_channel_symbols / plan.unknown_symbols_per_probe;

        for (std::size_t frame = 0U; frame < frames; ++frame)
        {
            for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
            {
                const auto value = reference_bit_group(interleaved, bit_index, 3U);
                const auto expected = tribit_add(reference_mapped_tribit(value, 3U), randomizer.next_tribit());
                CHECK(transmitted[transmitted_index++] == expected);
                bit_index += 3U;
            }

            const std::uint8_t known_value = frame + 2U == frames ? plan.designators.d1 : frame + 1U == frames ? plan.designators.d2 : std::uint8_t{0U};

            for (std::size_t symbol = 0U; symbol < plan.known_symbols_per_probe; ++symbol)
            {
                const auto plain = reference_channel_symbol_tribit(known_value, symbol);
                const auto expected = tribit_add(plain, randomizer.next_tribit());
                CHECK(transmitted[transmitted_index++] == expected);
            }
        }

        CHECK(bit_index == plan.coded_bits);
        CHECK(transmitted_index == plan.transmitted_symbols);
    }
}

void test_phase3_body_encoder_continuity() noexcept
{
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> first_information{};
    std::array<std::uint8_t, 360> second_information{};
    std::array<std::uint8_t, 720> continuous_information{};

    for (std::size_t index = 0U; index < first_information.size(); ++index)
    {
        first_information[index] = low_bits<1>((index * 13U) + 5U);
        second_information[index] = low_bits<1>((index * 7U) + 2U);
        continuous_information[index] = first_information[index];
        continuous_information[first_information.size() + index] = second_information[index];
    }

    std::array<std::uint8_t, 1440> continuous_coded{};
    CHECK(modem::common::encode_rate_half(continuous_information, continuous_coded).value() == continuous_coded.size());
    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> transmitted{};
    std::array<modem::common::IQSample, 1440> first_received{};
    std::array<modem::common::IQSample, 1440> second_received{};
    modem::m110a::BodyEncodeState state{};
    CHECK(modem::m110a::encode_body_block(first_information, plan, {coded, matrix, interleaved}, transmitted, state).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(transmitted, first_received).is_ok());

    for (std::size_t index = 0U; index < coded.size(); ++index)
    {
        CHECK(coded[index] == continuous_coded[index]);
    }

    CHECK(state.fec_state != 0U);
    CHECK(modem::m110a::encode_body_block(second_information, plan, {coded, matrix, interleaved}, transmitted, state).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(transmitted, second_received).is_ok());

    for (std::size_t index = 0U; index < coded.size(); ++index)
    {
        CHECK(coded[index] == continuous_coded[coded.size() + index]);
    }

    std::array<std::uint8_t, 720> reset_coded{};
    CHECK(modem::common::encode_rate_half(second_information, reset_coded).value() == reset_coded.size());
    bool boundary_state_is_observable = false;

    for (std::size_t index = 0U; index < coded.size(); ++index)
    {
        boundary_state_is_observable = boundary_state_is_observable || coded[index] != reset_coded[index];
    }

    CHECK(boundary_state_is_observable);
    std::array<float, 720> interleaved_soft{};
    std::array<float, 720> soft_matrix{};
    std::array<float, 720> coded_soft{};
    std::array<float, 720> rate_half_soft{};
    std::array<std::uint8_t, 360U * 64U> survivors{};
    std::array<std::uint8_t, 360> decoded{};
    const modem::m110a::BodyDecodeScratch decode_scratch{interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors};
    modem::m110a::BodyDecodeState decode_state{};
    CHECK(modem::m110a::decode_body_block(first_received, plan, decode_scratch, decoded, decode_state).is_ok());
    CHECK(decoded == first_information);
    CHECK(modem::m110a::decode_body_block(second_received, plan, decode_scratch, decoded, decode_state).is_ok());
    CHECK(decoded == second_information);
    decoded.fill(0U);
    CHECK(modem::m110a::decode_body_block(second_received, plan, decode_scratch, decoded).is_ok());
    CHECK(decoded != second_information);
}

void test_phase3_supervised_reequalization() noexcept
{
    // Iterative decode feedback support: a supervised re-equalization pass
    // trained on the transmitted reference must equalize a dispersive noisy
    // block at least as cleanly as the decision-directed pass from the same
    // starting state, and the state save/restore contract (copy the receiver,
    // rerun the block) must reproduce the pass exactly.
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 11U) + 3U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());
    static std::array<modem::common::IQSample, 2880> received{};

    for (std::size_t index = 0U; index < clean.size(); ++index)
    {
        const auto delayed = index < 3U ? modem::common::IQSample{} : clean[index - 3U];
        received[index] = 0.75F * clean[index] + modem::common::IQSample{0.35F, 0.30F} * delayed;
    }

    modem_test::DeterministicRng noise{0x3A4110BULL};
    modem_test::add_awgn(received, 0.02F, noise);
    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.55F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(17U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(1440U), preamble_tribits, acquisition.value()).is_ok());
    const auto receiver_at_block = receiver;
    std::array<modem::common::IQSample, 1440> equalized_unsupervised{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, equalized_unsupervised).is_ok());
    std::size_t unsupervised_errors{};

    for (std::size_t index = 0U; index < equalized_unsupervised.size(); ++index)
    {
        unsupervised_errors += modem::m110a::psk8_hard_demapper(equalized_unsupervised[index]) == body_tribits[index] ? 0U : 1U;
    }

    auto supervised_receiver = receiver_at_block;
    std::array<modem::common::IQSample, 1440> equalized_supervised{};
    CHECK(supervised_receiver.equalize_block_supervised(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, body_tribits, equalized_supervised).is_ok());
    std::size_t supervised_errors{};

    for (std::size_t index = 0U; index < equalized_supervised.size(); ++index)
    {
        supervised_errors += modem::m110a::psk8_hard_demapper(equalized_supervised[index]) == body_tribits[index] ? 0U : 1U;
    }

    CHECK(supervised_errors <= unsupervised_errors);
    // Restore-and-rerun must reproduce the supervised pass exactly.
    auto replay_receiver = receiver_at_block;
    std::array<modem::common::IQSample, 1440> equalized_replay{};
    CHECK(replay_receiver.equalize_block_supervised(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, body_tribits, equalized_replay).is_ok());
    bool identical = true;

    for (std::size_t index = 0U; index < equalized_replay.size(); ++index)
    {
        identical = identical && equalized_replay[index] == equalized_supervised[index];
    }

    CHECK(identical);
    // Reference-size mismatch is rejected.
    CHECK(!replay_receiver.equalize_block_supervised(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, std::span<const std::uint8_t>{body_tribits}.first(100U), equalized_replay)
               .is_ok());
}

// Phase-3 portable reference path: the same body-waveform vector and receiver
// stages execute on Windows, Linux, STM32H750, STM32L552, and i.MX RT1170.
void test_phase3_portable_body_pipeline() noexcept
{
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps75, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    CHECK(plan.information_bits == 45U);
    CHECK(plan.coded_bits == 90U);
    CHECK(plan.transmitted_symbols == 1440U);
    std::array<std::uint8_t, 45> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 5U) + 1U);
    }

    std::array<std::uint8_t, 90> coded{};
    std::array<std::uint8_t, 90> interleaver_matrix{};
    std::array<std::uint8_t, 90> interleaved{};
    std::array<std::uint8_t, 1440> transmitted{};
    const modem::m110a::BodyEncodeScratch encode_scratch{coded, interleaver_matrix, interleaved};
    CHECK(modem::m110a::encode_body_block(information, plan, encode_scratch, transmitted).is_ok());
    std::array<modem::common::IQSample, 1440> received{};
    CHECK(modem::m110a::body_tribits_to_iq(transmitted, received).is_ok());
    std::array<float, 90> interleaved_soft{};
    std::array<float, 90> soft_matrix{};
    std::array<float, 90> coded_soft{};
    std::array<float, 90> rate_half_soft{};
    std::array<std::uint8_t, 45 * 64> survivors{};
    std::array<std::uint8_t, 45> decoded{};
    const modem::m110a::BodyDecodeScratch decode_scratch{interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors};
    CHECK(modem::m110a::decode_body_block(received, plan, decode_scratch, decoded).is_ok());
    CHECK(decoded == information);
    std::array<std::uint8_t, 1440> preamble{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble).is_ok());
    std::array<modem::common::IQSample, 1440> preamble_iq{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble, preamble_iq).is_ok());
    std::array<modem::common::IQSample, 1447> acquisition_input{};
    constexpr float frequency_offset_hz = 12.0F;
    constexpr float carrier_phase = 0.37F;
    constexpr float radians_per_symbol = 2.0F * 3.14159265358979323846F * frequency_offset_hz / 2400.0F;

    for (std::size_t index = 0U; index < preamble_iq.size(); ++index)
    {
        acquisition_input[index + 7U] = preamble_iq[index] * std::polar(1.0F, carrier_phase + radians_per_symbol * as_real(index));
    }

    const auto acquisition = modem::m110a::acquire_body_preamble(acquisition_input, {2400.0F, 0.95F, 50.0F, 12U});
    CHECK(acquisition);

    if (acquisition)
    {
        CHECK(acquisition.value().first_preamble_symbol == 7U);
        CHECK(acquisition.value().detected_segment_symbol == 7U);
        CHECK(acquisition.value().preamble_countdown == 2U);
        CHECK(close(acquisition.value().frequency_offset_hz, frequency_offset_hz, 0.1F));
        CHECK(acquisition.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
        CHECK(acquisition.value().recognition.mode.data_rate == modem::common::DataRate::bps75);
    }

    std::array<modem::common::IQSample, 1440> second_segment_input{};

    for (std::size_t index = 480U; index < preamble_iq.size(); ++index)
    {
        second_segment_input[index] = preamble_iq[index] * std::polar(1.0F, carrier_phase + radians_per_symbol * as_real(index));
    }

    const auto second_segment_acquisition = modem::m110a::acquire_body_preamble(second_segment_input, {2400.0F, 0.95F, 50.0F, 600U});
    CHECK(second_segment_acquisition);

    if (second_segment_acquisition)
    {
        CHECK(second_segment_acquisition.value().first_preamble_symbol == 0U);
        CHECK(second_segment_acquisition.value().detected_segment_symbol == 480U);
        CHECK(second_segment_acquisition.value().preamble_countdown == 1U);
        CHECK(close(second_segment_acquisition.value().carrier_phase_radians, carrier_phase, 0.1F));
    }

    CHECK(modem::m110a::recognize_body_designators(5U, 6U, true).state == modem::m110a::BodyDesignatorState::recognized_unsupported);
    CHECK(modem::m110a::recognize_body_designators(3U, 3U, false).state == modem::m110a::BodyDesignatorState::invalid);
    constexpr std::array<std::uint8_t, 5> payload{1U, 0U, 1U, 1U, 0U};
    std::array<std::uint8_t, 225> framed{};
    const auto framed_count = modem::m110a::append_body_eom_and_flush(payload, plan.information_bits, framed);
    CHECK(framed_count);
    CHECK(framed_count.value() == 225U);

    for (std::size_t bit = 0U; bit < modem::m110a::body_eom_bits; ++bit)
    {
        CHECK(framed[payload.size() + bit] == ((modem::m110a::body_eom_word >> (modem::m110a::body_eom_bits - bit - 1U)) & 1U));
    }

    std::array<float, 3> soft{};
    CHECK(modem::m110a::psk8_soft_demapper(modem::m110a::psk8_symbol(modem::m110a::modified_gray_decode(5U, 3U)), 3U, soft).is_ok());
    CHECK(soft[0] < 0.0F);
    CHECK(soft[1] > 0.0F);
    CHECK(soft[2] < 0.0F);
    constexpr std::array<modem::common::IQSample, 4> known_probes{modem::common::IQSample{1.0F, 0.0F}, modem::common::IQSample{0.0F, 1.0F}, modem::common::IQSample{-1.0F, 0.0F},
                                                                  modem::common::IQSample{0.0F, -1.0F}};
    constexpr modem::common::IQSample channel_gain{0.75F, 0.25F};
    std::array<modem::common::IQSample, known_probes.size()> received_probes{};

    for (std::size_t index = 0U; index < known_probes.size(); ++index)
    {
        received_probes[index] = channel_gain * known_probes[index];
    }

    const auto channel = modem::m110a::estimate_flat_channel(received_probes, known_probes);
    CHECK(channel);
    CHECK(close(channel.value().gain.real(), channel_gain.real()));
    CHECK(close(channel.value().gain.imag(), channel_gain.imag()));
    CHECK(close(channel.value().mean_squared_error, 0.0F));
    modem::m110a::LmsEqualizer equalizer;
    CHECK(equalizer.configure(1U, 0.05F).is_ok());

    for (std::size_t iteration = 0U; iteration < 200U; ++iteration)
    {
        const auto desired = known_probes[iteration % known_probes.size()];
        std::ignore = equalizer.train(channel_gain * desired, desired);
    }

    const auto equalized = equalizer.filter(channel_gain * known_probes[0]);
    CHECK(close(equalized.real(), 1.0F, 1.0e-3F));
    CHECK(close(equalized.imag(), 0.0F, 1.0e-3F));
    modem::common::CarrierTracker carrier_tracker;
    CHECK(carrier_tracker.configure(0.1F, 0.01F).is_ok());
    carrier_tracker.reset(0.2F, 0.0F);
    const auto corrected = carrier_tracker.update(std::polar(1.0F, 0.2F), modem::common::IQSample{1.0F, 0.0F});
    CHECK(close(corrected.real(), 1.0F, 1.0e-5F));
    CHECK(!carrier_tracker.configure(-0.1F, 0.01F).is_ok());
    CHECK(!carrier_tracker.configure(0.1F, 0.01F, 0.0F).is_ok());
    CHECK(!carrier_tracker.configure(0.1F, 0.01F, std::numeric_limits<float>::infinity()).is_ok());
    CHECK(carrier_tracker.configure(0.1F, 0.5F, 0.05F).is_ok());
    carrier_tracker.reset(std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity());
    CHECK(close(carrier_tracker.phase_radians(), 0.0F));
    CHECK(close(carrier_tracker.frequency_radians_per_symbol(), 0.0F));

    for (std::size_t index = 0U; index < 1000U; ++index)
    {
        std::ignore = carrier_tracker.update(modem::common::IQSample{-1.0F, 0.0F}, modem::common::IQSample{1.0F, 0.0F});
        CHECK(std::isfinite(carrier_tracker.phase_radians()));
        CHECK(std::abs(carrier_tracker.frequency_radians_per_symbol()) <= carrier_tracker.maximum_frequency_radians_per_symbol());
    }
}

void test_phase3_asserted_impaired_receiver_path() noexcept
{
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 13U) + 5U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(preamble_tribits.size())).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(preamble_tribits.size())).is_ok());
    constexpr float carrier_offset_hz = 8.0F;
    constexpr float phase_offset = 0.29F;
    constexpr float radians_per_symbol = 2.0F * 3.14159265358979323846F * carrier_offset_hz / 2400.0F;
    constexpr modem::common::IQSample flat_channel{0.78F, 0.18F};
    auto received = clean;

    for (std::size_t index = 0U; index < received.size(); ++index)
    {
        received[index] *= flat_channel * std::polar(1.0F, phase_offset + radians_per_symbol * as_real(index));
    }

    modem_test::DeterministicRng noise{0x600110BULL};
    modem_test::add_awgn(received, 0.01F, noise);
    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.85F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    CHECK(acquisition.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
    CHECK(acquisition.value().recognition.mode.data_rate == modem::common::DataRate::bps600);
    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(8U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(preamble_tribits.size()), preamble_tribits, acquisition.value()).is_ok());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(preamble_tribits.size()), plan, equalized).is_ok());
    std::array<float, 720> interleaved_soft{};
    std::array<float, 720> soft_matrix{};
    std::array<float, 720> coded_soft{};
    std::array<float, 720> rate_half_soft{};
    std::array<std::uint8_t, 360 * 64> survivors{};
    std::array<std::uint8_t, 360> decoded{};
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information);
    std::array<modem::common::IQSample, 2880> delayed_path{};

    for (std::size_t index = 0U; index < clean.size(); ++index)
    {
        const auto delayed = index < 5U ? modem::common::IQSample{} : clean[index - 5U];
        delayed_path[index] = (0.82F * clean[index] + modem::common::IQSample{0.42F, 0.16F} * delayed) * std::polar(1.0F, phase_offset + radians_per_symbol * as_real(index));
    }

    modem_test::DeterministicRng delayed_noise{0xD1E110BULL};
    modem_test::add_awgn(delayed_path, 0.006F, delayed_noise);
    const auto delayed_acquisition = modem::m110a::acquire_body_preamble(delayed_path, {2400.0F, 0.65F, 40.0F, 1U});
    CHECK(delayed_acquisition);

    if (!delayed_acquisition)
    {
        return;
    }

    modem::m110a::BodyAdaptiveReceiver delayed_receiver;
    CHECK(delayed_receiver.configure(17U, 0.06F, 0.02F, 0.0002F).is_ok());
    CHECK(delayed_receiver.train_preamble(std::span<const modem::common::IQSample>{delayed_path}.first(preamble_tribits.size()), preamble_tribits, delayed_acquisition.value()).is_ok());
    CHECK(delayed_receiver.equalize_block(std::span<const modem::common::IQSample>{delayed_path}.subspan(preamble_tribits.size()), plan, equalized).is_ok());
    decoded.fill(0U);
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information);
}

void test_phase3_receiver_lifecycle() noexcept
{
    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(!receiver.is_configured());
    CHECK(!receiver.is_trained());
    CHECK(!receiver.rearm().is_ok());
    CHECK(receiver.configure(8U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.is_configured());
    CHECK(!receiver.is_trained());
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto mode = plan_result.value().mode;
    std::array<std::uint8_t, 1440> preamble{};
    CHECK(modem::m110a::generate_body_preamble(mode, preamble).is_ok());
    std::array<modem::common::IQSample, 1440> preamble_symbols{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble, preamble_symbols).is_ok());
    const auto acquisition = modem::m110a::acquire_body_preamble(preamble_symbols, {2400.0F, 0.85F, 1.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    CHECK(receiver.train_preamble(preamble_symbols, preamble, acquisition.value()).is_ok());
    CHECK(receiver.is_trained());
    CHECK(receiver.rearm().is_ok());
    CHECK(receiver.is_configured());
    CHECK(!receiver.is_trained());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(!receiver.equalize_block(preamble_symbols, plan_result.value(), equalized).is_ok());
    const auto decode_rearmed_burst = [&](std::uint32_t pattern, modem::common::IQSample channel, float phase_radians, float frequency_offset_hz) noexcept
    {
        const auto& plan = plan_result.value();
        std::array<std::uint8_t, 360> information{};
        std::array<std::uint8_t, 720> coded{};
        std::array<std::uint8_t, 720> matrix{};
        std::array<std::uint8_t, 720> interleaved{};
        std::array<std::uint8_t, 1440> body_tribits{};
        std::array<modem::common::IQSample, 2880> received{};
        CHECK(plan.information_bits == information.size());

        for (std::size_t index = 0U; index < information.size(); ++index)
        {
            information[index] = low_bits<1>((index * pattern) + (index / 11U) + pattern);
        }

        CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
        CHECK(modem::m110a::body_tribits_to_iq(preamble, std::span<modem::common::IQSample>{received}.first(preamble.size())).is_ok());
        CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{received}.subspan(preamble.size())).is_ok());
        const auto frequency_radians_per_symbol = 2.0F * 3.14159265358979323846F * frequency_offset_hz / 2400.0F;

        for (std::size_t index = 0U; index < received.size(); ++index)
        {
            received[index] *= channel * std::polar(1.0F, phase_radians + frequency_radians_per_symbol * as_real(index));
        }

        const auto burst_acquisition = modem::m110a::acquire_body_preamble(std::span<const modem::common::IQSample>{received}.first(preamble.size()), {2400.0F, 0.80F, 40.0F, 1U});
        CHECK(burst_acquisition);

        if (!burst_acquisition)
        {
            return;
        }

        CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(preamble.size()), preamble, burst_acquisition.value()).is_ok());
        CHECK(receiver.is_trained());
        CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(preamble.size()), plan, equalized).is_ok());
        std::array<float, 720> interleaved_soft{};
        std::array<float, 720> soft_matrix{};
        std::array<float, 720> coded_soft{};
        std::array<float, 720> rate_half_soft{};
        std::array<std::uint8_t, 360 * 64> survivors{};
        std::array<std::uint8_t, 360> decoded{};
        CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
        CHECK(decoded == information);
    };
    // A rearmed receiver must not retain channel/carrier state from the prior
    // burst. Exercise two exact decodes with materially different gain, phase,
    // and frequency offset through one configured receiver instance.
    decode_rearmed_burst(13U, {0.78F, 0.16F}, 0.27F, 7.0F);
    CHECK(receiver.rearm().is_ok());
    CHECK(receiver.is_configured());
    CHECK(!receiver.is_trained());
    decode_rearmed_burst(29U, {0.51F, -0.34F}, -0.63F, -11.0F);
    receiver.reset();
    CHECK(!receiver.is_configured());
    CHECK(!receiver.is_trained());
    CHECK(!receiver.train_preamble(preamble_symbols, preamble, acquisition.value()).is_ok());
    CHECK(!receiver.configure(0U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(!receiver.is_configured());
    CHECK(!receiver.is_trained());
}

void test_phase3_long_preamble_countdown_fallback() noexcept
{
    constexpr std::size_t segment_symbols = modem::m110a::body_preamble_segment_symbols;
    constexpr std::size_t prefix_symbols = modem::m110a::body_preamble_acquisition_prefix_symbols;
    constexpr std::size_t corrupted_segment = 2U;
    constexpr std::array<std::uint8_t, 9> prefix{0U, 1U, 3U, 0U, 1U, 3U, 1U, 2U, 0U};
    constexpr std::array<std::uint8_t, 3> countdowns{23U, 22U, 10U};
    const auto designators = modem::m110a::body_designators({modem::common::DataRate::bps2400, modem::common::BodyInterleave::long_block});
    CHECK(designators);

    if (!designators)
    {
        return;
    }

    std::array<std::uint8_t, countdowns.size() * segment_symbols> preamble{};
    modem::m110a::SyncRandomizer randomizer;
    std::size_t written{};

    for (const auto countdown : countdowns)
    {
        const std::array<unsigned, 15> channel_symbols{
            prefix[0],
            prefix[1],
            prefix[2],
            prefix[3],
            prefix[4],
            prefix[5],
            prefix[6],
            prefix[7],
            prefix[8],
            designators.value().d1,
            designators.value().d2,
            4U | ((countdown >> 4U) & 3U),
            4U | ((countdown >> 2U) & 3U),
            4U | (countdown & 3U),
            0U,
        };

        for (const auto channel_symbol : channel_symbols)
        {
            for (std::size_t spread = 0U; spread < 32U; ++spread)
            {
                preamble[written++] = tribit_add(modem::m110a::body_channel_symbol_tribit(channel_symbol, spread), randomizer.next_tribit());
            }
        }
    }

    for (std::size_t segment = 0U; segment < corrupted_segment; ++segment)
    {
        for (std::size_t symbol = 0U; symbol < prefix_symbols; symbol += 16U)
        {
            const auto index = segment * segment_symbols + symbol;
            preamble[index] = tribit_add(preamble[index], 4U);
        }
    }

    std::array<modem::common::IQSample, countdowns.size() * segment_symbols> received{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble, received).is_ok());
    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.75F, 50.0F, corrupted_segment * segment_symbols + 120U});
    CHECK(acquisition);

    if (acquisition)
    {
        CHECK(acquisition.value().first_preamble_symbol == 0U);
        CHECK(acquisition.value().detected_segment_symbol == 0U);
        CHECK(acquisition.value().first_body_symbol == 24U * segment_symbols);
        CHECK(acquisition.value().preamble_start_in_buffer);
        CHECK(acquisition.value().preamble_countdown == 23U);
        CHECK(acquisition.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
        CHECK(acquisition.value().recognition.mode.data_rate == modem::common::DataRate::bps2400);
        CHECK(acquisition.value().recognition.mode.interleave == modem::common::BodyInterleave::long_block);
    }

    auto generate_three_segment_capture = [&](std::size_t first_segment, std::span<std::uint8_t> capture) noexcept
    {
        modem::m110a::SyncRandomizer capture_randomizer;
        std::size_t capture_index{};

        for (std::size_t segment = 0U; segment < first_segment + 3U; ++segment)
        {
            const auto countdown = narrow<std::uint8_t>(23U - segment);
            const std::array<unsigned, 15> channel_symbols{
                prefix[0],
                prefix[1],
                prefix[2],
                prefix[3],
                prefix[4],
                prefix[5],
                prefix[6],
                prefix[7],
                prefix[8],
                designators.value().d1,
                designators.value().d2,
                4U | ((countdown >> 4U) & 3U),
                4U | ((countdown >> 2U) & 3U),
                4U | (countdown & 3U),
                0U,
            };

            for (const auto channel_symbol : channel_symbols)
            {
                for (std::size_t spread = 0U; spread < 32U; ++spread)
                {
                    const auto tribit = tribit_add(modem::m110a::body_channel_symbol_tribit(channel_symbol, spread), capture_randomizer.next_tribit());

                    if (segment >= first_segment)
                    {
                        capture[capture_index++] = tribit;
                    }
                }
            }
        }

        return capture_index;
    };
    static std::array<std::uint8_t, 3U * segment_symbols> partial_preamble{};
    static std::array<modem::common::IQSample, 3U * segment_symbols> partial_received{};
    const auto verify_partial_capture = [&](std::size_t first_segment, std::uint8_t expected_countdown) noexcept
    {
        CHECK(generate_three_segment_capture(first_segment, partial_preamble) == partial_preamble.size());
        CHECK(modem::m110a::body_tribits_to_iq(partial_preamble, partial_received).is_ok());
        const auto partial_acquisition = modem::m110a::acquire_body_preamble(partial_received, {2400.0F, 0.90F, 50.0F, 0U});
        CHECK(partial_acquisition);

        if (!partial_acquisition)
        {
            return;
        }

        CHECK(partial_acquisition.value().detected_segment_symbol == 0U);
        CHECK(partial_acquisition.value().first_preamble_symbol == 0U);
        CHECK(partial_acquisition.value().first_body_symbol == (24U - first_segment) * segment_symbols);
        CHECK(!partial_acquisition.value().preamble_start_in_buffer);
        CHECK(partial_acquisition.value().preamble_countdown == expected_countdown);
        CHECK(partial_acquisition.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
        CHECK(partial_acquisition.value().recognition.mode.data_rate == modem::common::DataRate::bps2400);
        CHECK(partial_acquisition.value().recognition.mode.interleave == modem::common::BodyInterleave::long_block);
    };
    verify_partial_capture(8U, 15U);
    verify_partial_capture(21U, 2U);
}

void test_phase3_fading_rotation_countdown_acquisition() noexcept
{
    // Regression for the PathSim CCIR-good long-mode failure: over a fading
    // channel the frequency measured on a segment's acquisition prefix does
    // not describe the phase trajectory at that segment's countdown symbols.
    // Modeled here as an additional phase slew that begins after the prefix,
    // the coherent extrapolation is off by more than 90 degrees at C1-C3, so
    // every segment's countdown decodes wrong and the body boundary lands a
    // whole 480-symbol segment away; the noncoherent orthogonal-sequence
    // decode only needs phase stability inside one 32-symbol block and must
    // keep the exact boundary.
    constexpr std::size_t segment_symbols = modem::m110a::body_preamble_segment_symbols;
    constexpr std::size_t prefix_symbols = modem::m110a::body_preamble_acquisition_prefix_symbols;
    const modem::m110a::BodyMode mode{modem::common::DataRate::bps600, modem::common::BodyInterleave::long_block};
    static std::array<std::uint8_t, 24U * segment_symbols> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 24U * segment_symbols> received{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, received).is_ok());
    constexpr float base_frequency_radians = 0.005F;
    constexpr float divergence_radians_per_symbol = 0.022F;
    constexpr float initial_phase = 0.83F;
    constexpr modem::common::IQSample flat_channel{0.71F, -0.32F};

    for (std::size_t index = 0U; index < received.size(); ++index)
    {
        const auto segment_position = index % segment_symbols;
        const auto divergence = segment_position > prefix_symbols ? divergence_radians_per_symbol * as_real(segment_position - prefix_symbols) : 0.0F;
        received[index] *= flat_channel * std::polar(1.0F, initial_phase + base_frequency_radians * as_real(index) + divergence);
    }

    modem_test::DeterministicRng noise{0xFAD1116ULL};
    modem_test::add_awgn(received, 0.05F, noise);
    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.55F, 40.0F, 4U * segment_symbols});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    CHECK(acquisition.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
    CHECK(acquisition.value().recognition.mode.data_rate == mode.data_rate);
    CHECK(acquisition.value().recognition.mode.interleave == mode.interleave);
    CHECK(acquisition.value().first_body_symbol == 24U * segment_symbols);
    CHECK(acquisition.value().detected_segment_symbol % segment_symbols == 0U);
    CHECK(widen<std::size_t>(acquisition.value().preamble_countdown) == 23U - acquisition.value().detected_segment_symbol / segment_symbols);
}

void test_phase3_continuous_stream_loss_and_reacquisition() noexcept
{
    //: one continuous symbol stream carries a burst, a signal-loss
    // gap, and a second burst with a different payload. The receiver must
    // decode the first burst with an in-lock block probe residual, report a
    // saturated residual when equalizing past the end of the transmission,
    // then re-arm and exactly decode the second burst.
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information_a{};
    std::array<std::uint8_t, 360> information_b{};

    for (std::size_t index = 0U; index < information_a.size(); ++index)
    {
        information_a[index] = low_bits<1>((index * 5U) + 1U);
        information_b[index] = low_bits<1>((index * 11U) + 2U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_a{};
    std::array<std::uint8_t, 1440> body_b{};
    CHECK(modem::m110a::encode_body_block(information_a, plan, {coded, matrix, interleaved}, body_a).is_ok());
    CHECK(modem::m110a::encode_body_block(information_b, plan, {coded, matrix, interleaved}, body_b).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    constexpr std::size_t burst_symbols = 2880U;
    constexpr std::size_t gap_symbols = 480U;
    static std::array<modem::common::IQSample, 2U * burst_symbols + gap_symbols> stream{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{stream}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_a, std::span<modem::common::IQSample>{stream}.subspan(1440U, 1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{stream}.subspan(burst_symbols + gap_symbols, 1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_b, std::span<modem::common::IQSample>{stream}.subspan(burst_symbols + gap_symbols + 1440U, 1440U)).is_ok());
    constexpr float radians_per_symbol = 2.0F * 3.14159265358979323846F * 4.0F / 2400.0F;

    for (std::size_t index = 0U; index < stream.size(); ++index)
    {
        stream[index] *= modem::common::IQSample{0.85F, 0.21F} * std::polar(1.0F, 0.4F + radians_per_symbol * as_real(index));
    }

    for (std::size_t index = burst_symbols; index < burst_symbols + gap_symbols; ++index)
    {
        stream[index] = modem::common::IQSample{};
    }

    modem_test::DeterministicRng noise{0x3A2110BULL};
    modem_test::add_awgn(stream, 0.01F, noise);
    const auto acquisition_a = modem::m110a::acquire_body_preamble(stream, {2400.0F, 0.85F, 40.0F, 1U});
    CHECK(acquisition_a);

    if (!acquisition_a)
    {
        return;
    }

    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(8U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{stream}.first(1440U), preamble_tribits, acquisition_a.value()).is_ok());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{stream}.subspan(1440U, 1440U), plan, equalized).is_ok());
    // Calibration basis (measured on this vector): in-lock block probe
    // residual ~0.02; the block equalized across the signal-loss gap
    // saturates toward the unit constellation power. The 0.5 boundary sits
    // an order of magnitude above in-lock and well below saturation.
    constexpr float loss_of_lock_threshold = 0.5F;
    CHECK(receiver.last_block_probe_error() < 0.25F * loss_of_lock_threshold);
    std::array<float, 720> interleaved_soft{};
    std::array<float, 720> soft_matrix{};
    std::array<float, 720> coded_soft{};
    std::array<float, 720> rate_half_soft{};
    std::array<std::uint8_t, 360 * 64> survivors{};
    std::array<std::uint8_t, 360> decoded{};
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information_a);
    // Streaming continuation past the end of the transmission: the "next
    // block" spans the loss gap and the start of the unrelated second burst.
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{stream}.subspan(burst_symbols, 1440U), plan, equalized).is_ok());
    CHECK(receiver.last_block_probe_error() > loss_of_lock_threshold);
    CHECK(receiver.rearm().is_ok());
    const auto tail = std::span<const modem::common::IQSample>{stream}.subspan(burst_symbols + gap_symbols);
    const auto acquisition_b = modem::m110a::acquire_body_preamble(tail, {2400.0F, 0.85F, 40.0F, 1U});
    CHECK(acquisition_b);

    if (!acquisition_b)
    {
        return;
    }

    CHECK(receiver.train_preamble(tail.first(1440U), preamble_tribits, acquisition_b.value()).is_ok());
    CHECK(receiver.equalize_block(tail.subspan(1440U, 1440U), plan, equalized).is_ok());
    CHECK(receiver.last_block_probe_error() < 0.25F * loss_of_lock_threshold);
    decoded.fill(0U);
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information_b);
}

void test_phase3_frequency_offset_envelope() noexcept
{
    // carrier envelope: the standard's Doppler-shift family tests
    // demand acquisition and exact decode at a fixed +/-75 Hz offset. Both
    // polarities must acquire within the host tool's 120 Hz gate, estimate
    // the offset closely, and decode the block exactly.
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 3U) + 2U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());

    for (const float offset_hz : {75.0F, -75.0F})
    {
        static std::array<modem::common::IQSample, 2880> received{};
        const float radians_per_symbol = 2.0F * 3.14159265358979323846F * offset_hz / 2400.0F;

        for (std::size_t index = 0U; index < clean.size(); ++index)
        {
            received[index] = clean[index] * modem::common::IQSample{0.8F, 0.15F} * std::polar(1.0F, 0.7F + radians_per_symbol * as_real(index));
        }

        modem_test::DeterministicRng noise{0x75110BULL + (offset_hz > 0.0F ? 1ULL : 2ULL)};
        modem_test::add_awgn(received, 0.01F, noise);
        const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.80F, 120.0F, 1U});
        CHECK(acquisition);

        if (!acquisition)
        {
            continue;
        }

        CHECK(std::abs(acquisition.value().frequency_offset_hz - offset_hz) < 3.0F);
        modem::m110a::BodyAdaptiveReceiver receiver;
        CHECK(receiver.configure(8U, 0.08F, 0.02F, 0.0002F).is_ok());
        CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(1440U), preamble_tribits, acquisition.value()).is_ok());
        std::array<modem::common::IQSample, 1440> equalized{};
        CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, equalized).is_ok());
        std::array<float, 720> interleaved_soft{};
        std::array<float, 720> soft_matrix{};
        std::array<float, 720> coded_soft{};
        std::array<float, 720> rate_half_soft{};
        std::array<std::uint8_t, 360 * 64> survivors{};
        std::array<std::uint8_t, 360> decoded{};
        CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
        CHECK(decoded == information);
    }
}

void test_phase3_countdown_structural_rejection() noexcept
{
    // P3A-CR-10: a preamble segment whose countdown symbols decode below 4
    // violates the standard's 4|digit structure and must be rejected as a
    // candidate. A capture holding only such a segment must not acquire; in a
    // full preamble the surviving segments must still resolve the boundary.
    constexpr std::size_t segment_symbols = modem::m110a::body_preamble_segment_symbols;
    constexpr std::array<std::uint8_t, 9> prefix{0U, 1U, 3U, 0U, 1U, 3U, 1U, 2U, 0U};
    const auto designators = modem::m110a::body_designators({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(designators);

    if (!designators)
    {
        return;
    }

    const auto build_segment = [&](std::uint8_t countdown, bool corrupt_countdown, std::span<std::uint8_t> output, modem::m110a::SyncRandomizer& randomizer) noexcept
    {
        std::array<unsigned, 15> channel_symbols{};

        for (std::size_t index = 0U; index < prefix.size(); ++index)
        {
            channel_symbols[index] = prefix[index];
        }

        channel_symbols[9] = designators.value().d1;
        channel_symbols[10] = designators.value().d2;
        channel_symbols[11] = corrupt_countdown ? 2U : 4U | ((countdown >> 4U) & 3U);
        channel_symbols[12] = corrupt_countdown ? 2U : 4U | ((countdown >> 2U) & 3U);
        channel_symbols[13] = corrupt_countdown ? 2U : 4U | (countdown & 3U);
        channel_symbols[14] = 0U;
        std::size_t written{};

        for (const auto channel_symbol : channel_symbols)
        {
            for (std::size_t spread = 0U; spread < 32U; ++spread)
            {
                output[written++] = tribit_add(modem::m110a::body_channel_symbol_tribit(channel_symbol, spread), randomizer.next_tribit());
            }
        }
    };
    // A lone structurally invalid segment must not produce an acquisition.
    static std::array<std::uint8_t, segment_symbols> lone_tribits{};
    modem::m110a::SyncRandomizer lone_randomizer;
    build_segment(0U, true, lone_tribits, lone_randomizer);
    static std::array<modem::common::IQSample, segment_symbols> lone_received{};
    CHECK(modem::m110a::body_tribits_to_iq(lone_tribits, lone_received).is_ok());
    const auto lone = modem::m110a::acquire_body_preamble(lone_received, {2400.0F, 0.75F, 50.0F, 1U});
    CHECK(!lone);
    // A full short preamble whose middle segment carries the invalid
    // countdown still resolves the correct boundary from the other segments.
    static std::array<std::uint8_t, 3U * segment_symbols> full_tribits{};
    modem::m110a::SyncRandomizer full_randomizer;
    build_segment(2U, false, std::span<std::uint8_t>{full_tribits}.first(segment_symbols), full_randomizer);
    build_segment(1U, true, std::span<std::uint8_t>{full_tribits}.subspan(segment_symbols, segment_symbols), full_randomizer);
    build_segment(0U, false, std::span<std::uint8_t>{full_tribits}.subspan(2U * segment_symbols, segment_symbols), full_randomizer);
    static std::array<modem::common::IQSample, 3U * segment_symbols> full_received{};
    CHECK(modem::m110a::body_tribits_to_iq(full_tribits, full_received).is_ok());
    const auto full = modem::m110a::acquire_body_preamble(full_received, {2400.0F, 0.75F, 50.0F, 2U * segment_symbols + 8U});
    CHECK(full);

    if (full)
    {
        CHECK(full.value().first_body_symbol == 3U * segment_symbols);
        CHECK(full.value().recognition.state == modem::m110a::BodyDesignatorState::supported);
        CHECK(full.value().recognition.mode.data_rate == modem::common::DataRate::bps600);
    }
}

void test_phase3_training_replay_convergence() noexcept
{
    // Dispersive-channel training regression: preamble training over a static
    // two-path channel must deliver an equalizer whose first body block is
    // essentially error-free (measured: 0-1 reference symbol errors across
    // echo 0.35-0.45 at delays 3-5). A pass-count-discriminating vector is
    // deliberately not attempted here: on a static channel one full-preamble
    // pass already converges, and the multi-pass benefit is only measurable
    // on fading channels (recorded in the P3A review's PathSim comparison).
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 7U) + 5U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());
    static std::array<modem::common::IQSample, 2880> received{};

    for (std::size_t index = 0U; index < clean.size(); ++index)
    {
        const auto delayed = index < 3U ? modem::common::IQSample{} : clean[index - 3U];
        received[index] = 0.75F * clean[index] + modem::common::IQSample{0.35F, 0.30F} * delayed;
    }

    modem_test::DeterministicRng noise{0x3A4110BULL};
    modem_test::add_awgn(received, 0.02F, noise);
    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.55F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(17U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(1440U), preamble_tribits, acquisition.value()).is_ok());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(1440U), plan, equalized).is_ok());
    std::size_t symbol_errors{};

    for (std::size_t index = 0U; index < equalized.size(); ++index)
    {
        symbol_errors += modem::m110a::psk8_hard_demapper(equalized[index]) == body_tribits[index] ? 0U : 1U;
    }

    CHECK(symbol_errors <= 40U);
}

void test_phase3_csi_weighted_soft_metrics() noexcept
{
    // The adaptive receiver scales each frame's data symbols by the reciprocal
    // of the local probe residual power, so a frame lost to the channel is
    // demapped as near-erasure instead of competing at full confidence.
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 7U) + 3U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    std::array<modem::common::IQSample, 2880> received{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{received}.first(preamble_tribits.size())).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{received}.subspan(preamble_tribits.size())).is_ok());
    const auto frame_symbols = plan.frame_symbols();
    constexpr std::size_t erased_frame = 20U;
    const auto erased_first = preamble_tribits.size() + erased_frame * frame_symbols;

    for (std::size_t index = 0U; index < frame_symbols; ++index)
    {
        received[erased_first + index] = modem::common::IQSample{};
    }

    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.85F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(8U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(preamble_tribits.size()), preamble_tribits, acquisition.value()).is_ok());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(preamble_tribits.size()), plan, equalized).is_ok());
    const auto mean_data_magnitude = [&](std::size_t frame) noexcept
    {
        float sum{};

        for (std::size_t symbol = 0U; symbol < plan.unknown_symbols_per_probe; ++symbol)
        {
            sum += std::abs(equalized[frame * frame_symbols + symbol]);
        }

        return sum / as_real(plan.unknown_symbols_per_probe);
    };
    CHECK(mean_data_magnitude(erased_frame) < 0.1F * mean_data_magnitude(10U));
    std::array<float, 720> interleaved_soft{};
    std::array<float, 720> soft_matrix{};
    std::array<float, 720> coded_soft{};
    std::array<float, 720> rate_half_soft{};
    std::array<std::uint8_t, 360 * 64> survivors{};
    std::array<std::uint8_t, 360> decoded{};
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information);
}

void test_phase3_receiver_residual_frequency_initialization() noexcept
{
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps75, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 45> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 11U) + 3U);
    }

    std::array<std::uint8_t, 90> coded{};
    std::array<std::uint8_t, 90> matrix{};
    std::array<std::uint8_t, 90> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    std::array<modem::common::IQSample, 2880> received{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{received}.first(preamble_tribits.size())).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{received}.subspan(preamble_tribits.size())).is_ok());
    constexpr float actual_frequency_offset_hz = 4.0F;
    constexpr float radians_per_symbol = 2.0F * 3.14159265358979323846F * actual_frequency_offset_hz / 2400.0F;

    for (std::size_t index = 0U; index < received.size(); ++index)
    {
        received[index] *= modem::common::IQSample{0.82F, 0.23F} * std::polar(1.0F, 0.31F + radians_per_symbol * as_real(index));
    }

    auto acquisition = modem::m110a::acquire_body_preamble(std::span<const modem::common::IQSample>{received}.first(preamble_tribits.size()), {2400.0F, 0.85F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    // Deliberately retain a small coarse-frequency error. Over a full
    // preamble this rotates the flat-channel estimate through two complete
    // turns, while the acquisition prefix remains coherent enough to seed the
    // supervised carrier/equalizer loops.
    acquisition.value().frequency_offset_hz += 3.3333333F;
    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.configure(17U, 0.08F, 0.02F, 0.0002F, 0U).is_ok());
    CHECK(receiver.equalizer().feedback_taps() == 0U);
    CHECK(receiver.train_preamble(std::span<const modem::common::IQSample>{received}.first(preamble_tribits.size()), preamble_tribits, acquisition.value()).is_ok());
    std::array<modem::common::IQSample, 1440> equalized{};
    CHECK(receiver.equalize_block(std::span<const modem::common::IQSample>{received}.subspan(preamble_tribits.size()), plan, equalized).is_ok());
    CHECK(std::isfinite(receiver.carrier_tracker().frequency_radians_per_symbol()));
    CHECK(std::abs(receiver.carrier_tracker().frequency_radians_per_symbol()) <= receiver.carrier_tracker().maximum_frequency_radians_per_symbol());
    std::array<float, 90> interleaved_soft{};
    std::array<float, 90> soft_matrix{};
    std::array<float, 90> coded_soft{};
    std::array<float, 90> rate_half_soft{};
    std::array<std::uint8_t, 45U * 64U> survivors{};
    std::array<std::uint8_t, 45> decoded{};
    CHECK(modem::m110a::decode_body_block(equalized, plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors}, decoded).is_ok());
    CHECK(decoded == information);
}

void test_phase3_probe_dfe() noexcept
{
    modem::m110a::ProbeDfe dfe;
    CHECK(dfe.configure(1U, 3U, 1U, 0U, 0.12F).is_ok());
    constexpr modem::common::IQSample echo{0.83F, 0.46F};
    modem::common::IQSample previous{};
    std::uint32_t state = 0x110B75U;

    for (std::size_t index = 0U; index < 800U; ++index)
    {
        state = state * 1664525U + 1013904223U;
        const auto desired = modem::m110a::psk8_symbol(modem::common::bits<3, std::uint8_t>(state, 21U));
        const std::array<modem::common::IQSample, 1> window{desired + echo * previous};
        dfe.adapt(window, desired);
        previous = desired;
    }

    float error_energy{};

    for (std::size_t index = 800U; index < 864U; ++index)
    {
        state = state * 1664525U + 1013904223U;
        const auto desired = modem::m110a::psk8_symbol(modem::common::bits<3, std::uint8_t>(state, 21U));
        const std::array<modem::common::IQSample, 1> window{desired + echo * previous};
        const auto output = dfe.filter(window);
        error_energy += std::norm(output - desired);
        dfe.commit_decision(desired);
        previous = desired;
    }

    CHECK(error_energy / 64.0F < 1.0e-3F);
    CHECK(std::abs(dfe.feedback_coefficients()[0]) > 0.25F);
    modem::m110a::ProbeDfe feedforward_only;
    CHECK(feedforward_only.configure(3U, 0U, 1U, 1U, 0.05F).is_ok());
    CHECK(feedforward_only.feedback_taps() == 0U);
    feedforward_only.commit_decision(modem::common::IQSample{1.0F, 0.0F});
    modem::m110a::ProbeDfe fractionally_spaced;
    CHECK(fractionally_spaced.configure(17U, 8U, 2U, 8U, 0.05F).is_ok());
    CHECK(fractionally_spaced.samples_per_symbol() == 2U);
    CHECK(fractionally_spaced.cursor() == 8U);
    CHECK(close(fractionally_spaced.feedforward_coefficients()[8U].real(), 1.0F));
    CHECK(!fractionally_spaced.configure(17U, 8U, 3U, 8U, 0.05F).is_ok());
}

void test_phase3_watterson_statistics() noexcept
{
    constexpr float sample_rate_hz = 240.0F;
    constexpr float doppler_hz = 1.0F;
    constexpr std::size_t sample_count = 16384U;
    constexpr std::size_t block_size = 128U;
    constexpr std::size_t correlation_lag = 60U;
    const modem_test::WattersonConfig direct_config{sample_rate_hz, doppler_hz, 2U, 1.0F, 0.0F, 0x110B5202ULL};
    const modem_test::WattersonConfig delayed_config{sample_rate_hz, doppler_hz, 2U, 0.0F, 1.0F, 0x110B5202ULL};
    modem_test::WattersonChannel direct_channel;
    modem_test::WattersonChannel delayed_channel;
    CHECK(direct_channel.configure(direct_config).is_ok());
    CHECK(delayed_channel.configure(delayed_config).is_ok());
    std::array<modem::common::IQSample, block_size> input{};
    std::array<modem::common::IQSample, block_size> direct{};
    std::array<modem::common::IQSample, block_size> delayed{};
    std::array<modem::common::IQSample, correlation_lag> history{};
    input.fill(modem::common::IQSample{1.0F, 0.0F});
    modem::common::IQSample direct_sum{};
    modem::common::IQSample delayed_sum{};
    modem::common::IQSample path_cross{};
    modem::common::IQSample lag_cross{};
    float direct_power{};
    float delayed_power{};
    float direct_fourth{};
    float direct_i_power{};
    float direct_q_power{};
    std::size_t accepted{};
    std::size_t lag_pairs{};

    for (std::size_t processed = 0U; processed < sample_count; processed += block_size)
    {
        CHECK(direct_channel.process(input, direct).is_ok());
        CHECK(delayed_channel.process(input, delayed).is_ok());

        for (std::size_t index = 0U; index < block_size; ++index)
        {
            const auto absolute_index = processed + index;

            if (absolute_index < 2U)
            {
                continue;
            }

            const auto direct_norm = std::norm(direct[index]);
            const auto delayed_norm = std::norm(delayed[index]);
            direct_sum += direct[index];
            delayed_sum += delayed[index];
            direct_power += direct_norm;
            delayed_power += delayed_norm;
            direct_fourth += direct_norm * direct_norm;
            direct_i_power += direct[index].real() * direct[index].real();
            direct_q_power += direct[index].imag() * direct[index].imag();
            path_cross += direct[index] * std::conj(delayed[index]);

            if (accepted >= correlation_lag)
            {
                lag_cross += direct[index] * std::conj(history[accepted % correlation_lag]);
                ++lag_pairs;
            }

            history[accepted % correlation_lag] = direct[index];
            ++accepted;
        }
    }

    const auto inverse_count = 1.0F / as_real(accepted);
    const auto mean_direct = direct_sum * inverse_count;
    const auto mean_delayed = delayed_sum * inverse_count;
    const auto average_direct_power = direct_power * inverse_count;
    const auto average_delayed_power = delayed_power * inverse_count;
    const auto normalized_fourth_moment = direct_fourth * inverse_count / (average_direct_power * average_direct_power);
    const auto normalized_path_cross = std::abs(path_cross) * inverse_count / std::sqrt(average_direct_power * average_delayed_power);
    const auto normalized_lag_cross = std::real(lag_cross) / as_real(lag_pairs) / average_direct_power;
    CHECK(std::abs(mean_direct) < 0.20F);
    CHECK(std::abs(mean_delayed) < 0.20F);
    CHECK(average_direct_power > 0.80F && average_direct_power < 1.20F);
    CHECK(average_delayed_power > 0.80F && average_delayed_power < 1.20F);
    CHECK(direct_i_power * inverse_count > 0.35F && direct_i_power * inverse_count < 0.65F);
    CHECK(direct_q_power * inverse_count > 0.35F && direct_q_power * inverse_count < 0.65F);
    CHECK(normalized_fourth_moment > 1.55F && normalized_fourth_moment < 2.45F);
    CHECK(normalized_path_cross < 0.20F);
    CHECK(normalized_lag_cross > 0.20F && normalized_lag_cross < 0.75F);
}

} // namespace

namespace modem_test
{

void test_phase5_receiver_footprint() noexcept
{
    //: the shipped adaptive receiver must not carry the compile-time
    // gated CirEqualizerState. Before the gate sizeof(BodyAdaptiveReceiver)
    // measured 56000 bytes on this host (GCC, 64-bit); removing the ~14 KiB
    // CIR-exclusive state (channel, anchors, committed history, and the two
    // outage-recovery polyphase problems) drops it well below 46 KiB. The
    // always-present PreambleFitWorkspace keeps the receiver above 20 KiB. The
    // upper bound catches a regression that re-admits the gated state into the
    // shipped build.
#if !M110_BODY_RECEIVER_CIR_ENGINE
    CHECK(sizeof(modem::m110a::BodyAdaptiveReceiver) < 46U * 1024U);
#else
    //: host builds compile the runtime-selectable CIR engine in
    // (~14 KiB of CirEqualizerState); the embedded profiles do not.
    CHECK(sizeof(modem::m110a::BodyAdaptiveReceiver) < 64U * 1024U);
#endif
    CHECK(sizeof(modem::m110a::BodyAdaptiveReceiver) > 20U * 1024U);
}

void test_phase6_engine_selection() noexcept
{
    //: the body data-symbol equalizer engine is a runtime
    // selection. The adaptive default must be untouched by the seam (a
    // receiver that never selects an engine and one that selects adaptive
    // explicitly produce bit-identical output), the CIR engine must be
    // selectable exactly when compiled in, and a receiver that carried the
    // CIR engine through training must return to a bit-identical adaptive
    // definition after re-selection + configure (no state leakage through the
    // shared preamble-fit workspace).
    CHECK(modem::m110a::body_receiver_engine_available(modem::m110a::BodyDataEqualizer::adaptive));
    CHECK(modem::m110a::body_receiver_engine_available(modem::m110a::BodyDataEqualizer::cir_mmse) == (M110_BODY_RECEIVER_CIR_ENGINE != 0));

    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 13U) + 1U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());
    // A T/2 stream with a two-path channel: the cursor (odd) samples carry the
    // symbol plus a 4-symbol echo, the even samples the half-symbol mean, so
    // both the adaptive and the CIR engine have a dispersive but exactly
    // representable channel to work on.
    static std::array<modem::common::IQSample, 5760> half_symbols{};

    for (std::size_t symbol = 0U; symbol < clean.size(); ++symbol)
    {
        const auto echo = symbol < 4U ? modem::common::IQSample{} : clean[symbol - 4U];
        const auto previous = symbol == 0U ? modem::common::IQSample{} : clean[symbol - 1U];
        const auto previous_echo = symbol < 5U ? modem::common::IQSample{} : clean[symbol - 5U];
        const auto cursor = 0.8F * clean[symbol] + modem::common::IQSample{0.30F, -0.25F} * echo;
        const auto before = 0.8F * previous + modem::common::IQSample{0.30F, -0.25F} * previous_echo;
        half_symbols[symbol * 2U + 1U] = cursor;
        half_symbols[symbol * 2U] = 0.5F * (cursor + before);
    }

    modem_test::DeterministicRng noise{0x616110BULL};
    modem_test::add_awgn(half_symbols, 0.01F, noise);
    std::array<modem::common::IQSample, 2880> symbol_spaced{};

    for (std::size_t symbol = 0U; symbol < symbol_spaced.size(); ++symbol)
    {
        symbol_spaced[symbol] = half_symbols[symbol * 2U + 1U];
    }

    const auto acquisition = modem::m110a::acquire_body_preamble(symbol_spaced, {2400.0F, 0.55F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    const auto train_and_equalize = [&](modem::m110a::BodyAdaptiveReceiver& receiver, std::span<modem::common::IQSample> equalized) noexcept -> std::size_t
    {
        CHECK(receiver.configure_fractionally_spaced(24U, 8U, 0.10F, 0.02F, 0.0002F, 12U).is_ok());
        CHECK(receiver.train_preamble_fractional(std::span<const modem::common::IQSample>{half_symbols}.first(2880U), preamble_tribits, acquisition.value()).is_ok());
        CHECK(receiver.equalize_block_fractional(std::span<const modem::common::IQSample>{half_symbols}.subspan(2880U), plan, equalized).is_ok());
        std::size_t symbol_errors{};

        for (std::size_t index = 0U; index < equalized.size(); ++index)
        {
            symbol_errors += modem::m110a::psk8_hard_demapper(equalized[index]) == body_tribits[index] ? 0U : 1U;
        }

        return symbol_errors;
    };
    const auto identical = [](std::span<const modem::common::IQSample> lhs, std::span<const modem::common::IQSample> rhs) noexcept
    {
        bool same = lhs.size() == rhs.size();

        for (std::size_t index = 0U; same && index < lhs.size(); ++index)
        {
            same = lhs[index] == rhs[index];
        }

        return same;
    };

    // 1. Default (never selected) versus explicit adaptive: bit-identical.
    static std::array<modem::common::IQSample, 1440> equalized_default{};
    static std::array<modem::common::IQSample, 1440> equalized_adaptive{};
    modem::m110a::BodyAdaptiveReceiver default_receiver;
    CHECK(default_receiver.data_equalizer() == modem::m110a::BodyDataEqualizer::adaptive);
    const auto default_errors = train_and_equalize(default_receiver, equalized_default);
    modem::m110a::BodyAdaptiveReceiver adaptive_receiver;
    CHECK(adaptive_receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::adaptive).is_ok());
    CHECK(train_and_equalize(adaptive_receiver, equalized_adaptive) == default_errors);
    CHECK(identical(equalized_default, equalized_adaptive));
    CHECK(default_errors <= 8U);

#if M110_BODY_RECEIVER_CIR_ENGINE
    // 2. The CIR engine is selectable, seeds from the preamble, and equalizes
    //    the dispersive block cleanly through its own block walk.
    static std::array<modem::common::IQSample, 1440> equalized_cir{};
    modem::m110a::BodyAdaptiveReceiver cir_receiver;
    CHECK(cir_receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::cir_mmse).is_ok());
    CHECK(cir_receiver.data_equalizer() == modem::m110a::BodyDataEqualizer::cir_mmse);
    const auto cir_errors = train_and_equalize(cir_receiver, equalized_cir);
    CHECK(cir_errors <= 8U);
    CHECK(!identical(equalized_cir, equalized_default));

    // 3. Selecting the CIR engine, training (which seeds mCirState and
    //    rewrites the shared support precursor), then re-selecting adaptive
    //    and reconfiguring must reproduce the adaptive definition exactly.
    static std::array<modem::common::IQSample, 1440> equalized_returned{};
    CHECK(cir_receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::adaptive).is_ok());
    CHECK(train_and_equalize(cir_receiver, equalized_returned) == default_errors);
    CHECK(identical(equalized_returned, equalized_default));
#else
    modem::m110a::BodyAdaptiveReceiver unavailable_receiver;
    CHECK(unavailable_receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::cir_mmse).code == modem::common::StatusCode::unavailable);
    CHECK(unavailable_receiver.data_equalizer() == modem::m110a::BodyDataEqualizer::adaptive);
#endif
}

void test_phase5_frequency_race_gating() noexcept
{
    //: the acquisition-first gate must skip the frequency race when the
    // acquisition-trained residual is already at the clamped noise floor (an
    // ideal channel) and escalate when the residual is elevated. Both paths
    // must decode the body: the escalated path reproduces the ungated race, and
    // the skipped path is outcome-identical to it because no hypothesis can
    // score below the floor and the strict-minimum tie-break favors acquisition.
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 7U) + 5U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());

    const auto decode_and_count = [&](modem::common::IQSampleSpan source, bool expect_escalated, std::size_t error_limit) noexcept
    {
        const auto acquisition = modem::m110a::acquire_body_preamble(source, {2400.0F, 0.55F, 40.0F, 1U});
        CHECK(acquisition);

        if (!acquisition)
        {
            return;
        }

        modem::m110a::BodyAdaptiveReceiver receiver;
        CHECK(receiver.configure(17U, 0.08F, 0.02F, 0.0002F).is_ok());
        CHECK(receiver.train_preamble(source.first(1440U), preamble_tribits, acquisition.value()).is_ok());
        CHECK(receiver.last_preamble_race_escalated() == expect_escalated);
        std::array<modem::common::IQSample, 1440> equalized{};
        CHECK(receiver.equalize_block(source.subspan(1440U), plan, equalized).is_ok());
        std::size_t symbol_errors{};

        for (std::size_t index = 0U; index < equalized.size(); ++index)
        {
            symbol_errors += modem::m110a::psk8_hard_demapper(equalized[index]) == body_tribits[index] ? 0U : 1U;
        }

        CHECK(symbol_errors <= error_limit);
    };

    // Ideal channel: no dispersion, no noise. The acquisition residual reaches
    // the floor, the race is skipped, and the body decodes exactly.
    decode_and_count(clean, false, 0U);

    // Elevated-residual channel: a dispersive two-path echo plus AWGN lifts the
    // acquisition residual well above the floor (measured ~0.027), so the gate
    // escalates to the full race, which still recovers the body (measured 4
    // symbol errors; the generous bound absorbs -O0/-O3 float variation).
    static std::array<modem::common::IQSample, 2880> received{};

    for (std::size_t index = 0U; index < clean.size(); ++index)
    {
        const auto delayed = index < 5U ? modem::common::IQSample{} : clean[index - 5U];
        received[index] = 0.75F * clean[index] + modem::common::IQSample{0.40F, 0.20F} * delayed;
    }

    modem_test::DeterministicRng noise{0x57110B8ULL};
    modem_test::add_awgn(received, 0.09F, noise);
    decode_and_count(received, true, 40U);
}

void test_phase6_escalation_quota_invariance() noexcept
{
    //: the resumable escalation must be a pure yield-placement knob - the
    // trained receiver definition (equalizer taps, feedback register, carrier loop,
    // selected frequency, escalation flag) and the decoded block must be
    // bit-identical no matter how the training is fragmented across step() calls.
    // The batch path drives step() with an unbounded quota; a streaming driver
    // drives it with a small quota per callback. This asserts they agree exactly on
    // an input that provably escalates (refine + candidate race + winner select).
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 7U) + 5U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());

    // Dispersive two-path echo plus AWGN lifts the acquisition residual above the
    // skip floor, forcing the full frequency race.
    static std::array<modem::common::IQSample, 2880> received{};

    for (std::size_t index = 0U; index < clean.size(); ++index)
    {
        const auto delayed = index < 5U ? modem::common::IQSample{} : clean[index - 5U];
        received[index] = 0.75F * clean[index] + modem::common::IQSample{0.40F, 0.20F} * delayed;
    }

    modem_test::DeterministicRng noise{0x57110B8ULL};
    modem_test::add_awgn(received, 0.09F, noise);

    const auto acquisition = modem::m110a::acquire_body_preamble(received, {2400.0F, 0.55F, 40.0F, 1U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    const auto preamble = modem::common::IQSampleSpan{received}.first(1440U);
    const auto body = modem::common::IQSampleSpan{received}.subspan(1440U);

    // Reference: the batch path (unbounded quota, single step()). Snapshot the
    // trained receiver definition BEFORE equalize_block (which mutates the
    // equalizer/carrier on the data symbols).
    modem::m110a::BodyAdaptiveReceiver reference;
    CHECK(reference.configure(17U, 0.08F, 0.02F, 0.0002F).is_ok());
    CHECK(reference.train_preamble(preamble, preamble_tribits, acquisition.value()).is_ok());
    CHECK(reference.last_preamble_race_escalated());

    const auto reference_selected = reference.selected_training_frequency_radians();
    const auto reference_carrier_phase = reference.carrier_tracker().phase_radians();
    const auto reference_carrier_frequency = reference.carrier_tracker().frequency_radians_per_symbol();
    std::array<modem::common::IQSample, modem::m110a::ProbeDfe::maximum_feedforward_taps> reference_feedforward{};
    std::array<modem::common::IQSample, modem::m110a::ProbeDfe::maximum_feedback_taps> reference_feedback{};
    const auto reference_feedforward_span = reference.equalizer().feedforward_coefficients();
    const auto reference_feedback_span = reference.equalizer().feedback_coefficients();
    std::copy(reference_feedforward_span.begin(), reference_feedforward_span.end(), reference_feedforward.begin());
    std::copy(reference_feedback_span.begin(), reference_feedback_span.end(), reference_feedback.begin());
    const auto reference_feedforward_taps = reference_feedforward_span.size();
    const auto reference_feedback_taps = reference_feedback_span.size();

    std::array<modem::common::IQSample, 1440> reference_equalized{};
    CHECK(reference.equalize_block(body, plan, reference_equalized).is_ok());

    // Fragmented: drive the resumable machine directly with a bounded quota per
    // step, including the maximal step(1) fragmentation. Every field must match the
    // batch reference bit-for-bit.
    for (const auto quota : {std::size_t{1U}, std::size_t{7U}, std::size_t{64U}, std::size_t{257U}})
    {
        modem::m110a::BodyAdaptiveReceiver fragmented;
        CHECK(fragmented.configure(17U, 0.08F, 0.02F, 0.0002F).is_ok());
        CHECK(fragmented.begin_preamble_training(preamble, 1U, preamble_tribits, acquisition.value()).is_ok());

        auto outcome = fragmented.step_preamble_training(quota);
        std::size_t guard = 0U;

        while (outcome == modem::m110a::BodyAdaptiveReceiver::PreambleStepOutcome::running && guard < 1000000U)
        {
            outcome = fragmented.step_preamble_training(quota);
            ++guard;
        }

        CHECK(outcome == modem::m110a::BodyAdaptiveReceiver::PreambleStepOutcome::complete);
        CHECK(fragmented.last_preamble_race_escalated() == reference.last_preamble_race_escalated());
        CHECK(fragmented.selected_training_frequency_radians() == reference_selected);
        CHECK(fragmented.carrier_tracker().phase_radians() == reference_carrier_phase);
        CHECK(fragmented.carrier_tracker().frequency_radians_per_symbol() == reference_carrier_frequency);

        const auto fragmented_feedforward = fragmented.equalizer().feedforward_coefficients();
        const auto fragmented_feedback = fragmented.equalizer().feedback_coefficients();
        CHECK(fragmented_feedforward.size() == reference_feedforward_taps);
        CHECK(fragmented_feedback.size() == reference_feedback_taps);

        bool taps_match = fragmented_feedforward.size() == reference_feedforward_taps && fragmented_feedback.size() == reference_feedback_taps;

        for (std::size_t index = 0U; index < fragmented_feedforward.size() && index < reference_feedforward_taps; ++index)
        {
            taps_match = taps_match && fragmented_feedforward[index] == reference_feedforward[index];
        }

        for (std::size_t index = 0U; index < fragmented_feedback.size() && index < reference_feedback_taps; ++index)
        {
            taps_match = taps_match && fragmented_feedback[index] == reference_feedback[index];
        }

        CHECK(taps_match);

        std::array<modem::common::IQSample, 1440> fragmented_equalized{};
        CHECK(fragmented.equalize_block(body, plan, fragmented_equalized).is_ok());
        bool decode_match = true;

        for (std::size_t index = 0U; index < fragmented_equalized.size(); ++index)
        {
            decode_match = decode_match && fragmented_equalized[index] == reference_equalized[index];
        }

        CHECK(decode_match);
    }
}

void test_phase6_escalation_grid_quota_invariance() noexcept
{
    //: the fractionally-spaced (samples_per_symbol == 2) escalation path
    // is the SHIPPED streaming configuration and the only one that reaches the
    // resumable 21-point channel-fit grid (grid_build_rows + advance_search_grid).
    // The sps==1 test above cannot exercise the grid. Here a dispersive, frequency-
    // offset, faded fractional burst forces escalation THROUGH the grid, and we
    // assert the trained receiver definition is bit-identical whether the grid is
    // run whole (batch quota) or fragmented one point at a time (step(1)).
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 11U) + 3U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());

    constexpr std::size_t symbol_count = 2880U;
    static std::array<modem::common::IQSample, symbol_count> clean_symbols{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean_symbols}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean_symbols}.subspan(1440U)).is_ok());

    // Root-raised-cosine shaping at 4x, a fractional timing offset, a carrier
    // frequency offset, a delayed second path (dispersion), and AWGN - the fast-
    // fading long-delay regime the grid exists to recover.
    constexpr std::size_t samples_per_symbol = 4U;
    constexpr std::size_t tap_count = 33U;
    constexpr std::size_t sample_count = symbol_count * samples_per_symbol + tap_count * 2U;
    std::array<float, tap_count> taps{};
    CHECK(modem::common::make_root_raised_cosine_taps(samples_per_symbol, 0.35F, taps).is_ok());

    static std::array<modem::common::IQSample, sample_count> shaped{};
    shaped.fill(modem::common::IQSample{});

    for (std::size_t symbol = 0U; symbol < symbol_count; ++symbol)
    {
        const auto value = clean_symbols[symbol];
        const auto impulse_index = symbol * samples_per_symbol;

        for (std::size_t tap = 0U; tap < taps.size(); ++tap)
        {
            shaped[impulse_index + tap] += taps[tap] * value;
        }
    }

    static std::array<modem::common::IQSample, sample_count> impaired{};
    impaired.fill(modem::common::IQSample{});
    constexpr float frequency_offset_hz = 24.0F;
    constexpr float sample_rate_hz = 2400.0F * as_real(samples_per_symbol);
    constexpr float radians_per_sample = 2.0F * 3.14159265358979323846F * frequency_offset_hz / sample_rate_hz;
    constexpr float fractional_delay = 0.37F;
    constexpr std::size_t echo_samples = 3U * samples_per_symbol;

    for (std::size_t index = 1U; index + 1U < sample_count; ++index)
    {
        const auto source_position = as_real(index) - fractional_delay;

        if (source_position < 0.0F)
        {
            continue;
        }

        const auto lower = floor_to<std::size_t>(source_position);

        if (lower + 1U >= sample_count)
        {
            continue;
        }

        const auto fraction = source_position - as_real(lower);
        const auto direct = shaped[lower] + fraction * (shaped[lower + 1U] - shaped[lower]);
        const auto echo = index >= echo_samples ? shaped[index - echo_samples] : modem::common::IQSample{};
        impaired[index] = (0.75F * direct + modem::common::IQSample{0.45F, 0.25F} * echo) * std::polar(1.0F, radians_per_sample * as_real(index));
    }

    modem_test::DeterministicRng noise{0x6110C71DULL};
    modem_test::add_awgn(impaired, 0.05F, noise);

    static std::array<modem::common::IQSample, sample_count> filtered{};
    static std::array<modem::common::IQSample, symbol_count> recovered_symbols{};
    static std::array<modem::common::IQSample, symbol_count * 2U> recovered_half_symbols{};
    const modem::common::TimingRecoveryConfig timing_config{samples_per_symbol, tap_count - 1U, 96U, 0.08F, 0.20F};
    const auto timing = modem::common::matched_filter_and_recover_timing(impaired, taps, timing_config, filtered, recovered_symbols, recovered_half_symbols);
    CHECK(timing);

    if (!timing || timing.value().symbols_written < symbol_count)
    {
        return;
    }

    const auto acquisition = modem::m110a::acquire_body_preamble(recovered_symbols, {2400.0F, 0.55F, 60.0F, 8U});
    CHECK(acquisition);

    if (!acquisition)
    {
        return;
    }

    const auto half_preamble = modem::common::IQSampleSpan{recovered_half_symbols}.first(1440U * 2U);
    const auto expected = modem::common::BitSpan{preamble_tribits};

    const auto configure = [](modem::m110a::BodyAdaptiveReceiver& receiver) noexcept
    {
        return receiver.configure_fractionally_spaced(modem::m110a::body_receiver_feedforward_taps, modem::m110a::body_receiver_feedback_taps,
                                                      modem::m110a::body_receiver_equalizer_step_for(modem::common::DataRate::bps600), modem::m110a::body_receiver_carrier_proportional_gain,
                                                      modem::m110a::body_receiver_carrier_integral_gain);
    };

    // Reference: batch (whole grid in one step).
    modem::m110a::BodyAdaptiveReceiver reference;
    CHECK(configure(reference).is_ok());
    CHECK(reference.train_preamble_fractional(half_preamble, expected, acquisition.value()).is_ok());
    // The whole point of this test: the grid must have run. If the channel above
    // ever stops escalating, this guard fails loudly rather than passing vacuously.
    CHECK(reference.last_preamble_race_escalated());

    const auto reference_selected = reference.selected_training_frequency_radians();
    const auto reference_carrier_phase = reference.carrier_tracker().phase_radians();
    const auto reference_carrier_frequency = reference.carrier_tracker().frequency_radians_per_symbol();
    std::array<modem::common::IQSample, modem::m110a::ProbeDfe::maximum_feedforward_taps> reference_feedforward{};
    std::array<modem::common::IQSample, modem::m110a::ProbeDfe::maximum_feedback_taps> reference_feedback{};
    const auto reference_feedforward_span = reference.equalizer().feedforward_coefficients();
    const auto reference_feedback_span = reference.equalizer().feedback_coefficients();
    std::copy(reference_feedforward_span.begin(), reference_feedforward_span.end(), reference_feedforward.begin());
    std::copy(reference_feedback_span.begin(), reference_feedback_span.end(), reference_feedback.begin());
    const auto reference_feedforward_taps = reference_feedforward_span.size();
    const auto reference_feedback_taps = reference_feedback_span.size();

    for (const auto quota : {std::size_t{1U}, std::size_t{7U}, std::size_t{20U}, std::size_t{64U}})
    {
        modem::m110a::BodyAdaptiveReceiver fragmented;
        CHECK(configure(fragmented).is_ok());
        CHECK(fragmented.begin_preamble_training(half_preamble, 2U, expected, acquisition.value()).is_ok());

        auto outcome = fragmented.step_preamble_training(quota);
        std::size_t guard = 0U;

        while (outcome == modem::m110a::BodyAdaptiveReceiver::PreambleStepOutcome::running && guard < 2000000U)
        {
            outcome = fragmented.step_preamble_training(quota);
            ++guard;
        }

        CHECK(outcome == modem::m110a::BodyAdaptiveReceiver::PreambleStepOutcome::complete);
        CHECK(fragmented.last_preamble_race_escalated());
        CHECK(fragmented.selected_training_frequency_radians() == reference_selected);
        CHECK(fragmented.carrier_tracker().phase_radians() == reference_carrier_phase);
        CHECK(fragmented.carrier_tracker().frequency_radians_per_symbol() == reference_carrier_frequency);

        const auto fragmented_feedforward = fragmented.equalizer().feedforward_coefficients();
        const auto fragmented_feedback = fragmented.equalizer().feedback_coefficients();
        bool taps_match = fragmented_feedforward.size() == reference_feedforward_taps && fragmented_feedback.size() == reference_feedback_taps;

        for (std::size_t index = 0U; index < fragmented_feedforward.size() && index < reference_feedforward_taps; ++index)
        {
            taps_match = taps_match && fragmented_feedforward[index] == reference_feedforward[index];
        }

        for (std::size_t index = 0U; index < fragmented_feedback.size() && index < reference_feedback_taps; ++index)
        {
            taps_match = taps_match && fragmented_feedback[index] == reference_feedback[index];
        }

        CHECK(taps_match);
    }
}

void test_phase6_turbo_equalizer() noexcept
{
    //: the LMMSE soft-interference-cancelling turbo equalizer
    // and the two primitives it adds. (a) The soft re-interleaver is the
    // exact inverse of the soft deinterleaver; (b) the a-priori-aware
    // demapper reduces to the shipped max-log demapper without priors, its
    // extrinsic is bit-exactly independent of the bit's own a-priori, and a
    // correct prior on one bit can only sharpen the others; (c) on a
    // noiseless static two-path T/2 channel iteration 1 alone decodes a 600S
    // block exactly with every demapper extrinsic of the right sign and a
    // second iteration exits early, with (c1) the probe-row rule and (c2)
    // the seed-frequency arbitration (all three moved to Catch2, in
    // tests/m110a/turbo_equalizer_tests.cpp); (d) on the same channel with
    // noise the fourth iteration is no worse than the first and no worse than the
    // adaptive engine's decode, with re-estimation on and off (probe-only
    // anchors untouched), and the LMMSE gain rises as the priors sharpen;
    // (f) 300S (repetition 2): the combine and the per-copy a-priori split
    // are bit-exact and the loop converges; (g) two blocks: the iteration-1
    // memo across a growing block count is bit-exact against a fresh pass
    // and neither re-estimation setting diverges; (e) argument and workspace
    // validation.

    // (a) soft interleave round trip, 600S (720-bit matrix) and 300L (5760).
    for (const auto mode : {modem::m110a::BodyMode{modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block},
                            modem::m110a::BodyMode{modem::common::DataRate::bps300, modem::common::BodyInterleave::long_block}})
    {
        const modem::common::WaveformConfig config{modem::common::WaveformFamily::serial_tone, mode.data_rate, mode.interleave, modem::common::ChannelSidebandPolicy::detect};
        const auto spec = modem::common::interleaver_for(config);
        CHECK(spec);

        if (!spec)
        {
            continue;
        }

        static std::array<float, 5760> original{};
        static std::array<float, 5760> scratch{};
        static std::array<float, 5760> deinterleaved{};
        static std::array<float, 5760> restored{};
        const auto size = widen<std::size_t>(spec.value().size_bits);
        CHECK(size <= original.size());
        modem_test::DeterministicRng rng{0x5150ULL + size};

        for (std::size_t index = 0U; index < size; ++index)
        {
            original[index] = rng.gaussian() * 7.0F;
        }

        const auto input = std::span<const float>{original}.first(size);
        CHECK(modem::m110a::body_deinterleave_soft(input, scratch, std::span<float>{deinterleaved}.first(size), spec.value()).is_ok());
        CHECK(modem::m110a::body_interleave_soft(std::span<const float>{deinterleaved}.first(size), scratch, std::span<float>{restored}.first(size), spec.value()).is_ok());
        bool identical = true;
        bool permuted = false;

        for (std::size_t index = 0U; index < size; ++index)
        {
            identical = identical && restored[index] == original[index];
            permuted = permuted || deinterleaved[index] != original[index];
        }

        CHECK(identical);
        CHECK(permuted);
    }

    // (b) a-priori-aware demapper versus the shipped max-log demapper.
    {
        modem_test::DeterministicRng rng{0xDE3A99ULL};
        std::size_t sharpened{};

        for (std::size_t trial = 0U; trial < 64U; ++trial)
        {
            const modem::common::IQSample point{rng.gaussian(), rng.gaussian()};

            for (std::uint8_t bits = 1U; bits <= 3U; ++bits)
            {
                std::array<float, 3> reference{};
                std::array<float, 3> zero_apriori{};
                std::array<float, 3> extrinsic{};
                CHECK(modem::m110a::psk8_soft_demapper(point, bits, reference).is_ok());
                CHECK(modem::m110a::psk8_soft_demapper_apriori(point, 1.0F, 1.0F, bits, zero_apriori, extrinsic).is_ok());

                for (std::uint8_t bit = 0U; bit < bits; ++bit)
                {
                    CHECK(close(extrinsic[bit], reference[bit], 1.0e-5F));
                    CHECK((extrinsic[bit] >= 0.0F) == (reference[bit] >= 0.0F));
                }

                // Gain and variance scale the channel term as 1/sigma^2
                // weighting: monotone in the same direction.
                std::array<float, 3> scaled{};
                CHECK(modem::m110a::psk8_soft_demapper_apriori(point, 1.0F, 0.5F, bits, zero_apriori, scaled).is_ok());

                for (std::uint8_t bit = 0U; bit < bits; ++bit)
                {
                    CHECK(close(scaled[bit], 2.0F * reference[bit], 1.0e-4F));
                }
            }

            // A strong CORRECT prior on one bit of a noisy 8-PSK point, each
            // of the three bits in turn: that bit's own extrinsic is untouched
            // (exclusion form) and the other bits' extrinsics can only grow
            // in magnitude.
            const auto value = low_bits<3>(rng.next_u64());
            auto tribit = modem::m110a::modified_gray_decode(value, 3U);
            const auto noisy = modem::m110a::psk8_symbol(tribit) + modem::common::IQSample{0.15F * rng.gaussian(), 0.15F * rng.gaussian()};
            std::array<float, 3> base{};
            std::array<float, 3> zero_apriori{};
            CHECK(modem::m110a::psk8_soft_demapper_apriori(noisy, 1.0F, 0.2F, 3U, zero_apriori, base).is_ok());

            for (std::uint8_t probed = 0U; probed < 3U; ++probed)
            {
                std::array<float, 3> with_prior{};
                std::array<float, 3> prior{};
                prior[probed] = ((value >> (2U - probed)) & 1U) != 0U ? -40.0F : 40.0F;
                CHECK(modem::m110a::psk8_soft_demapper_apriori(noisy, 1.0F, 0.2F, 3U, prior, with_prior).is_ok());
                CHECK(with_prior[probed] == base[probed]);

                for (std::uint8_t bit = 0U; bit < 3U; ++bit)
                {
                    if (bit == probed)
                    {
                        continue;
                    }

                    CHECK(std::fabs(with_prior[bit]) >= std::fabs(base[bit]) - 1.0e-4F);
                    CHECK((with_prior[bit] >= 0.0F) == (base[bit] >= 0.0F) || std::fabs(base[bit]) < 1.0e-3F);
                    sharpened += std::fabs(with_prior[bit]) > std::fabs(base[bit]) + 1.0e-4F ? 1U : 0U;
                }
            }
        }

        CHECK(sharpened > 0U);
        std::array<float, 3> extrinsic{};
        std::array<float, 3> apriori{};
        CHECK(modem::m110a::psk8_soft_demapper_apriori({}, 1.0F, 1.0F, 0U, apriori, extrinsic).code == modem::common::StatusCode::invalid_argument);
        CHECK(modem::m110a::psk8_soft_demapper_apriori({}, 1.0F, 1.0F, 4U, apriori, extrinsic).code == modem::common::StatusCode::invalid_argument);
        CHECK(modem::m110a::psk8_soft_demapper_apriori({}, 1.0F, 0.0F, 3U, apriori, extrinsic).code == modem::common::StatusCode::invalid_argument);
        CHECK(modem::m110a::psk8_soft_demapper_apriori({}, 1.0F, 1.0F, 3U, std::span<const float>{apriori}.first(2U), extrinsic).code == modem::common::StatusCode::invalid_argument);
    }

#if M110_BODY_RECEIVER_CIR_ENGINE
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    const auto plan_300_result = modem::m110a::body_block_plan({modem::common::DataRate::bps300, modem::common::BodyInterleave::short_block});
    CHECK(plan_result && plan_300_result);

    if (!plan_result || !plan_300_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    const auto plan_300 = plan_300_result.value();
    // Both short-interleave plans frame 1440 transmitted symbols per block
    // (720 data symbols at one bit each behind 20-symbol probes): 600S
    // carries 360 information bits at repetition 1, 300S 180 at repetition
    // 2, so the rep-2 combine and a-priori split are exercised on the same
    // stream geometry. The fixture holds up to two blocks behind the
    // 1440-symbol preamble.
    constexpr std::size_t preamble_symbols = 1440U;
    constexpr std::size_t block_symbols = 1440U;
    constexpr std::size_t fixture_blocks_max = 2U;
    CHECK(plan.transmitted_symbols == block_symbols && plan_300.transmitted_symbols == block_symbols && plan.coded_bits == 720U && plan_300.coded_bits == 720U);
    CHECK(plan.information_bits == 360U && plan.fec_pair_repetitions == 1U && plan_300.information_bits == 180U && plan_300.fec_pair_repetitions == 2U);
    static std::array<std::uint8_t, 720> information{};
    static std::array<std::uint8_t, 720> coded{};
    static std::array<std::uint8_t, 720> matrix{};
    static std::array<std::uint8_t, 720> block_interleaved{};
    static std::array<std::uint8_t, 1440> interleaved{};
    static std::array<std::uint8_t, 2880> body_tribits{};
    static std::array<std::uint8_t, 1440> preamble_tribits{};
    static std::array<modem::common::IQSample, 4320> clean{};
    static std::array<modem::common::IQSample, 8640> half_symbols{};
    static std::array<modem::common::IQSample, 4320> symbol_spaced{};
    modem::m110a::BodyBlockPlan stream_plan = plan;
    std::size_t stream_blocks = 1U;
    // Preamble acquisition of the stream before its noise is added: the
    // engine under test is the equalizer, and the noisiest fixtures sit
    // past the acquisition search's own limit (a separate test's concern).
    modem::m110a::BodyAcquisition stream_acquisition{};
    bool stream_acquired{};
    // (h) frames the EOM into the payload at this information bit (and the
    // zero flush and padding a transmitter emits after it) when it lies
    // within the stream; the burst-decoder section sets it, every other
    // fixture leaves it past the stream.
    std::size_t fixture_eom_bit = std::numeric_limits<std::size_t>::max();

    // The same static two-path T/2 channel test_phase6_engine_selection uses
    // (the cursor samples carry the symbol plus a 4-symbol echo, the even
    // samples the half-symbol mean) under a random payload encoded as one
    // continuous FEC stream across the blocks, as the transmitter emits it.
    const auto build_samples = [&](const modem::m110a::BodyBlockPlan& build_plan, std::size_t blocks, float sigma, std::uint64_t seed) noexcept
    {
        stream_plan = build_plan;
        stream_blocks = blocks;
        const auto information_bits = build_plan.information_bits;
        modem_test::DeterministicRng payload{0x5A4D00ULL + seed};

        for (std::size_t index = 0U; index < blocks * information_bits; ++index)
        {
            information[index] = low_bits<1>(payload.next_u64());
        }

        for (std::size_t index = fixture_eom_bit; index < blocks * information_bits; ++index)
        {
            const auto eom_index = index - fixture_eom_bit;
            information[index] = eom_index < modem::m110a::body_eom_bits ? low_bits<1>(modem::m110a::body_eom_word >> (modem::m110a::body_eom_bits - eom_index - 1U)) : 0U;
        }

        modem::m110a::BodyEncodeState state{};

        for (std::size_t block = 0U; block < blocks; ++block)
        {
            CHECK(modem::m110a::encode_body_block(std::span<const std::uint8_t>{information}.subspan(block * information_bits, information_bits), build_plan, {coded, matrix, block_interleaved},
                                                  std::span<std::uint8_t>{body_tribits}.subspan(block * block_symbols, block_symbols), state)
                      .is_ok());

            for (std::size_t index = 0U; index < block_interleaved.size(); ++index)
            {
                interleaved[block * block_interleaved.size() + index] = block_interleaved[index];
            }
        }

        CHECK(modem::m110a::generate_body_preamble(build_plan.mode, preamble_tribits).is_ok());
        const auto total = preamble_symbols + blocks * block_symbols;
        CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(preamble_symbols)).is_ok());
        CHECK(modem::m110a::body_tribits_to_iq(std::span<const std::uint8_t>{body_tribits}.first(blocks * block_symbols),
                                               std::span<modem::common::IQSample>{clean}.subspan(preamble_symbols, blocks * block_symbols))
                  .is_ok());
        half_symbols.fill(modem::common::IQSample{});
        symbol_spaced.fill(modem::common::IQSample{});

        for (std::size_t symbol = 0U; symbol < total; ++symbol)
        {
            const auto echo = symbol < 4U ? modem::common::IQSample{} : clean[symbol - 4U];
            const auto previous = symbol == 0U ? modem::common::IQSample{} : clean[symbol - 1U];
            const auto previous_echo = symbol < 5U ? modem::common::IQSample{} : clean[symbol - 5U];
            const auto cursor = 0.8F * clean[symbol] + modem::common::IQSample{0.30F, -0.25F} * echo;
            const auto before = 0.8F * previous + modem::common::IQSample{0.30F, -0.25F} * previous_echo;
            half_symbols[symbol * 2U + 1U] = cursor;
            half_symbols[symbol * 2U] = 0.5F * (cursor + before);
        }

        if (sigma > 0.0F)
        {
            // Band-limited noise, as the matched-filtered T/2 stream carries
            // it: white noise shaped by the unit-energy T/2 root-raised-cosine
            // (rolloff 0.25), whose autocorrelation is the raised cosine the
            // engine's noise model assumes. White T/2 noise would mismatch
            // that model and penalize the LMMSE solve for a test artefact.
            modem_test::DeterministicRng noise{seed};
            static std::array<float, 33> shaping{};
            CHECK(modem::common::make_root_raised_cosine_taps(2U, 0.25F, shaping).is_ok());
            static std::array<modem::common::IQSample, 8640U + 32U> white{};
            const auto samples = total * 2U;

            for (std::size_t index = 0U; index < samples + 32U; ++index)
            {
                white[index] = modem::common::IQSample{sigma * noise.gaussian(), sigma * noise.gaussian()};
            }

            for (std::size_t index = 0U; index < samples; ++index)
            {
                modem::common::IQSample shaped{};

                for (std::size_t tap = 0U; tap < shaping.size(); ++tap)
                {
                    shaped += shaping[tap] * white[index + 32U - tap];
                }

                half_symbols[index] += shaped;
            }
        }

        for (std::size_t symbol = 0U; symbol < total; ++symbol)
        {
            symbol_spaced[symbol] = half_symbols[symbol * 2U + 1U];
        }
    };
    const auto build_stream = [&](const modem::m110a::BodyBlockPlan& build_plan, std::size_t blocks, float sigma, std::uint64_t seed) noexcept
    {
        build_samples(build_plan, blocks, 0.0F, seed);
        const auto acquisition =
            modem::m110a::acquire_body_preamble(std::span<const modem::common::IQSample>{symbol_spaced}.first(preamble_symbols + blocks * block_symbols), {2400.0F, 0.35F, 40.0F, 1U});
        CHECK(acquisition);
        stream_acquired = acquisition.has_value();
        stream_acquisition = stream_acquired ? acquisition.value() : modem::m110a::BodyAcquisition{};

        if (sigma > 0.0F)
        {
            build_samples(build_plan, blocks, sigma, seed);
        }
    };
    const auto count_bit_errors = [&](std::span<const std::uint8_t> bits) noexcept
    {
        std::size_t errors{};

        for (std::size_t index = 0U; index < stream_blocks * stream_plan.information_bits; ++index)
        {
            errors += bits[index] == information[index] ? 0U : 1U;
        }

        return errors;
    };
    // The adaptive engine's decode of the same (single-block) stream.
    const auto adaptive_bit_errors = [&]() noexcept -> std::size_t
    {
        if (!stream_acquired)
        {
            return stream_plan.information_bits;
        }

        modem::m110a::BodyAdaptiveReceiver adaptive;
        CHECK(adaptive.configure_fractionally_spaced(24U, 8U, 0.10F, 0.02F, 0.0002F, 12U).is_ok());
        CHECK(adaptive.train_preamble_fractional(std::span<const modem::common::IQSample>{half_symbols}.first(2U * preamble_symbols), preamble_tribits, stream_acquisition).is_ok());
        static std::array<modem::common::IQSample, 1440> adaptive_equalized{};
        CHECK(adaptive.equalize_block_fractional(std::span<const modem::common::IQSample>{half_symbols}.subspan(2U * preamble_symbols, 2U * block_symbols), stream_plan, adaptive_equalized).is_ok());
        static std::array<float, 720> interleaved_soft{};
        static std::array<float, 720> soft_matrix{};
        static std::array<float, 720> coded_soft{};
        static std::array<float, 720> rate_half_soft{};
        static std::array<std::uint8_t, 360U * 64U> survivors{};
        std::array<std::uint8_t, 360> block_bits{};
        CHECK(modem::m110a::decode_body_block(adaptive_equalized, stream_plan, {interleaved_soft, soft_matrix, coded_soft, rate_half_soft, survivors},
                                              std::span<std::uint8_t>{block_bits}.first(stream_plan.information_bits))
                  .is_ok());
        return count_bit_errors(block_bits);
    };

    // Workspace sized for two 600S blocks (the 300S block needs less).
    static std::array<float, 1440> apriori_bits{};
    static std::array<float, 1440> demapper_extrinsic{};
    static std::array<float, 1440> coded_extrinsic{};
    static std::array<float, 720> coded_apriori{};
    static std::array<float, 720> interleaver_scratch{};
    static std::array<float, 1440> decoder_channel{};
    static std::array<float, 1440> decoder_extrinsic{};
    static std::array<float, 721U * 64U> alpha_scratch{};
    static std::array<std::uint8_t, 720> previous_decoded{};
    static std::array<std::uint8_t, 1440> scramble{};
    static std::array<modem::common::IQSample, 2880> symbol_mean{};
    static std::array<float, 2880> symbol_variance{};
    static std::array<modem::common::IQSample, 73U * modem::common::cir_maximum_taps> anchor_channel{};
    static std::array<modem::m110a::TurboAnchor, 73> anchors{};
    static std::array<std::uint8_t, 720> decoded{};
    static std::array<modem::common::IQSample, 2880> equalized{};
    static modem::m110a::TurboEqualizer engine;
    const modem::m110a::TurboEqualizerWorkspace workspace{apriori_bits,  demapper_extrinsic, coded_extrinsic, coded_apriori, interleaver_scratch, decoder_channel, decoder_extrinsic,
                                                          alpha_scratch, previous_decoded,   scramble,        symbol_mean,   symbol_variance,     anchor_channel,  anchors};
    const auto layout_one = modem::m110a::turbo_equalizer_layout(plan, 1U);
    const auto layout_two = modem::m110a::turbo_equalizer_layout(plan, fixture_blocks_max);
    CHECK(layout_one && layout_two);
    CHECK(layout_one && layout_one.value().anchors_total == 37U && layout_one.value().alpha_floats == 361U * 64U && layout_one.value().coded_total == 720U);
    CHECK(layout_two && layout_two.value().anchors_total == anchors.size() && layout_two.value().alpha_floats == alpha_scratch.size() && layout_two.value().coded_total == 1440U &&
          layout_two.value().symbols_total == 2880U && layout_two.value().information_total == 720U);
    const auto preamble_tail = std::span<const std::uint8_t>{preamble_tribits}.last(64U);

    const auto train_siso = [&](modem::m110a::BodyAdaptiveReceiver& receiver) noexcept -> bool
    {
        if (!stream_acquired)
        {
            return false;
        }

        CHECK(receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::lmmse_siso).is_ok());
        CHECK(receiver.data_equalizer() == modem::m110a::BodyDataEqualizer::lmmse_siso);
        CHECK(receiver.configure_fractionally_spaced(24U, 8U, 0.10F, 0.02F, 0.0002F, 12U).is_ok());
        CHECK(receiver.train_preamble_fractional(std::span<const modem::common::IQSample>{half_symbols}.first(2U * preamble_symbols), preamble_tribits, stream_acquisition).is_ok());
        const auto seed = receiver.cir_channel_seed();
        CHECK(seed.seeded);
        return seed.seeded;
    };
    // configure() is also the memo reset: a re-configured engine is fresh.
    const auto configure_engine = [&](const modem::m110a::BodyAdaptiveReceiver& receiver, modem::m110a::TurboEqualizer& target) noexcept -> bool
    {
        const auto status = target.configure(receiver.cir_channel_seed(), receiver.equalizer().feedforward_taps(), receiver.equalizer().cursor(), stream_plan, stream_blocks, workspace);
        CHECK(status.is_ok());
        return status.is_ok();
    };
    const auto run_turbo = [&](std::size_t blocks, const modem::m110a::TurboEqualizerOptions& options, modem::m110a::TurboEqualizerResult& result) noexcept -> bool
    {
        const auto status = engine.run(half_symbols, preamble_symbols, preamble_tail, blocks, options, decoded, equalized, result);
        CHECK(status.is_ok());
        return status.is_ok();
    };
    // Per-iteration observer trace: against frozen anchors (re-estimation
    // off) the LMMSE gain must rise as the neighbours' a-priori variance
    // falls - the covariance shrinks in the positive-definite order - which
    // is the soft interference cancellation itself (a priors-only demapper
    // leaves the gain where iteration 1 put it). Re-solved anchors carry
    // their own noise estimate, so the gain is not monotone across them.
    struct IterationTrace final : modem::m110a::TurboIterationObserver
    {
        std::array<float, 8> gain{};
        std::array<std::size_t, 8> changed{};
        std::size_t iterations{};

        void on_iteration(const modem::m110a::TurboIterationReport& report) noexcept override
        {
            if (report.iteration >= 1U && report.iteration <= gain.size())
            {
                gain[report.iteration - 1U] = report.mean_symbol_gain;
                changed[report.iteration - 1U] = report.changed_bits;
                iterations = report.iteration;
            }
        }
    };
    static IterationTrace trace{};
    const auto traced_options = [&](std::size_t iterations, bool reestimate) noexcept
    {
        trace = IterationTrace{};
        modem::m110a::TurboEqualizerOptions options{};
        options.iterations = iterations;
        options.reestimate = reestimate;
        options.observer = &trace;
        return options;
    };
    // The margin is small because the seed's noise estimate is held through
    // iteration 1: at the fixture's -2 dB the neighbours'
    // interference is a minor part of the residual covariance next to the
    // honest noise term, so sharper priors move the gain by ~0.01-0.02
    // (measured 0.420 -> 0.438 one block, 0.317 -> 0.323 two blocks).
    const auto gain_rose = [&]() noexcept { return trace.iterations >= 2U && trace.gain[trace.iterations - 1U] > trace.gain[0] + 0.004F; };
    static std::array<modem::m110a::TurboAnchor, 73> anchors_saved{};
    static std::array<modem::common::IQSample, 73U * modem::common::cir_maximum_taps> anchor_channel_saved{};
    const auto save_anchors = [&]() noexcept
    {
        anchors_saved = anchors;
        anchor_channel_saved = anchor_channel;
    };
    const auto anchors_unchanged = [&](std::size_t count) noexcept
    {
        bool same = true;

        for (std::size_t index = 0U; index < count; ++index)
        {
            const auto& a = anchors[index];
            const auto& b = anchors_saved[index];
            same = same && a.position == b.position && a.noise_variance == b.noise_variance && a.noise_effective == b.noise_effective && a.theta_start == b.theta_start && a.frequency == b.frequency &&
                   a.next_frequency == b.next_frequency;
        }

        for (std::size_t index = 0U; index < count * modem::common::cir_maximum_taps; ++index)
        {
            same = same && anchor_channel[index] == anchor_channel_saved[index];
        }

        return same;
    };

    // (c), (c1) and (c2), the noiseless cases, moved to Catch2 (turbo_equalizer_tests.cpp).

    // (d) noisy: iteration 1 (the plain LMMSE against probe-only anchors)
    // leaves bit errors that the turbo loop clears, and the final pass is no
    // worse than the adaptive engine's decode of the same stream. Measured on
    // this host (GCC 14, -O3, band-limited sigma 0.80 = Es/N0 about -2 dB):
    // adaptive 0, iteration 1 = 8, four iterations = 2 (re-estimation on) /
    // 19 (re-estimation off) bit errors of 360 (before the S5 held seed
    // noise: 18 / 2 / 28 - the honest noise term halves the no-prior pass's
    // errors). The two residual errors
    // (bits 112 and 115) are one noise burst at symbols 497-498 that inverts
    // two adjacent channel LLRs the code cannot separate; the adaptive
    // engine's block-long tap memory on a static two-path channel rides it
    // out, so parity within that event (not a win) is the honest expectation
    // here - the turbo engine's design point is the fast-fading channel a
    // 40-symbol anchor memory is built for. Re-estimation off cannot
    // converge on one block's probe-only anchors (their estimation error is
    // what the soft rows shrink) but must stay bounded: the band-limited-only
    // covariance model diverged to 173 here.
    build_stream(plan, 1U, 0.80F, 0x7E5711ULL);
    {
        const auto adaptive_errors = adaptive_bit_errors();
        modem::m110a::BodyAdaptiveReceiver receiver;

        if (train_siso(receiver) && configure_engine(receiver, engine))
        {
            modem::m110a::TurboEqualizerResult result{};
            std::size_t errors_one{};
            std::size_t errors_four{};
            std::size_t errors_four_off{};
            auto options = traced_options(1U, true);

            if (run_turbo(1U, options, result))
            {
                errors_one = count_bit_errors(decoded);
                CHECK(result.iterations_run == 1U && !result.early_exit && trace.iterations == 1U && trace.changed[0] == 360U);
            }

            // Re-estimation off: the memoized iteration 1 plus three SIC
            // passes against the probe-only anchors, which must stay exactly
            // as iteration 1 left them; the loop must not diverge (the
            // LMMSE covariance carries the anchors' estimation error as a
            // white term, without which the cancelled neighbours' error is
            // amplified through the out-of-band near-nullspace).
            save_anchors();
            options = traced_options(4U, false);

            if (run_turbo(1U, options, result))
            {
                errors_four_off = count_bit_errors(decoded);
                CHECK(anchors_unchanged(37U));
                CHECK(result.iterations_run >= 2U && gain_rose());
                CHECK(!result.early_exit || result.changed_bits == 0U);
            }

            options = traced_options(4U, true);

            if (run_turbo(1U, options, result))
            {
                errors_four = count_bit_errors(decoded);
                CHECK(result.iterations_run >= 2U);
                CHECK(!result.early_exit || result.changed_bits == 0U);
                // Re-estimation moved the anchors.
                CHECK(!anchors_unchanged(37U));
            }

            CHECK(errors_one >= 4U);
            CHECK(2U * errors_four <= errors_one);
            CHECK(errors_four <= 2U);
            CHECK(errors_four <= adaptive_errors + 2U);
            CHECK(adaptive_errors <= 2U);
            // Frozen probe-only anchors drift mildly under SIC at this SNR
            // (8 -> 19); the bound is a divergence guard, not a target.
            CHECK(errors_four_off <= 3U * errors_one);
            modem::m110a::TurboEqualizerResult repeat{};
            options = traced_options(1U, true);
            // Fewer iterations requested after the memo was consumed: a fresh
            // iteration-1 pass reproduces the earlier count exactly.
            CHECK(run_turbo(1U, options, repeat) && count_bit_errors(decoded) == errors_one);
        }
    }

    // (f) 300S (repetition 2): the decoder input is the sum of both copies'
    // channel information, each copy's a-priori is the decoder extrinsic plus
    // the OTHER copy's channel information (bit-exactly, against the values
    // iteration 1 produced), the channel-order a-priori is its re-interleave,
    // and the loop converges. Measured (band-limited sigma 1.10, acquisition
    // from the clean stream): iteration 1 = 5, four iterations = 0 bit
    // errors of 180 (S4, tracker seed with the per-anchor noise update:
    // 29 / 0; the S5 held seed noise is what moved the no-prior pass).
    build_stream(plan_300, 1U, 1.10F, 0x3A55ULL);
    {
        modem::m110a::BodyAdaptiveReceiver receiver;

        if (train_siso(receiver) && configure_engine(receiver, engine))
        {
            modem::m110a::TurboEqualizerResult result{};
            std::size_t errors_one{};
            std::size_t errors_four{};
            static std::array<float, 360> channel_one{};
            static std::array<float, 360> extrinsic_one{};
            static std::array<float, 720> coded_one{};
            auto options = traced_options(1U, true);

            if (run_turbo(1U, options, result))
            {
                errors_one = count_bit_errors(decoded);

                for (std::size_t index = 0U; index < 360U; ++index)
                {
                    channel_one[index] = decoder_channel[index];
                    extrinsic_one[index] = decoder_extrinsic[index];
                }

                for (std::size_t index = 0U; index < 720U; ++index)
                {
                    coded_one[index] = coded_extrinsic[index];
                }

                std::size_t combine_mismatch{};

                for (std::size_t index = 0U; index < 180U; ++index)
                {
                    for (std::size_t position = 0U; position < 2U; ++position)
                    {
                        const auto expected = coded_one[index * 4U + position] + coded_one[index * 4U + 2U + position];
                        combine_mismatch += channel_one[2U * index + position] == expected ? 0U : 1U;
                    }
                }

                CHECK(combine_mismatch == 0U);
            }

            // Two iterations: iteration 1 is the memo, its a-priori split is
            // left in coded_apriori / apriori_bits when iteration 2 runs.
            options = traced_options(2U, true);

            if (run_turbo(1U, options, result))
            {
                std::size_t split_mismatch{};
                std::size_t copies_differ{};

                for (std::size_t index = 0U; index < 180U; ++index)
                {
                    for (std::size_t repeat = 0U; repeat < 2U; ++repeat)
                    {
                        for (std::size_t position = 0U; position < 2U; ++position)
                        {
                            const auto coded_index = index * 4U + repeat * 2U + position;
                            const auto decoder_index = 2U * index + position;
                            const auto expected = extrinsic_one[decoder_index] + channel_one[decoder_index] - coded_one[coded_index];
                            split_mismatch += coded_apriori[coded_index] == expected ? 0U : 1U;
                            copies_differ += coded_apriori[coded_index] != extrinsic_one[decoder_index] ? 1U : 0U;
                        }
                    }
                }

                CHECK(split_mismatch == 0U);
                CHECK(copies_differ > 0U);
                const modem::common::WaveformConfig config{modem::common::WaveformFamily::serial_tone, plan_300.mode.data_rate, plan_300.mode.interleave, modem::common::ChannelSidebandPolicy::detect};
                const auto spec = modem::common::interleaver_for(config);
                CHECK(spec);

                if (spec)
                {
                    static std::array<float, 720> expected_apriori{};
                    static std::array<float, 720> scratch{};
                    CHECK(modem::m110a::body_interleave_soft(coded_apriori, scratch, expected_apriori, spec.value()).is_ok());
                    std::size_t interleave_mismatch{};

                    for (std::size_t index = 0U; index < 720U; ++index)
                    {
                        interleave_mismatch += apriori_bits[index] == expected_apriori[index] ? 0U : 1U;
                    }

                    CHECK(interleave_mismatch == 0U);
                }
            }

            options = traced_options(4U, true);

            if (run_turbo(1U, options, result))
            {
                errors_four = count_bit_errors(decoded);
                CHECK(result.iterations_run >= 2U);
            }

            // Measured: iteration 1 = 5, four iterations = 0 (the S4 header
            // above recorded 29 / 0 before the S5 held seed noise).
            CHECK(errors_one >= 2U);
            CHECK(errors_four + 2U <= errors_one);
            CHECK(errors_four <= 2U);
        }
    }

    // (g) two 600S blocks: the iteration-1 memo across a growing block count
    // is bit-exact against a fresh two-block pass, and the loop does not
    // diverge with re-estimation off or on. Measured (band-limited sigma
    // 0.75): iteration 1 = 55, four iterations = 0 (on) / 58 (off) bit
    // errors (84 / 0 / 57 before the S5 held seed noise); the frozen-anchor
    // pass sits within noise of the no-prior pass, so its bound carries a
    // small allowance. Before S5: iteration 1 = 84, four = 0 / 57 bit
    // errors of 720; the band-limited-only covariance model (no white
    // estimation-error term) gave 174 -> 76 (on) / 332 (off).
    build_stream(plan, fixture_blocks_max, 0.75F, 0x1234ULL);
    {
        modem::m110a::BodyAdaptiveReceiver receiver;

        if (train_siso(receiver) && configure_engine(receiver, engine))
        {
            modem::m110a::TurboEqualizerResult result{};
            std::size_t errors_one{};
            std::size_t errors_four{};
            std::size_t errors_four_off{};
            static std::array<modem::common::IQSample, 2880> equalized_fresh{};
            static std::array<float, 1440> demapper_fresh{};
            static std::array<float, 1440> channel_fresh{};
            static std::array<std::uint8_t, 720> decoded_fresh{};
            auto options = traced_options(1U, true);

            if (run_turbo(fixture_blocks_max, options, result))
            {
                errors_one = count_bit_errors(decoded);
                equalized_fresh = equalized;
                demapper_fresh = demapper_extrinsic;
                channel_fresh = decoder_channel;
                decoded_fresh = decoded;
                save_anchors();
            }

            if (configure_engine(receiver, engine) && run_turbo(1U, options, result) && run_turbo(fixture_blocks_max, options, result))
            {
                std::size_t differences{};

                for (std::size_t index = 0U; index < 2880U; ++index)
                {
                    differences += equalized[index] == equalized_fresh[index] ? 0U : 1U;
                }

                for (std::size_t index = 0U; index < 1440U; ++index)
                {
                    differences += demapper_extrinsic[index] == demapper_fresh[index] ? 0U : 1U;
                    differences += decoder_channel[index] == channel_fresh[index] ? 0U : 1U;
                }

                for (std::size_t index = 0U; index < 720U; ++index)
                {
                    differences += decoded[index] == decoded_fresh[index] ? 0U : 1U;
                }

                CHECK(differences == 0U);
                CHECK(anchors_unchanged(73U));
                CHECK(count_bit_errors(decoded) == errors_one);
            }

            options = traced_options(4U, false);

            if (run_turbo(fixture_blocks_max, options, result))
            {
                errors_four_off = count_bit_errors(decoded);
                CHECK(anchors_unchanged(73U));
                CHECK(result.iterations_run >= 2U && gain_rose());
            }

            options = traced_options(4U, true);

            if (run_turbo(fixture_blocks_max, options, result))
            {
                errors_four = count_bit_errors(decoded);
                CHECK(result.iterations_run >= 2U);
            }

            CHECK(errors_one >= 32U);
            CHECK(errors_four + 32U <= errors_one);
            CHECK(errors_four <= 2U);
            CHECK(errors_four_off <= errors_one + 8U);
        }
    }

    // (h): the core burst decoder is the host schedule that
    // m110_rx_decode ran inline, and it must reproduce the engine it wraps
    // bit-exactly. (h1) On the noiseless stream the batch schedule
    // (decode_body_burst_turbo: one search pass, then the final loop from
    // the memo) decodes the same bits and equalized symbols as one direct
    // TurboEqualizer::run of the same options, reports no EOM (a random
    // payload carries none) and packs the whole decode as payload, LSB-first
    // as extract_payload did. (h2) With an EOM framed into block 0 of a
    // two-block stream the search stops at one block, the payload is the
    // bits before the EOM, and the explicit probe()/finish() sequence a
    // streaming host runs equals the batch function; with the EOM in block
    // 1 the search runs to two blocks. (h3) finish() told that the search
    // found nothing bounds the burst by the EOM the final decisions carry
    // and re-runs on that block, bit-exactly against the batch decode of
    // one block, reporting the re-run through the schedule observer; the
    // option turns it off. (h4) The layout reports every span the engine
    // layout implies, and the validation paths return the documented codes.
    {
        static std::array<std::uint8_t, 720> decoded_direct{};
        static std::array<modem::common::IQSample, 2880> equalized_direct{};
        static std::array<std::uint8_t, 720> decoded_batch{};
        static std::array<modem::common::IQSample, 2880> equalized_batch{};
        static std::array<std::uint8_t, 90> octets{};
        static std::array<std::uint8_t, 90> octets_expected{};
        struct ScheduleTrace final : modem::m110a::TurboBurstScheduleObserver
        {
            std::size_t events{};
            modem::m110a::TurboBurstScheduleEvent last_event{};
            std::size_t last_blocks{};
            std::size_t last_available{};
            bool last_eom_found{};

            void on_schedule(const modem::m110a::TurboBurstScheduleReport& report) noexcept override
            {
                ++events;
                last_event = report.event;
                last_blocks = report.blocks;
                last_available = report.available_blocks;
                last_eom_found = report.eom_found;
            }
        };
        static ScheduleTrace schedule{};
        const auto burst_options = [&](std::size_t iterations, bool bounded_rerun) noexcept
        {
            schedule = ScheduleTrace{};
            modem::m110a::TurboBurstOptions options{};
            options.engine.iterations = iterations;
            options.eom_bounded_rerun = bounded_rerun;
            options.schedule_observer = &schedule;
            return options;
        };
        // The whole preamble is handed over (the decoder keeps the newest
        // 64 tribits, the span the direct runs pass); the decoder shares the
        // engine, its workspace and the output arrays with the direct runs.
        const auto configure_decoder = [&](const modem::m110a::BodyAdaptiveReceiver& receiver, modem::m110a::TurboBurstDecoder& target, const modem::m110a::TurboBurstOptions& options) noexcept -> bool
        {
            const modem::m110a::TurboBurstInputs inputs{
                receiver.cir_channel_seed(), receiver.equalizer().feedforward_taps(), receiver.equalizer().cursor(), stream_plan, stream_blocks, preamble_tribits};
            const modem::m110a::TurboBurstStorage storage{workspace, decoded, equalized, &engine};
            const auto status = target.configure(inputs, storage, options);
            CHECK(status.is_ok());
            decoded.fill(0xFFU);
            equalized.fill(modem::common::IQSample{});
            return status.is_ok();
        };
        const auto same_outputs = [](std::span<const std::uint8_t> bits_a, std::span<const std::uint8_t> bits_b, std::span<const modem::common::IQSample> symbols_a,
                                     std::span<const modem::common::IQSample> symbols_b) noexcept
        {
            bool same = bits_a.size() == bits_b.size() && symbols_a.size() == symbols_b.size();

            for (std::size_t index = 0U; same && index < bits_a.size(); ++index)
            {
                same = bits_a[index] == bits_b[index];
            }

            for (std::size_t index = 0U; same && index < symbols_a.size(); ++index)
            {
                same = symbols_a[index] == symbols_b[index];
            }

            return same;
        };
        // rx_decode's extract_payload packing of the decoded bits, by hand.
        const auto packed_reference = [&](std::size_t payload_bits) noexcept -> std::size_t
        {
            const auto count = payload_bits / 8U;

            for (std::size_t index = 0U; index < count; ++index)
            {
                unsigned octet{};

                for (std::size_t bit = 0U; bit < 8U; ++bit)
                {
                    octet |= (decoded[index * 8U + bit] & 1U) << bit;
                }

                octets_expected[index] = narrow<std::uint8_t>(octet);
            }

            return count;
        };
        const auto payload_matches = [&](const modem::m110a::TurboBurstDecoder& target, std::size_t payload_bits) noexcept
        {
            const auto count = packed_reference(payload_bits);
            octets.fill(0U);
            bool same = target.payload_octets() == count && target.copy_payload(0U, std::span<std::uint8_t>{octets}.first(count)).is_ok();

            for (std::size_t index = 0U; same && index < count; ++index)
            {
                same = octets[index] == octets_expected[index];
            }

            return same;
        };
        const auto information_matches = [&](std::span<const std::uint8_t> bits) noexcept
        {
            std::size_t errors{};

            for (std::size_t index = 0U; index < bits.size(); ++index)
            {
                errors += bits[index] == information[index] ? 0U : 1U;
            }

            return errors == 0U;
        };

        // (h1) noiseless one block: one direct run versus the batch schedule.
        build_stream(plan, 1U, 0.0F, 0U);
        {
            modem::m110a::BodyAdaptiveReceiver receiver;

            if (train_siso(receiver) && configure_engine(receiver, engine))
            {
                modem::m110a::TurboEqualizerResult direct{};
                modem::m110a::TurboEqualizerOptions options{};
                options.iterations = 4U;
                bool direct_ok = false;

                if (run_turbo(1U, options, direct))
                {
                    decoded_direct = decoded;
                    equalized_direct = equalized;
                    direct_ok = count_bit_errors(decoded) == 0U;
                    CHECK(direct_ok);
                }

                modem::m110a::TurboBurstDecoder burst;

                if (direct_ok && configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto outcome = modem::m110a::decode_body_burst_turbo(burst, half_symbols, preamble_symbols, 1U);
                    CHECK(outcome);

                    if (outcome)
                    {
                        const auto& result = outcome.value();
                        CHECK(result.blocks == 1U && !result.eom_found && !result.eom_bounded_rerun);
                        CHECK(result.payload_bits == 360U && result.payload_octets == 45U && burst.payload_octets() == 45U);
                        CHECK(result.engine.iterations_run == direct.iterations_run && result.engine.early_exit == direct.early_exit && result.engine.changed_bits == direct.changed_bits);
                        CHECK(result.engine.seed_frequency_used == direct.seed_frequency_used && result.engine.seed_arbitration_score == direct.seed_arbitration_score &&
                              result.engine.seed_arbitration_other == direct.seed_arbitration_other);
                        CHECK(burst.is_finished() && burst.decoded_bits().size() == 360U && burst.equalized_symbols().size() == 1440U);
                        CHECK(same_outputs(burst.decoded_bits(), std::span<const std::uint8_t>{decoded_direct}.first(360U), burst.equalized_symbols(),
                                           std::span<const modem::common::IQSample>{equalized_direct}.first(1440U)));
                        CHECK(schedule.events == 1U && schedule.last_event == modem::m110a::TurboBurstScheduleEvent::search_complete && schedule.last_blocks == 1U && schedule.last_available == 1U &&
                              !schedule.last_eom_found);
                        CHECK(payload_matches(burst, result.payload_bits));
                        // Chunked access at an offset, and the bounds.
                        std::array<std::uint8_t, 5> chunk{};
                        CHECK(burst.copy_payload(40U, chunk).is_ok() && chunk[0] == octets_expected[40] && chunk[4] == octets_expected[44]);
                        CHECK(burst.copy_payload(45U, std::span<std::uint8_t>{chunk}.first(0U)).is_ok());
                        CHECK(burst.copy_payload(45U, std::span<std::uint8_t>{chunk}.first(1U)).code == modem::common::StatusCode::invalid_argument);
                        CHECK(burst.copy_payload(46U, std::span<std::uint8_t>{chunk}.first(0U)).code == modem::common::StatusCode::invalid_argument);
                        CHECK(burst.copy_payload(41U, chunk).code == modem::common::StatusCode::invalid_argument);
                    }
                }
            }
        }

        // (h2) an EOM framed at bit 300 of block 0 of a two-block stream:
        // the search stops at one block; the explicit sequence equals it.
        fixture_eom_bit = 300U;
        build_stream(plan, fixture_blocks_max, 0.0F, 0U);
        {
            modem::m110a::BodyAdaptiveReceiver receiver;

            if (train_siso(receiver))
            {
                modem::m110a::TurboBurstDecoder burst;
                modem::m110a::TurboBurstResult batch{};
                bool batch_ok = false;

                if (configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto outcome = modem::m110a::decode_body_burst_turbo(burst, half_symbols, preamble_symbols, fixture_blocks_max);
                    CHECK(outcome);

                    if (outcome)
                    {
                        batch = outcome.value();
                        batch_ok = true;
                        decoded_batch = decoded;
                        equalized_batch = equalized;
                        CHECK(batch.blocks == 1U && batch.eom_found && batch.eom_first_bit == 300U && batch.eom_bit_errors == 0U && !batch.eom_bounded_rerun);
                        CHECK(batch.payload_bits == 300U && batch.payload_octets == 37U);
                        CHECK(schedule.events == 1U && schedule.last_event == modem::m110a::TurboBurstScheduleEvent::search_complete && schedule.last_blocks == 1U && schedule.last_available == 2U &&
                              schedule.last_eom_found);
                        CHECK(burst.decoded_bits().size() == 360U && information_matches(burst.decoded_bits()));
                        CHECK(payload_matches(burst, batch.payload_bits));
                    }
                }

                if (batch_ok && configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto first = burst.probe(half_symbols, preamble_symbols, 1U);
                    CHECK(first && first.value().blocks == 1U && first.value().eom_found && first.value().eom_first_bit == 300U && first.value().eom_bit_errors == 0U);
                    CHECK(!burst.is_finished() && burst.payload_octets() == 0U && burst.decoded_bits().empty());
                    CHECK(burst.copy_payload(0U, std::span<std::uint8_t>{octets}.first(1U)).code == modem::common::StatusCode::invalid_configuration);
                    const auto sequenced = burst.finish(half_symbols, preamble_symbols, 1U, true);
                    CHECK(sequenced);

                    if (sequenced)
                    {
                        const auto& result = sequenced.value();
                        CHECK(result.blocks == batch.blocks && result.eom_found == batch.eom_found && result.eom_first_bit == batch.eom_first_bit && result.payload_octets == batch.payload_octets &&
                              !result.eom_bounded_rerun);
                        CHECK(result.engine.iterations_run == batch.engine.iterations_run && result.engine.changed_bits == batch.engine.changed_bits &&
                              result.engine.early_exit == batch.engine.early_exit && result.engine.seed_frequency_used == batch.engine.seed_frequency_used);
                        CHECK(same_outputs(burst.decoded_bits(), std::span<const std::uint8_t>{decoded_batch}.first(360U), burst.equalized_symbols(),
                                           std::span<const modem::common::IQSample>{equalized_batch}.first(1440U)));
                        CHECK(schedule.events == 0U);
                        CHECK(payload_matches(burst, result.payload_bits));
                    }
                }

                // (h3) the EOM-bounded re-run: told the search found nothing,
                // finish() over both blocks reads the EOM in block 0 and
                // re-runs on that block, reproducing the one-block decode.
                if (batch_ok && configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto rerun = burst.finish(half_symbols, preamble_symbols, fixture_blocks_max, false);
                    CHECK(rerun);

                    if (rerun)
                    {
                        const auto& result = rerun.value();
                        CHECK(result.eom_bounded_rerun && result.blocks == 1U && result.eom_found && result.eom_first_bit == 300U && result.payload_octets == 37U);
                        CHECK(schedule.events == 1U && schedule.last_event == modem::m110a::TurboBurstScheduleEvent::eom_bounded_rerun && schedule.last_blocks == 1U && schedule.last_available == 2U &&
                              schedule.last_eom_found);
                        CHECK(result.engine.iterations_run == batch.engine.iterations_run && result.engine.changed_bits == batch.engine.changed_bits);
                        CHECK(same_outputs(burst.decoded_bits(), std::span<const std::uint8_t>{decoded_batch}.first(360U), burst.equalized_symbols(),
                                           std::span<const modem::common::IQSample>{equalized_batch}.first(1440U)));
                        CHECK(payload_matches(burst, result.payload_bits));
                    }
                }

                if (batch_ok && configure_decoder(receiver, burst, burst_options(4U, false)))
                {
                    const auto unbounded = burst.finish(half_symbols, preamble_symbols, fixture_blocks_max, false);
                    CHECK(unbounded);

                    if (unbounded)
                    {
                        const auto& result = unbounded.value();
                        CHECK(!result.eom_bounded_rerun && result.blocks == 2U && result.eom_found && result.eom_first_bit == 300U && result.payload_octets == 37U);
                        CHECK(burst.decoded_bits().size() == 720U && burst.equalized_symbols().size() == 2880U && schedule.events == 0U);
                        CHECK(information_matches(burst.decoded_bits()));
                        CHECK(payload_matches(burst, result.payload_bits));
                    }
                }
            }
        }

        // (h2b) the EOM at bit 460 (block 1): the search runs to two blocks.
        fixture_eom_bit = 460U;
        build_stream(plan, fixture_blocks_max, 0.0F, 0U);
        {
            modem::m110a::BodyAdaptiveReceiver receiver;

            if (train_siso(receiver))
            {
                modem::m110a::TurboBurstDecoder burst;
                modem::m110a::TurboBurstResult batch{};
                bool batch_ok = false;

                if (configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto outcome = modem::m110a::decode_body_burst_turbo(burst, half_symbols, preamble_symbols, fixture_blocks_max);
                    CHECK(outcome);

                    if (outcome)
                    {
                        batch = outcome.value();
                        batch_ok = true;
                        decoded_batch = decoded;
                        equalized_batch = equalized;
                        CHECK(batch.blocks == 2U && batch.eom_found && batch.eom_first_bit == 460U && batch.eom_bit_errors == 0U && !batch.eom_bounded_rerun);
                        CHECK(batch.payload_bits == 460U && batch.payload_octets == 57U);
                        CHECK(schedule.events == 1U && schedule.last_event == modem::m110a::TurboBurstScheduleEvent::search_complete && schedule.last_blocks == 2U && schedule.last_available == 2U &&
                              schedule.last_eom_found);
                        CHECK(burst.decoded_bits().size() == 720U && information_matches(burst.decoded_bits()));
                        CHECK(payload_matches(burst, batch.payload_bits));
                    }
                }

                if (batch_ok && configure_decoder(receiver, burst, burst_options(4U, true)))
                {
                    const auto first = burst.probe(half_symbols, preamble_symbols, 1U);
                    CHECK(first && first.value().blocks == 1U && !first.value().eom_found);
                    const auto second = burst.probe(half_symbols, preamble_symbols, 2U);
                    CHECK(second && second.value().blocks == 2U && second.value().eom_found && second.value().eom_first_bit == 460U);
                    const auto sequenced = burst.finish(half_symbols, preamble_symbols, 2U, true);
                    CHECK(sequenced);

                    if (sequenced)
                    {
                        const auto& result = sequenced.value();
                        CHECK(result.blocks == 2U && result.eom_first_bit == 460U && result.payload_octets == 57U && !result.eom_bounded_rerun);
                        CHECK(result.engine.iterations_run == batch.engine.iterations_run && result.engine.changed_bits == batch.engine.changed_bits);
                        CHECK(same_outputs(burst.decoded_bits(), decoded_batch, burst.equalized_symbols(), equalized_batch));
                        CHECK(schedule.events == 0U);
                        CHECK(payload_matches(burst, result.payload_bits));
                    }
                }
            }
        }

        // (h4) layout and validation.
        {
            const auto layout = modem::m110a::turbo_burst_layout(plan, fixture_blocks_max);
            CHECK(layout);

            if (layout)
            {
                const auto& sizes = layout.value();
                CHECK(sizes.engine.blocks == fixture_blocks_max && sizes.engine.anchors_total == 73U);
                CHECK(sizes.apriori_bits == 1440U && sizes.demapper_extrinsic == 1440U && sizes.coded_extrinsic == 1440U);
                CHECK(sizes.coded_apriori == 720U && sizes.interleaver_scratch == 720U);
                CHECK(sizes.decoder_channel == 1440U && sizes.decoder_extrinsic == 1440U && sizes.alpha_scratch == 721U * 64U);
                CHECK(sizes.previous_decoded == 720U && sizes.scramble == 1440U && sizes.symbol_mean == 2880U && sizes.symbol_variance == 2880U);
                CHECK(sizes.anchor_channel == 73U * modem::common::cir_maximum_taps && sizes.anchors == 73U && sizes.decoded == 720U && sizes.equalized == 2880U);
            }

            CHECK(!modem::m110a::turbo_burst_layout(plan, 0U));
            const auto plan_75 = modem::m110a::body_block_plan({modem::common::DataRate::bps75, modem::common::BodyInterleave::short_block});
            CHECK(plan_75 && !modem::m110a::turbo_burst_layout(plan_75.value(), 1U));
            modem::m110a::BodyAdaptiveReceiver receiver;

            if (train_siso(receiver))
            {
                modem::m110a::TurboBurstDecoder fresh;
                CHECK(!fresh.is_configured() && !fresh.is_finished() && fresh.payload_octets() == 0U && fresh.decoded_bits().empty() && fresh.equalized_symbols().empty());
                CHECK(fresh.probe(half_symbols, preamble_symbols, 1U).error().code == modem::common::StatusCode::invalid_configuration);
                CHECK(fresh.finish(half_symbols, preamble_symbols, 1U, false).error().code == modem::common::StatusCode::invalid_configuration);
                CHECK(modem::m110a::decode_body_burst_turbo(fresh, half_symbols, preamble_symbols, 1U).error().code == modem::common::StatusCode::invalid_configuration);
                CHECK(fresh.copy_payload(0U, std::span<std::uint8_t>{octets}.first(1U)).code == modem::common::StatusCode::invalid_configuration);
                const modem::m110a::TurboBurstInputs inputs{receiver.cir_channel_seed(), 24U, 12U, plan, fixture_blocks_max, preamble_tail};
                const modem::m110a::TurboBurstStorage storage{workspace, decoded, equalized, &engine};
                const modem::m110a::TurboBurstOptions options{};
                auto bad_storage = storage;
                bad_storage.engine = nullptr;
                CHECK(fresh.configure(inputs, bad_storage, options).code == modem::common::StatusCode::invalid_argument);
                bad_storage = storage;
                bad_storage.decoded = std::span<std::uint8_t>{decoded}.first(719U);
                CHECK(fresh.configure(inputs, bad_storage, options).code == modem::common::StatusCode::buffer_too_small);
                bad_storage = storage;
                bad_storage.equalized = std::span<modem::common::IQSample>{equalized}.first(2879U);
                CHECK(fresh.configure(inputs, bad_storage, options).code == modem::common::StatusCode::buffer_too_small);
                bad_storage = storage;
                bad_storage.workspace.anchors = std::span<modem::m110a::TurboAnchor>{anchors}.first(72U);
                CHECK(fresh.configure(inputs, bad_storage, options).code == modem::common::StatusCode::buffer_too_small);
                auto bad_options = options;
                bad_options.engine.iterations = 0U;
                CHECK(fresh.configure(inputs, storage, bad_options).code == modem::common::StatusCode::invalid_argument);
                bad_options = options;
                bad_options.eom_maximum_bit_errors = modem::m110a::body_eom_bits + 1U;
                CHECK(fresh.configure(inputs, storage, bad_options).code == modem::common::StatusCode::invalid_argument);
                auto bad_inputs = inputs;
                bad_inputs.seed.seeded = false;
                CHECK(fresh.configure(bad_inputs, storage, options).code == modem::common::StatusCode::invalid_argument);
                bad_inputs = inputs;
                bad_inputs.block_capacity = 0U;
                CHECK(fresh.configure(bad_inputs, storage, options).code == modem::common::StatusCode::invalid_argument);
                bad_inputs = inputs;
                bad_inputs.cursor = 24U;
                CHECK(fresh.configure(bad_inputs, storage, options).code == modem::common::StatusCode::invalid_argument);
                CHECK(!fresh.is_configured());
                CHECK(fresh.configure(inputs, storage, options).is_ok() && fresh.is_configured() && !fresh.is_finished());
                CHECK(fresh.layout().engine.blocks == fixture_blocks_max && fresh.options().eom_maximum_bit_errors == 2U);
                CHECK(fresh.probe(half_symbols, preamble_symbols, 0U).error().code == modem::common::StatusCode::invalid_argument);
                CHECK(fresh.probe(half_symbols, preamble_symbols, 3U).error().code == modem::common::StatusCode::invalid_argument);
                CHECK(fresh.finish(half_symbols, preamble_symbols, 3U, false).error().code == modem::common::StatusCode::invalid_argument);
                CHECK(modem::m110a::decode_body_burst_turbo(fresh, half_symbols, preamble_symbols, 0U).error().code == modem::common::StatusCode::invalid_argument);
                CHECK(modem::m110a::decode_body_burst_turbo(fresh, half_symbols, preamble_symbols, 3U).error().code == modem::common::StatusCode::invalid_argument);
                // The stream must cover the requested blocks (the engine's check).
                CHECK(fresh.probe(std::span<const modem::common::IQSample>{half_symbols}.first(5000U), preamble_symbols, 1U).error().code == modem::common::StatusCode::invalid_argument);
                CHECK(!fresh.is_finished() && fresh.copy_payload(0U, std::span<std::uint8_t>{octets}.first(1U)).code == modem::common::StatusCode::invalid_configuration);
            }
        }

        fixture_eom_bit = std::numeric_limits<std::size_t>::max();
    }

    // (e) validation.
    {
        modem::m110a::BodyAdaptiveReceiver::CirChannelSeed unseeded{};
        modem::m110a::TurboEqualizer fresh_engine;
        modem::m110a::TurboEqualizerResult result{};
        modem::m110a::TurboEqualizerOptions options{};
        CHECK(fresh_engine.run(half_symbols, preamble_symbols, preamble_tail, 1U, options, decoded, equalized, result).code == modem::common::StatusCode::invalid_configuration);
        CHECK(fresh_engine.configure(unseeded, 24U, 12U, plan, 1U, workspace).code == modem::common::StatusCode::invalid_argument);
        unseeded.seeded = true;
        unseeded.noise_variance = 0.05F;
        unseeded.channel[4] = modem::common::IQSample{1.0F, 0.0F};
        CHECK(fresh_engine.configure(unseeded, 24U, 24U, plan, 1U, workspace).code == modem::common::StatusCode::invalid_argument);
        CHECK(fresh_engine.configure(unseeded, 24U, 12U, plan, 0U, workspace).code == modem::common::StatusCode::invalid_argument);
        auto small = workspace;
        small.alpha_scratch = std::span<float>{alpha_scratch}.first(layout_one.value().alpha_floats - 1U);
        CHECK(fresh_engine.configure(unseeded, 24U, 12U, plan, 1U, small).code == modem::common::StatusCode::buffer_too_small);
        small = workspace;
        small.anchors = std::span<modem::m110a::TurboAnchor>{anchors}.first(36U);
        CHECK(fresh_engine.configure(unseeded, 24U, 12U, plan, 1U, small).code == modem::common::StatusCode::buffer_too_small);
        const auto plan_75 = modem::m110a::body_block_plan({modem::common::DataRate::bps75, modem::common::BodyInterleave::short_block});
        CHECK(plan_75 && !modem::m110a::turbo_equalizer_layout(plan_75.value(), 1U));
        CHECK(!modem::m110a::turbo_equalizer_layout(plan, 0U));
        CHECK(fresh_engine.configure(unseeded, 24U, 12U, plan, 1U, workspace).is_ok());
        CHECK(fresh_engine.run(half_symbols, preamble_symbols, preamble_tail, 0U, options, decoded, equalized, result).code == modem::common::StatusCode::invalid_argument);
        CHECK(fresh_engine.run(half_symbols, preamble_symbols, preamble_tail, 2U, options, decoded, equalized, result).code == modem::common::StatusCode::invalid_argument);
        options.iterations = 0U;
        CHECK(fresh_engine.run(half_symbols, preamble_symbols, preamble_tail, 1U, options, decoded, equalized, result).code == modem::common::StatusCode::invalid_argument);
        options.iterations = 1U;
        CHECK(fresh_engine.run(half_symbols, preamble_symbols, preamble_tail, 1U, options, std::span<std::uint8_t>{decoded}.first(359U), equalized, result).code ==
              modem::common::StatusCode::buffer_too_small);
        CHECK(fresh_engine.run(std::span<const modem::common::IQSample>{half_symbols}.first(5000U), preamble_symbols, preamble_tail, 1U, options, decoded, equalized, result).code ==
              modem::common::StatusCode::invalid_argument);
    }

    // The engine enum is selectable exactly when the CIR engine is compiled.
    CHECK(modem::m110a::body_receiver_engine_available(modem::m110a::BodyDataEqualizer::lmmse_siso));
#else
    modem::m110a::BodyAdaptiveReceiver unavailable_receiver;
    CHECK(!modem::m110a::body_receiver_engine_available(modem::m110a::BodyDataEqualizer::lmmse_siso));
    CHECK(unavailable_receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::lmmse_siso).code == modem::common::StatusCode::unavailable);
    CHECK(unavailable_receiver.data_equalizer() == modem::m110a::BodyDataEqualizer::adaptive);
#endif
}

void test_phase6_seed_only_channel_estimate() noexcept
{
    //: the seed-only channel estimate
    // (BodyAdaptiveReceiver::set_seed_channel_estimate). A host-side
    // whole-burst engine consumes the preamble CIR seed the lmmse_siso
    // training produces, but the streaming receiver that feeds it must keep
    // its ADAPTIVE decode byte-identical. So with the adaptive engine and the
    // flag set: (a) cir_channel_seed() must equal, field by field and bit for
    // bit, the seed a lmmse_siso selection produces on the same training
    // samples - on a training that skips the race, on races the acquisition
    // hypothesis wins over later candidates (the memoized-snapshot restore
    // path, which lmmse_siso answers with a literal winner re-run) and on
    // races a later candidate wins; (b) the live tracker, the selected
    // training frequency, the race and the adaptive block walk must be
    // bit-identical to a receiver without the flag, and the reported seed
    // must survive that walk (it is the seed epoch's copy, not live state);
    // (c) the flag is a receiver definition: the long-geometry
    // reconfigure+retrain inherits it, rearm() clears the seed but not the
    // flag, and clearing the flag stops the seed; (d) without the CIR engine
    // compiled in it is unavailable and stays false.
#if M110_BODY_RECEIVER_CIR_ENGINE
    const auto plan_result = modem::m110a::body_block_plan({modem::common::DataRate::bps600, modem::common::BodyInterleave::short_block});
    CHECK(plan_result);

    if (!plan_result)
    {
        return;
    }

    const auto plan = plan_result.value();
    std::array<std::uint8_t, 360> information{};

    for (std::size_t index = 0U; index < information.size(); ++index)
    {
        information[index] = low_bits<1>((index * 13U) + 1U);
    }

    std::array<std::uint8_t, 720> coded{};
    std::array<std::uint8_t, 720> matrix{};
    std::array<std::uint8_t, 720> interleaved{};
    static std::array<std::uint8_t, 1440> body_tribits{};
    CHECK(modem::m110a::encode_body_block(information, plan, {coded, matrix, interleaved}, body_tribits).is_ok());
    static std::array<std::uint8_t, 1440> preamble_tribits{};
    CHECK(modem::m110a::generate_body_preamble(plan.mode, preamble_tribits).is_ok());
    static std::array<modem::common::IQSample, 2880> clean{};
    CHECK(modem::m110a::body_tribits_to_iq(preamble_tribits, std::span<modem::common::IQSample>{clean}.first(1440U)).is_ok());
    CHECK(modem::m110a::body_tribits_to_iq(body_tribits, std::span<modem::common::IQSample>{clean}.subspan(1440U)).is_ok());
    static std::array<modem::common::IQSample, 5760> half_symbols{};
    static std::array<modem::common::IQSample, 2880> symbol_spaced{};

    // The static two-path T/2 channel of test_phase6_engine_selection (or,
    // flat, its direct path alone - the only fixture whose trained residual
    // reaches the race-skip floor); the noise is added after acquisition so
    // the fixture can be pushed well past that floor without losing the
    // preamble.
    const auto build = [&](bool flat, float sigma, std::uint64_t noise_seed) noexcept
    {
        const auto echo_gain = flat ? modem::common::IQSample{} : modem::common::IQSample{0.30F, -0.25F};

        for (std::size_t symbol = 0U; symbol < clean.size(); ++symbol)
        {
            const auto echo = symbol < 4U ? modem::common::IQSample{} : clean[symbol - 4U];
            const auto previous = symbol == 0U ? modem::common::IQSample{} : clean[symbol - 1U];
            const auto previous_echo = symbol < 5U ? modem::common::IQSample{} : clean[symbol - 5U];
            const auto cursor = 0.8F * clean[symbol] + echo_gain * echo;
            const auto before = 0.8F * previous + echo_gain * previous_echo;
            half_symbols[symbol * 2U + 1U] = cursor;
            half_symbols[symbol * 2U] = 0.5F * (cursor + before);
        }

        if (sigma > 0.0F)
        {
            modem_test::DeterministicRng noise{noise_seed};
            modem_test::add_awgn(half_symbols, sigma, noise);
        }

        for (std::size_t symbol = 0U; symbol < symbol_spaced.size(); ++symbol)
        {
            symbol_spaced[symbol] = half_symbols[symbol * 2U + 1U];
        }
    };
    build(false, 0.0F, 0U);
    const auto two_path_acquisition = modem::m110a::acquire_body_preamble(symbol_spaced, {2400.0F, 0.55F, 40.0F, 1U});
    build(true, 0.0F, 0U);
    const auto flat_acquisition = modem::m110a::acquire_body_preamble(symbol_spaced, {2400.0F, 0.55F, 40.0F, 1U});
    CHECK(two_path_acquisition);
    CHECK(flat_acquisition);

    if (!two_path_acquisition || !flat_acquisition)
    {
        return;
    }

    const auto same_seed = [](const modem::m110a::BodyAdaptiveReceiver::CirChannelSeed& lhs, const modem::m110a::BodyAdaptiveReceiver::CirChannelSeed& rhs) noexcept
    {
        bool same = lhs.seeded == rhs.seeded && lhs.precursor == rhs.precursor && lhs.noise_variance == rhs.noise_variance && lhs.anchor_symbol == rhs.anchor_symbol &&
                    lhs.carrier_phase == rhs.carrier_phase && lhs.carrier_frequency == rhs.carrier_frequency && lhs.acquisition_frequency == rhs.acquisition_frequency;

        for (std::size_t tap = 0U; same && tap < lhs.channel.size(); ++tap)
        {
            same = lhs.channel[tap] == rhs.channel[tap];
        }

        return same;
    };
    const auto identical = [](std::span<const modem::common::IQSample> lhs, std::span<const modem::common::IQSample> rhs) noexcept
    {
        bool same = lhs.size() == rhs.size();

        for (std::size_t index = 0U; same && index < lhs.size(); ++index)
        {
            same = lhs[index] == rhs[index];
        }

        return same;
    };
    const auto train = [&](modem::m110a::BodyAdaptiveReceiver& receiver, const modem::m110a::BodyAcquisition& hypothesis, const modem::m110a::BodyReceiverGeometry& geometry) noexcept
    {
        CHECK(receiver.configure_fractionally_spaced(geometry.feedforward_taps, geometry.feedback_taps, 0.10F, 0.02F, 0.0002F, geometry.cursor).is_ok());
        const auto status = receiver.train_preamble_fractional(std::span<const modem::common::IQSample>{half_symbols}.first(2880U), preamble_tribits, hypothesis);
        CHECK(status.is_ok());
        return status.is_ok();
    };
    const auto short_geometry = modem::m110a::select_body_receiver_geometry(0U);
    const auto long_geometry = modem::m110a::select_body_receiver_geometry(8U);

    // (a)+(b) over channels, noise levels and acquisition-frequency
    // hypotheses that make the race skip (the flat channel at the residual
    // floor), keep the acquisition hypothesis against a distinct refined
    // candidate (the hypothesis pinned to the true 0 Hz, so the differential
    // estimate's own multipath bias loses), or hand the win to a later
    // candidate (a biased hypothesis).
    struct Variant
    {
        bool flat;
        float sigma;
        std::uint64_t noise_seed;
        // absolute: the hypothesis frequency itself; otherwise a bias added
        // to the acquisition's estimate.
        float frequency_hz;
        bool absolute;
    };

    constexpr std::array<Variant, 10U> variants{{
        {true, 0.0F, 0U, 0.0F, false},
        {true, 0.005F, 0x616110BULL, 0.0F, false},
        {false, 0.01F, 0x616110BULL, 0.0F, false},
        {false, 0.12F, 0x616110BULL, 0.0F, true},
        {false, 0.18F, 0x5EED5EEDULL, 0.0F, true},
        {false, 0.12F, 0x616110BULL, 1.8F, false},
        {false, 0.12F, 0x5EED5EEDULL, -2.5F, false},
        {false, 0.18F, 0x616110BULL, 7.0F, false},
        {false, 0.18F, 0xC0FFEEULL, -12.0F, false},
        {false, 0.25F, 0x5EED5EEDULL, -1.7F, false},
    }};
    static modem::m110a::BodyAdaptiveReceiver reference;
    static modem::m110a::BodyAdaptiveReceiver seeded;
    static modem::m110a::BodyAdaptiveReceiver plain;
    static std::array<modem::common::IQSample, 1440> equalized_plain{};
    static std::array<modem::common::IQSample, 1440> equalized_seeded{};
    bool covered_skip = false;
    bool covered_restore = false;
    bool covered_last = false;

    for (const auto& variant : variants)
    {
        build(variant.flat, variant.sigma, variant.noise_seed);
        auto hypothesis = variant.flat ? flat_acquisition.value() : two_path_acquisition.value();
        hypothesis.frequency_offset_hz = variant.absolute ? variant.frequency_hz : hypothesis.frequency_offset_hz + variant.frequency_hz;

        CHECK(reference.select_data_equalizer(modem::m110a::BodyDataEqualizer::lmmse_siso).is_ok());
        CHECK(reference.set_seed_channel_estimate(false).is_ok());
        CHECK(seeded.select_data_equalizer(modem::m110a::BodyDataEqualizer::adaptive).is_ok());
        CHECK(seeded.set_seed_channel_estimate(true).is_ok());
        CHECK(seeded.seed_channel_estimate());
        CHECK(seeded.data_equalizer() == modem::m110a::BodyDataEqualizer::adaptive);
        CHECK(plain.select_data_equalizer(modem::m110a::BodyDataEqualizer::adaptive).is_ok());
        CHECK(plain.set_seed_channel_estimate(false).is_ok());

        if (!train(reference, hypothesis, short_geometry) || !train(seeded, hypothesis, short_geometry) || !train(plain, hypothesis, short_geometry))
        {
            continue;
        }

        const auto reference_seed = reference.cir_channel_seed();
        const auto seed = seeded.cir_channel_seed();
        CHECK(reference_seed.seeded);
        CHECK(same_seed(reference_seed, seed));
        CHECK(!plain.cir_channel_seed().seeded);

        const auto race = seeded.last_preamble_race();
        const auto reference_race = reference.last_preamble_race();
        const auto plain_race = plain.last_preamble_race();
        CHECK(race.escalated == reference_race.escalated && race.count == reference_race.count && race.winner == reference_race.winner);
        CHECK(race.escalated == plain_race.escalated && race.count == plain_race.count && race.winner == plain_race.winner);
        covered_skip = covered_skip || !race.escalated;
        covered_restore = covered_restore || (race.escalated && race.count > 1U && race.winner + 1U != race.count);
        covered_last = covered_last || (race.escalated && race.count > 1U && race.winner + 1U == race.count);
        // (b) the adaptive receiver is untouched by the seed search: same live
        // tracker, same selected frequency, same block walk, and the seed it
        // reports is not disturbed by that walk.
        CHECK(seeded.carrier_tracker().phase_radians() == plain.carrier_tracker().phase_radians());
        CHECK(seeded.carrier_tracker().frequency_radians_per_symbol() == plain.carrier_tracker().frequency_radians_per_symbol());
        CHECK(seeded.selected_training_frequency_radians() == plain.selected_training_frequency_radians());
        CHECK(seeded.last_preamble_race_escalated() == plain.last_preamble_race_escalated());
        CHECK(plain.equalize_block_fractional(std::span<const modem::common::IQSample>{half_symbols}.subspan(2880U), plan, equalized_plain).is_ok());
        CHECK(seeded.equalize_block_fractional(std::span<const modem::common::IQSample>{half_symbols}.subspan(2880U), plan, equalized_seeded).is_ok());
        CHECK(identical(equalized_plain, equalized_seeded));
        CHECK(seeded.last_block_probe_error() == plain.last_block_probe_error());
        CHECK(seeded.carrier_tracker().phase_radians() == plain.carrier_tracker().phase_radians());
        CHECK(same_seed(seeded.cir_channel_seed(), seed));
    }

    CHECK(covered_skip);
    CHECK(covered_restore);
    CHECK(covered_last);

    // (c) receiver-definition semantics.
    {
        build(false, 0.12F, 0x616110BULL);
        const auto acquisition = two_path_acquisition;
        static modem::m110a::BodyAdaptiveReceiver receiver;
        CHECK(receiver.select_data_equalizer(modem::m110a::BodyDataEqualizer::adaptive).is_ok());
        CHECK(receiver.set_seed_channel_estimate(true).is_ok());
        CHECK(train(receiver, acquisition.value(), short_geometry));
        CHECK(receiver.cir_channel_seed().seeded);
        // The long-delay reconfigure + retrain the streaming receiver performs
        // at its delay-spread decision: configure drops the seed, keeps the flag.
        CHECK(receiver.configure_fractionally_spaced(long_geometry.feedforward_taps, long_geometry.feedback_taps, 0.10F, 0.02F, 0.0002F, long_geometry.cursor).is_ok());
        CHECK(!receiver.cir_channel_seed().seeded);
        CHECK(receiver.seed_channel_estimate());
        CHECK(train(receiver, acquisition.value(), long_geometry));
        const auto long_seed = receiver.cir_channel_seed();
        CHECK(long_seed.seeded);
        CHECK(long_seed.precursor >= 2U && long_seed.precursor <= 8U);
        CHECK(long_seed.noise_variance >= 1.0e-3F && long_seed.noise_variance <= 2.0F);
        // ...and equals the lmmse_siso seed on that geometry as well.
        CHECK(reference.select_data_equalizer(modem::m110a::BodyDataEqualizer::lmmse_siso).is_ok());
        CHECK(train(reference, acquisition.value(), long_geometry));
        CHECK(same_seed(reference.cir_channel_seed(), long_seed));
        // rearm() (the streaming receiver's end-of-burst reset) drops the seed,
        // not the flag.
        CHECK(receiver.rearm().is_ok());
        CHECK(!receiver.cir_channel_seed().seeded);
        CHECK(receiver.seed_channel_estimate());
        // Clearing the flag stops the seed.
        CHECK(receiver.set_seed_channel_estimate(false).is_ok());
        CHECK(!receiver.seed_channel_estimate());
        CHECK(train(receiver, acquisition.value(), short_geometry));
        CHECK(!receiver.cir_channel_seed().seeded);
    }
#else
    // (d) no CIR engine: the flag is unavailable and stays false.
    modem::m110a::BodyAdaptiveReceiver receiver;
    CHECK(receiver.set_seed_channel_estimate(true).code == modem::common::StatusCode::unavailable);
    CHECK(!receiver.seed_channel_estimate());
    CHECK(receiver.set_seed_channel_estimate(false).is_ok());
    CHECK(!receiver.seed_channel_estimate());
#endif
}

void run_110a_tests() noexcept
{
    test_body_scramblers_and_mgd();
    test_phase3_body_normative_tables();
    test_phase3_body_boundary_symbols();
    test_phase3_body_full_symbol_regressions();
    test_phase3_body_encoder_continuity();
    test_phase3_portable_body_pipeline();
    test_phase3_asserted_impaired_receiver_path();
    test_phase3_receiver_lifecycle();
    test_phase3_long_preamble_countdown_fallback();
    test_phase3_fading_rotation_countdown_acquisition();
    test_phase3_csi_weighted_soft_metrics();
    test_phase3_continuous_stream_loss_and_reacquisition();
    test_phase3_frequency_offset_envelope();
    test_phase3_countdown_structural_rejection();
    test_phase3_training_replay_convergence();
    test_phase3_supervised_reequalization();
    test_phase3_receiver_residual_frequency_initialization();
    test_phase3_probe_dfe();
    test_phase3_watterson_statistics();
    test_phase5_receiver_footprint();
    test_phase6_engine_selection();
    test_phase6_seed_only_channel_estimate();
    test_phase5_frequency_race_gating();
    test_phase6_escalation_quota_invariance();
    test_phase6_escalation_grid_quota_invariance();
    test_phase6_turbo_equalizer();
}

} // namespace modem_test
