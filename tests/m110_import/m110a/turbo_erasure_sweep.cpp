// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// turbo_erasure_sweep - the fade erasure bound: how much of an interleaver block the
// turbo decoder can lose and still deliver the message
// =============================================================================
// Step 1 of the fade case (terminal; the ic9100-a clip 20261106T144212Z, 600L, one
// long block, a 3 s fade over 62.5 % of its 4.8 s). A burst from the real transmitter,
// a random payload of known truth, goes through the bench's channel (white noise at an
// SNR in the 3 kHz band, with or without two-path Watterson fading) and into the
// whole-burst decoder with the turbo engine. The fading presets name the kit's model by
// the path delay and the Jakes MAXIMUM Doppler it is fed (test_channel's
// doppler_spread_hz; core audit), not CCIR channels: `poor` is 2 ms at fD 1 Hz,
// a two-sigma spread near 0.71 Hz, about 1.4 times CCIR poor's fading rate. The CSV
// carries both figures beside the preset's name. A single fade is placed in the block, and
// the decoder loses it one of two ways, or both:
//   erased:     the fade's data symbols give the decoder nothing: their demapper
//               extrinsic is zero on every iteration (TurboEqualizerOptions::erasure_mask)
//               while the audio is untouched, so the equalizer still knows the channel
//               through the fade. This is the genie bound of a flywheel that holds timing
//               and carrier through a detected fade and marks its symbols as erasures.
//   attenuated: the burst's audio is scaled down over the fade window (a path loss of
//               6, 10 or 15 dB, with 20 ms raised-cosine edges) before the noise, and the
//               decoder is fed the faded symbols as they are: the realistic case, where
//               the receiver keeps lock and the soft values scale with the channel. The
//               SNR stays the unfaded burst's: the noise is set against the burst before
//               the fade, so an attenuated run and an erased run share one noise level.
// Both at once is the flywheel's erasure of a real fade.
// Success is the live rule: an exact EOM and the payload equal to the truth. Acquisition
// and the engine's agreement are recorded beside it, so a miss by the acquisition is not
// read as a miss by the decoder. One CSV line per run on stdout; a summary per cell on
// stderr. The rate bound is printed first: a rate-1/2 code (600, 1200, 2400 bps) cannot
// recover a pure erasure of more than half a block, whatever the SNR; the repetition
// modes stand more (300L three quarters, 150L seven eighths).
//
//   turbo_erasure_sweep --mode 600L,1200L,2400L --channel awgn,poor --snr 3,6,10,15
//       --fade 0.5,1,1.5,2,2.5,3,3.5,4 --position early,mid,late --seeds 5
//       [--octets 84|block] [--attenuate 6,10,15] [--mask on|off|both] [--fade-block 0]
//       [--iterations 4] [--cir-smoothing F] [--cir-adaptive F] [--cir-noise-aware]
//       [--require-exact] [--quiet]
// =============================================================================

#include "modem/common/convert.hpp"
#include "modem/common/status.hpp"
#include "modem/m110a/body_waveform.hpp"
#include "modem/m110a/serial_burst_decode.hpp"
#include "modem/m110a/transmitter.hpp"
#include "modem/m110a/turbo_equalizer.hpp"
#include "tests/m110_import/support/receive_chain.hpp"
#include "tests/m110_import/support/test_channel.hpp"
#include "tests/m110_import/support/test_waveform.hpp"

#include <algorithm>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <format>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#if M110_BODY_RECEIVER_CIR_ENGINE

namespace
{

using ::modem::common::as_real;
using ::modem::common::narrow;
using ::modem::common::round_to;
using ::modem::m110a::BodyMode;
using ::modem::m110a::BodyTransmissionPlan;
using ::modem::m110a::decode_serial_burst;
using ::modem::m110a::SerialBurstDecodeOptions;
using ::modem::m110a::TurboEqualizerOptions;
using ::modem_test::apply_channel;
using ::modem_test::ChannelSpec;
using ::modem_test::FadingSpec;
using ::modem_test::make_test_waveform;
using ::modem_test::mode_text;
using ::modem_test::parse_mode;
using ::modem_test::signal_rms;
using ::modem_test::WaveformSpec;

constexpr std::string_view usage = R"(usage: turbo_erasure_sweep [options]
  --mode LIST        150L 300L 600L 1200L 2400L and the short modes, comma-separated (default 600L)
  --channel LIST     awgn, or the kit's two-path presets by delay and Jakes maximum Doppler fD:
                     good (0.5 ms, 0.1 Hz), moderate (1 ms, 0.5 Hz), poor (2 ms, 1 Hz); not CCIR channels (default awgn)
  --snr LIST         white noise, signal over noise in a 3 kHz band, dB (default 10)
  --fade LIST        the fade's length in seconds (default 3)
  --position LIST    early, mid, late, or a fraction 0..1 of the room in the block (default mid)
  --seeds N          seeds 1..N, each a payload and a channel (default 1)
  --octets N|block   the payload, octets; block = the most that fits one block (default 84)
  --attenuate LIST   a path loss over the fade window, dB, beside 0 = none (default 0)
  --mask on|off|both erase the fade's symbols at the decoder (default on)
  --fade-block K     the block the fade sits in, from 0 (default 0)
  --iterations N     turbo iterations (default 4)
  --cir-smoothing F  the engine's CIR smoothing, --cir-adaptive F its adaptive sensitivity,
  --cir-noise-aware  and the noise-aware rule (defaults off, the engine's)
  --require-exact    exit 1 when any run misses
  --quiet            no progress lines
stdout: one CSV line per run; stderr: the rate bound per mode, progress, and the summary per cell.
)";

constexpr std::size_t samples_per_symbol = ::modem::m110a::body_audio_sample_rate_hz / ::modem::m110a::body_symbol_rate_baud;
constexpr std::size_t lead_samples = 12000U; // a quarter second of line, inside the decoder's acquisition scan
constexpr std::size_t tail_samples = 12000U;
constexpr std::size_t edge_samples = 960U;  // 20 ms raised-cosine edges on an attenuated fade
constexpr std::size_t default_octets = 84U; // the live traffic's message, one block at every rate
constexpr std::size_t octets_search_limit = 4096U;
constexpr float decibels_per_decade = 20.0F;
constexpr float half = 0.5F;
constexpr std::size_t bits_per_octet = 8U;
constexpr float percent = 100.0F;
constexpr float position_early = 0.0F;
constexpr float position_mid = 0.5F;
constexpr float position_late = 1.0F;
constexpr FadingSpec fading_good{0.5F, 0.1F};
constexpr FadingSpec fading_moderate{1.0F, 0.5F};
constexpr FadingSpec fading_poor{2.0F, 1.0F};

// A number from the command line, all of it, or nothing.
template <typename Number> std::optional<Number> number(std::string_view text)
{
    Number value{};
    const auto* last = std::to_address(text.end());
    const auto [stop, error] = std::from_chars(std::to_address(text.begin()), last, value);

    if (error != std::errc{} || stop != last)
    {
        return std::nullopt;
    }

    if constexpr (std::is_floating_point_v<Number>)
    {
        if (!std::isfinite(value))
        {
            return std::nullopt;
        }
    }

    return value;
}

std::vector<std::string_view> split(std::string_view text)
{
    std::vector<std::string_view> parts;

    while (!text.empty())
    {
        const auto comma = text.find(',');
        parts.push_back(text.substr(0U, comma));

        if (comma == std::string_view::npos)
        {
            break;
        }

        text.remove_prefix(comma + 1U);
    }

    return parts;
}

template <typename Number> std::optional<std::vector<Number>> numbers(std::string_view text)
{
    std::vector<Number> values;

    for (const auto part : split(text))
    {
        const auto value = number<Number>(part);

        if (!value)
        {
            return std::nullopt;
        }

        values.push_back(*value);
    }

    return values.empty() ? std::nullopt : std::optional{values};
}

struct Position
{
    std::string name;
    float fraction{};
};

struct Channel
{
    std::string name;
    std::optional<FadingSpec> fading{}; // delay_ms and the Jakes maximum Doppler, as the kit takes them

    [[nodiscard]] float delay_ms() const noexcept { return fading ? fading->delay_ms : 0.0F; }
    [[nodiscard]] float doppler_fd_hz() const noexcept { return fading ? fading->doppler_spread_hz : 0.0F; }
};

enum class MaskMode : std::uint8_t
{
    on,
    off,
    both,
};

struct Spec
{
    std::vector<BodyMode> modes{BodyMode{::modem::common::DataRate::bps600, ::modem::common::BodyInterleave::long_block}};
    std::vector<Channel> channels{Channel{"awgn", std::nullopt}};
    std::vector<float> snrs{10.0F};
    std::vector<float> fades{3.0F};
    std::vector<Position> positions{Position{"mid", position_mid}};
    std::size_t seeds{1U};
    std::optional<std::size_t> octets{default_octets}; // nullopt = the most that fits one block
    std::vector<float> attenuations{0.0F};
    MaskMode mask{MaskMode::on};
    std::size_t fade_block{};
    TurboEqualizerOptions engine{};
    bool require_exact{};
    bool quiet{};
};

std::optional<Position> position(std::string_view text)
{
    if (text == "early")
    {
        return Position{"early", position_early};
    }

    if (text == "mid")
    {
        return Position{"mid", position_mid};
    }

    if (text == "late")
    {
        return Position{"late", position_late};
    }

    const auto fraction = number<float>(text);

    if (!fraction || *fraction < 0.0F || *fraction > 1.0F)
    {
        return std::nullopt;
    }

    return Position{std::string{text}, *fraction};
}

std::optional<Channel> channel(std::string_view text)
{
    if (text == "awgn")
    {
        return Channel{"awgn", std::nullopt};
    }

    if (text == "good")
    {
        return Channel{"good", fading_good};
    }

    if (text == "moderate")
    {
        return Channel{"moderate", fading_moderate};
    }

    if (text == "poor")
    {
        return Channel{"poor", fading_poor};
    }

    return std::nullopt;
}

template <typename Item> bool fill(std::vector<Item>& items, std::string_view text, std::optional<Item> (*parse)(std::string_view))
{
    items.clear();

    for (const auto part : split(text))
    {
        auto item = parse(part);

        if (!item)
        {
            return false;
        }

        items.push_back(std::move(*item));
    }

    return !items.empty();
}

bool apply_flag(Spec& spec, std::string_view option)
{
    if (option == "--cir-noise-aware")
    {
        spec.engine.cir_smoothing_noise_aware = true;
        return true;
    }

    if (option == "--require-exact")
    {
        spec.require_exact = true;
        return true;
    }

    if (option == "--quiet")
    {
        spec.quiet = true;
        return true;
    }

    return false;
}

bool apply_list_option(Spec& spec, std::string_view option, std::string_view value)
{
    if (option == "--mode")
    {
        spec.modes.clear();

        for (const auto part : split(value))
        {
            const auto mode = parse_mode(std::string{part});

            if (!mode)
            {
                return false;
            }

            spec.modes.push_back(*mode);
        }

        return !spec.modes.empty();
    }

    if (option == "--channel")
    {
        return fill(spec.channels, value, channel);
    }

    if (option == "--position")
    {
        return fill(spec.positions, value, position);
    }

    if (option == "--snr" || option == "--fade" || option == "--attenuate")
    {
        auto values = numbers<float>(value);

        if (!values)
        {
            return false;
        }

        if (option != "--snr" && std::ranges::any_of(*values, [](float item) { return item < 0.0F; }))
        {
            return false;
        }

        (option == "--snr" ? spec.snrs : option == "--fade" ? spec.fades : spec.attenuations) = std::move(*values);
        return true;
    }

    return false;
}

bool apply_value_option(Spec& spec, std::string_view option, std::string_view value)
{
    if (option == "--seeds" || option == "--fade-block" || option == "--iterations")
    {
        const auto count = number<std::size_t>(value);

        if (!count || (option != "--fade-block" && *count == 0U))
        {
            return false;
        }

        (option == "--seeds" ? spec.seeds : option == "--fade-block" ? spec.fade_block : spec.engine.iterations) = *count;
        return true;
    }

    if (option == "--octets")
    {
        if (value == "block")
        {
            spec.octets = std::nullopt;
            return true;
        }

        const auto count = number<std::size_t>(value);
        spec.octets = count;
        return count.has_value() && *count > 0U;
    }

    if (option == "--mask")
    {
        spec.mask = value == "on" ? MaskMode::on : value == "off" ? MaskMode::off : MaskMode::both;
        return value == "on" || value == "off" || value == "both";
    }

    if (option == "--cir-smoothing" || option == "--cir-adaptive")
    {
        const auto strength = number<float>(value);

        if (!strength)
        {
            return false;
        }

        (option == "--cir-smoothing" ? spec.engine.cir_smoothing : spec.engine.cir_smoothing_adaptive) = *strength;
        return true;
    }

    return apply_list_option(spec, option, value);
}

std::optional<Spec> parse(std::span<char*> args)
{
    Spec spec;

    for (std::size_t index = 1U; index < args.size(); ++index)
    {
        const std::string_view option = args[index];

        if (apply_flag(spec, option))
        {
            continue;
        }

        const bool has_value = index + 1U < args.size();
        const std::string_view value = has_value ? std::string_view{args[index + 1U]} : std::string_view{};

        if (!has_value || !apply_value_option(spec, option, value))
        {
            std::println(stderr, "turbo_erasure_sweep: cannot read {} {}\n{}", option, value, usage);
            return std::nullopt;
        }

        ++index;
    }

    return spec;
}

// The most octets whose transmission stays within one block of `mode`.
std::optional<std::size_t> octets_filling_one_block(BodyMode mode)
{
    std::optional<std::size_t> best;

    for (std::size_t octets = 1U; octets < octets_search_limit; ++octets)
    {
        const auto plan = ::modem::m110a::body_transmission_plan(mode, octets);

        if (!plan || plan.value().body_blocks > 1U)
        {
            break;
        }

        best = octets;
    }

    return best;
}

// Where the fade sits in the burst: the block's symbols it covers and the fraction.
struct Placement
{
    std::size_t block_symbols{};
    std::size_t fade_symbols{};
    std::size_t start_symbol{}; // within the block
    float fraction{};
};

Placement place(const BodyTransmissionPlan& plan, float fade_seconds, float fraction)
{
    Placement placement;
    placement.block_symbols = plan.block.transmitted_symbols;
    const auto block_seconds = as_real(placement.block_symbols) / as_real(::modem::m110a::body_symbol_rate_baud);
    const auto bounded_seconds = std::clamp(fade_seconds, 0.0F, block_seconds);
    const auto wanted = round_to<std::size_t>(bounded_seconds * as_real(::modem::m110a::body_symbol_rate_baud));
    placement.fade_symbols = std::min(wanted, placement.block_symbols);
    const auto room = placement.block_symbols - placement.fade_symbols;
    placement.start_symbol = std::min(round_to<std::size_t>(fraction * as_real(room)), room);
    placement.fraction = as_real(placement.fade_symbols) / as_real(placement.block_symbols);
    return placement;
}

// The burst's audio scaled by `gain` over [first, first + count), with raised-cosine
// edges of edge_samples on each side inside the window, so the fade has no click.
void attenuate(std::span<float> audio, std::size_t first, std::size_t count, float gain)
{
    const auto last = std::min(first + count, audio.size());

    if (first >= last)
    {
        return;
    }

    const auto edge = std::min(edge_samples, (last - first) / 2U);

    for (std::size_t index = first; index < last; ++index)
    {
        const auto into = index - first;
        const auto from_end = last - 1U - index;
        float weight = 1.0F;

        if (edge > 0U && into < edge)
        {
            weight = half * (1.0F - std::cos(std::numbers::pi_v<float> * as_real(into) / as_real(edge)));
        }
        else if (edge > 0U && from_end < edge)
        {
            weight = half * (1.0F - std::cos(std::numbers::pi_v<float> * as_real(from_end) / as_real(edge)));
        }

        audio[index] *= 1.0F - (1.0F - gain) * weight;
    }
}

std::size_t payload_bit_errors(std::span<const std::uint8_t> decoded, std::span<const std::uint8_t> truth)
{
    const auto compared = std::min(decoded.size(), truth.size());
    std::size_t errors{};

    for (std::size_t index = 0U; index < compared; ++index)
    {
        errors += narrow<std::size_t>(std::popcount(narrow<std::uint8_t>(decoded[index] ^ truth[index])));
    }

    return errors + bits_per_octet * (truth.size() - compared);
}

struct Outcome
{
    bool acquired{};
    bool fractional{};
    bool turbo{};
    std::size_t blocks{};
    bool eom_found{};
    std::size_t eom_errors{};
    float agreement{};
    std::size_t bit_errors{};
    bool exact{};
    double wall_ms{};
};

struct Cell
{
    BodyMode mode{};
    Channel channel{};
    float snr{};
    float fade_seconds{};
    Position position{};
    float attenuation_db{};
    bool masked{};
    std::size_t octets{};
};

// One burst through the channel and the decoder, the fade erased, attenuated, or both.
std::optional<Outcome> run_once(const Spec& spec, const Cell& cell, std::uint64_t seed, const BodyTransmissionPlan& plan, Placement& placement)
{
    WaveformSpec waveform;
    waveform.mode = cell.mode;
    waveform.random_payload_bytes = cell.octets;
    waveform.seed = seed;
    const auto made = make_test_waveform(waveform);

    if (!made)
    {
        std::println(stderr, "turbo_erasure_sweep: the transmitter refused {} {} octets: {}", mode_text(cell.mode), cell.octets, made.error().message);
        return std::nullopt;
    }

    const auto& truth = made.value().bursts.front();
    placement = place(plan, cell.fade_seconds, cell.position.fraction);
    const auto fade_first_symbol = spec.fade_block * placement.block_symbols + placement.start_symbol;
    auto audio = made.value().audio;
    const auto unfaded_rms = signal_rms(audio);

    if (cell.attenuation_db > 0.0F)
    {
        const auto gain = std::pow(10.0F, -cell.attenuation_db / decibels_per_decade);
        attenuate(audio, (truth.preamble_symbols + fade_first_symbol) * samples_per_symbol, placement.fade_symbols * samples_per_symbol, gain);
    }

    // The noise is set against the burst before the fade: apply_channel measures the
    // signal it is given, so the requested SNR is lowered by what the fade took.
    const auto faded_rms = signal_rms(audio);
    std::vector<float> line(lead_samples, 0.0F);
    line.insert(line.end(), audio.begin(), audio.end());
    line.insert(line.end(), tail_samples, 0.0F);
    ChannelSpec channel_spec;
    channel_spec.snr_db = cell.snr + decibels_per_decade * std::log10(faded_rms / unfaded_rms);
    channel_spec.fading = cell.channel.fading;
    channel_spec.seed = seed;
    const auto channelled = apply_channel(line, channel_spec);

    if (!channelled.is_ok())
    {
        std::println(stderr, "turbo_erasure_sweep: the channel refused the burst: {}", channelled.message);
        return std::nullopt;
    }

    std::vector<std::uint8_t> mask(plan.body_blocks * placement.block_symbols, 0U);

    if (cell.masked && fade_first_symbol < mask.size())
    {
        const auto erased = std::min(placement.fade_symbols, mask.size() - fade_first_symbol);
        std::ranges::fill(std::span<std::uint8_t>{mask}.subspan(fade_first_symbol, erased), std::uint8_t{1U});
    }

    SerialBurstDecodeOptions options;
    options.turbo_payload = true;
    options.turbo.engine = spec.engine;

    if (cell.masked)
    {
        options.turbo.engine.erasure_mask = mask;
    }

    const auto started = std::chrono::steady_clock::now();
    const auto decoded = decode_serial_burst(line, options);
    const auto finished = std::chrono::steady_clock::now();
    Outcome outcome;
    outcome.wall_ms = std::chrono::duration<double, std::milli>(finished - started).count();

    if (!decoded)
    {
        outcome.bit_errors = bits_per_octet * truth.payload.size();
        return outcome;
    }

    const auto& result = decoded.value();
    outcome.acquired = result.acquired;
    outcome.fractional = result.fractionally_spaced;
    outcome.turbo = result.turbo_decoded;
    outcome.blocks = result.blocks;
    outcome.eom_found = result.eom_found;
    outcome.eom_errors = result.eom_bit_errors;
    outcome.agreement = result.agreement.ratio();
    outcome.bit_errors = payload_bit_errors(result.payload, truth.payload);
    outcome.exact = result.turbo_decoded && result.eom_found && result.eom_bit_errors == 0U && result.payload == truth.payload;
    return outcome;
}

void print_header()
{
    std::println("mode,channel,delay_ms,doppler_fd_hz,snr_db,octets,blocks,fade_s,position,attenuation_db,mask,start_symbol,erased_symbols,fraction,seed,acquired,fractional,turbo,"
                 "blocks_decoded,eom_found,eom_errors,agreement,payload_bit_errors,exact,wall_ms");
}

void print_row(const Cell& cell, std::size_t blocks, const Placement& placement, std::uint64_t seed, const Outcome& outcome)
{
    std::println("{},{},{:.1f},{:.2f},{:.1f},{},{},{:.2f},{},{:.1f},{},{},{},{:.4f},{},{},{},{},{},{},{},{:.4f},{},{},{:.0f}", mode_text(cell.mode), cell.channel.name, cell.channel.delay_ms(),
                 cell.channel.doppler_fd_hz(), cell.snr, cell.octets, blocks, cell.fade_seconds, cell.position.name, cell.attenuation_db, cell.masked ? "on" : "off", placement.start_symbol,
                 placement.fade_symbols, placement.fraction, seed, outcome.acquired ? 1 : 0, outcome.fractional ? 1 : 0, outcome.turbo ? 1 : 0, outcome.blocks, outcome.eom_found ? 1 : 0,
                 outcome.eom_errors, outcome.agreement, outcome.bit_errors, outcome.exact ? 1 : 0, outcome.wall_ms);
}

// The rate bound: the share of a block a pure erasure may take before a rate-1/(2 R)
// code is short of one observation per information bit.
void print_bound(BodyMode mode, const BodyTransmissionPlan& plan)
{
    const auto repetitions = std::max<std::size_t>(plan.block.fec_pair_repetitions, 1U);
    const auto bound = 1.0F - 1.0F / (2.0F * as_real(repetitions));
    const auto seconds = bound * as_real(plan.block.transmitted_symbols) / as_real(::modem::m110a::body_symbol_rate_baud);
    std::println(stderr, "{}: rate 1/{}, a pure erasure above {:.1f} % of the block ({:.2f} s of {:.2f} s) is beyond any decoder", mode_text(mode), 2U * repetitions, bound * percent, seconds,
                 as_real(plan.block.transmitted_symbols) / as_real(::modem::m110a::body_symbol_rate_baud));
}

struct Tally
{
    std::size_t exact{};
    std::size_t runs{};
    std::size_t acquired{};
};

std::string cell_key(const Cell& cell)
{
    return std::format("{:>6} {:>8} {:>6.1f} dB {:>5} oct {:>5.2f} s {:>6} {:>5.1f} dB mask {:<3}", mode_text(cell.mode), cell.channel.name, cell.snr, cell.octets, cell.fade_seconds,
                       cell.position.name, cell.attenuation_db, cell.masked ? "on" : "off");
}

std::vector<bool> mask_variants(MaskMode mode)
{
    switch (mode)
    {
    case MaskMode::on:
        return {true};
    case MaskMode::off:
        return {false};
    case MaskMode::both:
        return {true, false};
    }

    return {true};
}

// Every cell of the sweep, each over its seeds. Returns false when a run could not be
// made or, with --require-exact, when one missed.
bool sweep(const Spec& spec, std::map<std::string, Tally>& tallies)
{
    bool all_exact = true;
    print_header();

    for (const auto mode : spec.modes)
    {
        const auto octets = spec.octets ? spec.octets : octets_filling_one_block(mode);
        const auto plan = octets ? ::modem::m110a::body_transmission_plan(mode, *octets)
                                 : ::modem::common::Result<BodyTransmissionPlan>{::modem::common::Status{::modem::common::StatusCode::invalid_argument, "no octets fit one block"}};

        if (!plan)
        {
            std::println(stderr, "turbo_erasure_sweep: {} cannot be planned: {}", mode_text(mode), plan.error().message);
            return false;
        }

        if (spec.fade_block >= plan.value().body_blocks)
        {
            std::println(stderr, "turbo_erasure_sweep: --fade-block {} is outside the {} body blocks of {}", spec.fade_block, plan.value().body_blocks, mode_text(mode));
            return false;
        }

        print_bound(mode, plan.value());

        for (const auto& channel_item : spec.channels)
        {
            for (const auto snr : spec.snrs)
            {
                for (const auto fade_seconds : spec.fades)
                {
                    for (const auto& position_item : spec.positions)
                    {
                        for (const auto attenuation_db : spec.attenuations)
                        {
                            for (const auto masked : mask_variants(spec.mask))
                            {
                                const Cell cell{mode, channel_item, snr, fade_seconds, position_item, attenuation_db, masked, *octets};
                                auto& tally = tallies[cell_key(cell)];

                                for (std::uint64_t seed = 1U; seed <= spec.seeds; ++seed)
                                {
                                    Placement placement;
                                    const auto outcome = run_once(spec, cell, seed, plan.value(), placement);

                                    if (!outcome)
                                    {
                                        return false;
                                    }

                                    print_row(cell, plan.value().body_blocks, placement, seed, *outcome);
                                    std::fflush(stdout);
                                    ++tally.runs;
                                    tally.exact += outcome->exact ? 1U : 0U;
                                    tally.acquired += outcome->acquired ? 1U : 0U;
                                    all_exact = all_exact && outcome->exact;

                                    if (!spec.quiet)
                                    {
                                        std::println(stderr, "{} seed {}: {} ({:.0f} ms, eom errors {}, agreement {:.3f})", cell_key(cell), seed, outcome->exact ? "exact" : "miss", outcome->wall_ms,
                                                     outcome->eom_errors, outcome->agreement);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    return all_exact || !spec.require_exact;
}

} // namespace

int main(int argc, char** argv)
{
    const std::span<char*> args(argv, narrow<std::size_t>(argc));
    const auto spec = parse(args);

    if (!spec)
    {
        return 2;
    }

    std::map<std::string, Tally> tallies;
    const bool passed = sweep(*spec, tallies);

    if (!spec->quiet || !passed)
    {
        std::println(stderr, "summary (exact / runs, acquired):");

        for (const auto& [key, tally] : tallies)
        {
            std::println(stderr, "  {}  {:>3} / {:<3} acquired {}", key, tally.exact, tally.runs, tally.acquired);
        }
    }

    return passed ? 0 : 1;
}

#else

int main()
{
    std::println(stderr, "turbo_erasure_sweep needs M110_BODY_RECEIVER_CIR_ENGINE");
    return 2;
}

#endif
