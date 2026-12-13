// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// channel_fit - see channel_fit.hpp.
#include "modem/m110a/channel_fit.hpp"

#include "modem/common/convert.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace modem::m110a
{

using ::modem::common::as_double;
using ::modem::common::Index;
using ::modem::common::index_in;
using ::modem::common::IQSample;
using ::modem::common::to_offset;
using ::modem::common::to_subscript;
using ::modem::common::widen;

namespace
{

using Complex = std::complex<double>;

[[nodiscard]] Complex to_double(IQSample sample) noexcept
{
    return Complex{widen<double>(sample.real()), widen<double>(sample.imag())};
}

// The one place the double island narrows back to the core's float symbol (the
// rotated copy remove_phase_ramp writes): a value of unit order, so the rounding is
// the float's own, as transmit_clock.cpp's scale does.
[[nodiscard]] IQSample to_sample(Complex value) noexcept
{
    return IQSample{static_cast<float>(value.real()), static_cast<float>(value.imag())};
}

[[nodiscard]] bool row_selected(Rows rows, std::size_t k) noexcept
{
    return rows.empty() || (k < rows.size() && rows[k] != 0U);
}

// The index into expected of the fit's first regressor for row k (tap 0, the lag
// first_lag, after the alignment lag); the taps follow it downwards.
[[nodiscard]] Index first_regressor_index(std::size_t k, ChannelFitOptions options) noexcept
{
    return to_offset(k) - options.alignment_lag - options.first_lag;
}

// The regressor x_{k - l} exists for every lag of the fit.
[[nodiscard]] bool regressors_exist(std::size_t k, std::size_t n, ChannelFitOptions options) noexcept
{
    const auto first = first_regressor_index(k, options);
    const auto last = first - to_offset(options.taps) + 1;
    return last >= 0 && first < to_offset(n);
}

// The rows [first_row, last_row) of the options within the n rows the spans hold.
[[nodiscard]] std::pair<std::size_t, std::size_t> row_range(std::size_t n, ChannelFitOptions options) noexcept
{
    const auto first = std::min(options.first_row, n);
    return {first, std::max(first, std::min(options.last_row, n))};
}

[[nodiscard]] Complex regressor(Symbols expected, std::size_t k, ChannelFitOptions options, std::size_t tap) noexcept
{
    const auto index = first_regressor_index(k, options) - to_offset(tap);
    return to_double(expected[to_subscript(index)]);
}

// Solve A h = b for Hermitian positive A (the normal equations) by Cholesky with a small
// ridge, so an under-determined fit (few rows, a flat spectrum) still returns a value.
[[nodiscard]] bool solve_hermitian(std::vector<Complex>& a, std::vector<Complex>& b, std::size_t n) noexcept
{
    double trace = 0.0;

    for (std::size_t i = 0U; i < n; ++i)
    {
        trace += a[i * n + i].real();
    }

    const double ridge = trace > 0.0 ? 1e-9 * trace / as_double(n) : 1e-12;

    for (std::size_t i = 0U; i < n; ++i)
    {
        a[i * n + i] += ridge;
    }

    // In-place lower Cholesky: a = L L^H.
    for (std::size_t j = 0U; j < n; ++j)
    {
        double diagonal = a[j * n + j].real();

        for (std::size_t k = 0U; k < j; ++k)
        {
            diagonal -= std::norm(a[j * n + k]);
        }

        if (!(diagonal > 0.0))
        {
            return false;
        }

        const double root = std::sqrt(diagonal);
        a[j * n + j] = Complex{root, 0.0};

        for (std::size_t i = j + 1U; i < n; ++i)
        {
            Complex sum = a[i * n + j];

            for (std::size_t k = 0U; k < j; ++k)
            {
                sum -= a[i * n + k] * std::conj(a[j * n + k]);
            }

            a[i * n + j] = sum / root;
        }
    }

    // Forward L z = b, then backward L^H h = z, both in b.
    for (std::size_t i = 0U; i < n; ++i)
    {
        Complex sum = b[i];

        for (std::size_t k = 0U; k < i; ++k)
        {
            sum -= a[i * n + k] * b[k];
        }

        b[i] = sum / a[i * n + i].real();
    }

    for (std::size_t step = 0U; step < n; ++step)
    {
        const std::size_t i = n - 1U - step;
        Complex sum = b[i];

        for (std::size_t k = i + 1U; k < n; ++k)
        {
            sum -= std::conj(a[k * n + i]) * b[k];
        }

        b[i] = sum / a[i * n + i].real();
    }

    return true;
}

} // namespace

double normalized_correlation(Symbols received, Symbols expected, Rows rows) noexcept
{
    const auto n = std::min(received.size(), expected.size());
    Complex cross{};
    double received_power = 0.0;
    double expected_power = 0.0;

    for (std::size_t k = 0U; k < n; ++k)
    {
        if (!row_selected(rows, k))
        {
            continue;
        }

        const auto y = to_double(received[k]);
        const auto x = to_double(expected[k]);
        cross += y * std::conj(x);
        received_power += std::norm(y);
        expected_power += std::norm(x);
    }

    if (received_power <= 0.0 || expected_power <= 0.0)
    {
        return 0.0;
    }

    return std::abs(cross) / std::sqrt(received_power * expected_power);
}

double frame_coherent_correlation(Symbols received, Symbols expected, std::size_t frame_symbols, Rows rows) noexcept
{
    const auto n = std::min(received.size(), expected.size());

    if (frame_symbols == 0U)
    {
        return normalized_correlation(received, expected, rows);
    }

    double frame_sum = 0.0;
    double received_power = 0.0;
    double expected_power = 0.0;

    for (std::size_t first = 0U; first < n; first += frame_symbols)
    {
        Complex cross{};

        for (std::size_t k = first; k < std::min(first + frame_symbols, n); ++k)
        {
            if (!row_selected(rows, k))
            {
                continue;
            }

            const auto y = to_double(received[k]);
            const auto x = to_double(expected[k]);
            cross += y * std::conj(x);
            received_power += std::norm(y);
            expected_power += std::norm(x);
        }

        frame_sum += std::abs(cross);
    }

    if (received_power <= 0.0 || expected_power <= 0.0)
    {
        return 0.0;
    }

    return frame_sum / std::sqrt(received_power * expected_power);
}

namespace
{

// |sum y[k] x*[k - lag]| per frame, summed over the frames of [first, last), with the powers,
// over the rows where select(k) holds and x[k - lag] exists.
struct Agreement
{
    double numerator{};
    double received_power{};
    double expected_power{};

    [[nodiscard]] double value() const noexcept { return received_power > 0.0 && expected_power > 0.0 ? numerator / std::sqrt(received_power * expected_power) : 0.0; }
};

template <class Select> [[nodiscard]] Agreement frame_agreement(Symbols received, Symbols expected, std::size_t first, std::size_t last, std::size_t frame_symbols, int lag, Select select) noexcept
{
    Agreement agreement{};
    const auto n = std::min(received.size(), expected.size());

    for (std::size_t frame_first = first; frame_first < last; frame_first += frame_symbols)
    {
        Complex cross{};

        for (std::size_t k = frame_first; k < std::min(frame_first + frame_symbols, last); ++k)
        {
            const auto j = index_in(to_offset(k) - lag, n);

            if (!j || !select(k))
            {
                continue;
            }

            const auto y = to_double(received[k]);
            const auto x = to_double(expected[*j]);
            cross += y * std::conj(x);
            agreement.received_power += std::norm(y);
            agreement.expected_power += std::norm(x);
        }

        agreement.numerator += std::abs(cross);
    }

    return agreement;
}

} // namespace

void track_alignment(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag, std::vector<ChunkAgreement>& chunks) noexcept
{
    chunks.clear();
    const auto n = std::min(received.size(), expected.size());

    if (frame_symbols == 0U || chunk_frames == 0U)
    {
        return;
    }

    const bool probes = std::ranges::any_of(known, [](std::uint8_t flag) { return flag != 0U; });
    const auto is_probe = [known](std::size_t k) { return k < known.size() && known[k] != 0U; };
    const auto is_data = [known](std::size_t k) { return k >= known.size() || known[k] == 0U; };
    const auto chunk_symbols = chunk_frames * frame_symbols;
    // The search window walks with the lag: a capture clock hundreds of ppm off (the IC-9100's
    // USB codec read -912 ppm on one burst) moves the alignment by a dozen symbols over a 19 s
    // burst, so each chunk looks +-maximum_lag around the lag the previous chunk settled on.
    int centre = 0;

    for (std::size_t first = 0U; first < n; first += chunk_symbols)
    {
        const auto last = std::min(first + chunk_symbols, n);
        ChunkAgreement chunk{};
        chunk.lag = centre;
        double best = -1.0;

        for (int lag = centre - maximum_lag; lag <= centre + maximum_lag; ++lag)
        {
            const auto guide = probes ? frame_agreement(received, expected, first, last, frame_symbols, lag, is_probe) : frame_agreement(received, expected, first, last, frame_symbols, lag, is_data);
            const auto value = guide.value();

            if (value > best)
            {
                best = value;
                chunk.lag = lag;
            }
        }

        const auto data = frame_agreement(received, expected, first, last, frame_symbols, chunk.lag, is_data);
        chunk.data_numerator = data.numerator;
        chunk.data_received_power = data.received_power;
        chunk.data_expected_power = data.expected_power;

        if (probes)
        {
            const auto probe = frame_agreement(received, expected, first, last, frame_symbols, chunk.lag, is_probe);
            chunk.probe_numerator = probe.numerator;
            chunk.probe_received_power = probe.received_power;
            chunk.probe_expected_power = probe.expected_power;
        }

        chunks.push_back(chunk);
        centre = chunk.lag;
    }
}

std::vector<ChunkAgreement> track_alignment(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag) noexcept
{
    std::vector<ChunkAgreement> chunks;
    track_alignment(received, expected, known, frame_symbols, chunk_frames, maximum_lag, chunks);
    return chunks;
}

TrackedCorrelation aggregate_tracked(std::span<const ChunkAgreement> chunks) noexcept
{
    TrackedCorrelation tracked{};
    Agreement data_total{};
    Agreement probe_total{};

    for (const auto& chunk : chunks)
    {
        data_total.numerator += chunk.data_numerator;
        data_total.received_power += chunk.data_received_power;
        data_total.expected_power += chunk.data_expected_power;
        probe_total.numerator += chunk.probe_numerator;
        probe_total.received_power += chunk.probe_received_power;
        probe_total.expected_power += chunk.probe_expected_power;

        if (tracked.chunks == 0U)
        {
            tracked.lag_first = chunk.lag;
            tracked.lag_minimum = chunk.lag;
            tracked.lag_maximum = chunk.lag;
        }

        tracked.lag_last = chunk.lag;
        tracked.lag_minimum = std::min(tracked.lag_minimum, chunk.lag);
        tracked.lag_maximum = std::max(tracked.lag_maximum, chunk.lag);
        ++tracked.chunks;
    }

    tracked.data = data_total.value();
    tracked.probe = probe_total.value();
    return tracked;
}

TrackedCorrelation tracked_frame_correlation(Symbols received, Symbols expected, Rows known, std::size_t frame_symbols, std::size_t chunk_frames, int maximum_lag) noexcept
{
    const auto chunks = track_alignment(received, expected, known, frame_symbols, chunk_frames, maximum_lag);
    return aggregate_tracked(chunks);
}

std::size_t chunk_frames_for(std::size_t frames_per_block, std::size_t maximum_frames) noexcept
{
    for (auto frames = std::min(maximum_frames, frames_per_block); frames > 1U; --frames)
    {
        if (frames_per_block % frames == 0U)
        {
            return frames;
        }
    }

    return 1U;
}

namespace
{

// The ramp is read from segment means of z_k = y_k x_k*: a symbol-by-symbol lag product is
// swamped by the other paths' symbols (every x_{k - l} x_k* term is unit noise), while a
// 32-symbol mean averages them down and still turns by well under a radian for any residual
// the acquisition leaves (the segment length bounds the ramp it can tell apart at pi / 32
// per symbol, 37 Hz at 2400 Bd). The coarse value comes from consecutive segment means; the
// fine value and the phase from a weighted line through the residual segment phases.
void ramp_segments(Symbols received, Symbols expected, Rows rows, PhaseRampWorkspace& segments) noexcept
{
    constexpr std::size_t segment_symbols = 32U;
    constexpr std::size_t minimum_segment_rows = 4U;
    const auto n = std::min(received.size(), expected.size());
    segments.means.clear();
    segments.centers.clear();

    for (std::size_t first = 0U; first < n; first += segment_symbols)
    {
        Complex sum{};
        double centers = 0.0;
        std::size_t count = 0U;

        for (std::size_t k = first; k < std::min(first + segment_symbols, n); ++k)
        {
            if (!row_selected(rows, k))
            {
                continue;
            }

            sum += to_double(received[k]) * std::conj(to_double(expected[k]));
            centers += as_double(k);
            ++count;
        }

        if (count >= minimum_segment_rows)
        {
            segments.means.push_back(sum / as_double(count));
            segments.centers.push_back(centers / as_double(count));
        }
    }
}

// The coarse ramp: the lag product of consecutive segment means over their spacing.
[[nodiscard]] double coarse_ramp(const PhaseRampWorkspace& segments) noexcept
{
    Complex lag_product{};
    double spacing = 0.0;
    std::size_t pairs = 0U;

    for (std::size_t s = 1U; s < segments.means.size(); ++s)
    {
        lag_product += segments.means[s] * std::conj(segments.means[s - 1U]);
        spacing += segments.centers[s] - segments.centers[s - 1U];
        ++pairs;
    }

    if (pairs == 0U || !(std::abs(lag_product) > 0.0) || !(spacing > 0.0))
    {
        return 0.0;
    }

    return std::arg(lag_product) / (spacing / as_double(pairs));
}

// Residual phase of each segment after the coarse ramp, a weighted least-squares line
// through them: the slope refines the ramp, the intercept is the phase at symbol 0.
[[nodiscard]] PhaseRamp refine_ramp(const PhaseRampWorkspace& segments, double coarse) noexcept
{
    double weight_sum = 0.0;
    double center_sum = 0.0;
    double theta_sum = 0.0;
    double center_square_sum = 0.0;
    double center_theta_sum = 0.0;

    for (std::size_t s = 0U; s < segments.means.size(); ++s)
    {
        const auto center = segments.centers[s];
        const double weight = std::abs(segments.means[s]);
        const double theta = std::arg(segments.means[s] * std::polar(1.0, -coarse * center));
        weight_sum += weight;
        center_sum += weight * center;
        theta_sum += weight * theta;
        center_square_sum += weight * center * center;
        center_theta_sum += weight * center * theta;
    }

    double slope = 0.0;
    double intercept = 0.0;

    if (weight_sum > 0.0)
    {
        const double denominator = weight_sum * center_square_sum - center_sum * center_sum;
        slope = denominator > 0.0 ? (weight_sum * center_theta_sum - center_sum * theta_sum) / denominator : 0.0;
        intercept = (theta_sum - slope * center_sum) / weight_sum;
    }

    return PhaseRamp{coarse + slope, intercept};
}

} // namespace

PhaseRamp estimate_phase_ramp(Symbols received, Symbols expected, Rows rows, PhaseRampWorkspace& workspace) noexcept
{
    ramp_segments(received, expected, rows, workspace);

    if (workspace.means.empty())
    {
        return PhaseRamp{};
    }

    return refine_ramp(workspace, coarse_ramp(workspace));
}

PhaseRamp estimate_phase_ramp(Symbols received, Symbols expected, Rows rows) noexcept
{
    PhaseRampWorkspace workspace;
    return estimate_phase_ramp(received, expected, rows, workspace);
}

void remove_phase_ramp(Symbols received, PhaseRamp ramp, std::span<IQSample> out) noexcept
{
    const auto n = std::min(received.size(), out.size());

    for (std::size_t k = 0U; k < n; ++k)
    {
        out[k] = to_sample(to_double(received[k]) * std::polar(1.0, -(ramp.phase_radians + ramp.radians_per_symbol * as_double(k))));
    }
}

void fit_channel(Symbols received, Symbols expected, ChannelFitOptions options, Rows rows, ChannelFit& fit, ChannelFitWorkspace& workspace) noexcept
{
    fit.first_lag = options.first_lag;
    fit.alignment_lag = options.alignment_lag;
    fit.taps.assign(options.taps, Complex{});
    fit.rows = 0U;
    fit.residual_fraction = 1.0;
    fit.solved = false;

    if (options.taps == 0U)
    {
        return;
    }

    const auto n = std::min(received.size(), expected.size());
    const auto [first_row, last_row] = row_range(n, options);
    const auto taps = options.taps;
    auto& gram = workspace.gram;
    auto& cross = workspace.cross;
    gram.assign(taps * taps, Complex{});
    cross.assign(taps, Complex{});
    double received_power = 0.0;

    for (std::size_t k = first_row; k < last_row; ++k)
    {
        if (!row_selected(rows, k) || !regressors_exist(k, n, options))
        {
            continue;
        }

        const auto y = to_double(received[k]);
        received_power += std::norm(y);
        ++fit.rows;

        for (std::size_t i = 0U; i < taps; ++i)
        {
            const auto xi = regressor(expected, k, options, i);
            cross[i] += std::conj(xi) * y;

            for (std::size_t j = 0U; j < taps; ++j)
            {
                gram[i * taps + j] += std::conj(xi) * regressor(expected, k, options, j);
            }
        }
    }

    if (fit.rows < taps || received_power <= 0.0 || !solve_hermitian(gram, cross, taps))
    {
        return;
    }

    std::ranges::copy(cross, fit.taps.begin());
    fit.solved = true;
    fit.residual_fraction = residual_fraction(received, expected, fit, rows, options.first_row, options.last_row);
}

ChannelFit fit_channel(Symbols received, Symbols expected, ChannelFitOptions options, Rows rows) noexcept
{
    ChannelFit fit;
    ChannelFitWorkspace workspace;
    fit_channel(received, expected, options, rows, fit, workspace);
    return fit;
}

ResidualPower residual_power(Symbols received, Symbols expected, const ChannelFit& fit, Rows rows, std::size_t first_row, std::size_t last_row) noexcept
{
    const auto n = std::min(received.size(), expected.size());
    ChannelFitOptions options{fit.first_lag, fit.taps.size()};
    options.alignment_lag = fit.alignment_lag;
    options.first_row = first_row;
    options.last_row = last_row;
    const auto [first, last] = row_range(n, options);
    ResidualPower power{};

    for (std::size_t k = first; k < last; ++k)
    {
        if (!row_selected(rows, k) || !regressors_exist(k, n, options))
        {
            continue;
        }

        const auto y = to_double(received[k]);
        Complex model{};

        for (std::size_t i = 0U; i < fit.taps.size(); ++i)
        {
            model += fit.taps[i] * regressor(expected, k, options, i);
        }

        power.received += std::norm(y);
        power.model += std::norm(model);
        power.residual += std::norm(y - model);
        ++power.rows;
    }

    return power;
}

double residual_fraction(Symbols received, Symbols expected, const ChannelFit& fit, Rows rows, std::size_t first_row, std::size_t last_row) noexcept
{
    const auto power = residual_power(received, expected, fit, rows, first_row, last_row);
    return power.received > 0.0 ? power.residual / power.received : 1.0;
}

void known_rows(Rows known, ChannelFitOptions options, std::vector<std::uint8_t>& rows) noexcept
{
    rows.assign(known.size(), 0U);

    for (std::size_t k = 0U; k < known.size(); ++k)
    {
        // The row's own symbol, expected[k - alignment_lag], must be a probe too.
        const auto own = index_in(to_offset(k) - options.alignment_lag, known.size());

        if (!own || known[*own] == 0U || !regressors_exist(k, known.size(), options))
        {
            continue;
        }

        bool all_known = true;

        for (std::size_t i = 0U; i < options.taps && all_known; ++i)
        {
            const auto index = first_regressor_index(k, options) - to_offset(i);
            all_known = known[to_subscript(index)] != 0U;
        }

        rows[k] = all_known ? 1U : 0U;
    }
}

std::vector<std::uint8_t> known_rows(Rows known, ChannelFitOptions options) noexcept
{
    std::vector<std::uint8_t> rows;
    known_rows(known, options, rows);
    return rows;
}

} // namespace modem::m110a
