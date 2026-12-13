// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#include "modem/m110a/transmit_clock.hpp"

#if M110_BODY_RECEIVER_CIR_ENGINE

#include "modem/common/convert.hpp"
#include "modem/common/dsp/timing_recovery.hpp"
#include "modem/m110a/body_audio_stream_frontend.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace modem::m110a
{

using ::modem::common::as_real;
using ::modem::common::at;
using ::modem::common::fft_size_for;
using ::modem::common::floor_to;
using ::modem::common::Result;
using ::modem::common::Status;
using ::modem::common::StatusCode;
using ::modem::common::to_offset;
using ::modem::common::to_subscript;
using ::modem::common::widen;

namespace
{

// The harness's geometry (pass2.py), in 48 kHz samples. Coherent over a 20 ms chunk and summed
// in power across chunks, so a few hertz of carrier offset or Doppler do no harm.
constexpr std::size_t chunk_samples = 960U;                           // 20 ms: one coherent chunk
constexpr std::size_t window_chunks = 12U;                            // 0.24 s of reference per profile
constexpr std::size_t window_samples = window_chunks * chunk_samples; // 11520
static_assert(window_samples == profile_window_samples);
constexpr std::size_t coarse_chunks = 25U;      // half a second of the preamble
constexpr float live_threshold = 0.3F;          // |reference| above this, at unit mean power, is the burst
constexpr std::size_t lag_margin_samples = 48U; // a profile reaches this far beyond the clock's drift
constexpr std::size_t minimum_windows = 4U;     // fewer profiles than this fit no line
// The stacked profile's peak over its mean, per window, below which a fit found no line at
// all: a profile is normalized to a mean of one, so a fit on noise peaks near one (
// a 4000 ppm burst read by the +-1500 search, 1.34). Right fits read 3.7 (a recorded live
// burst) to 19 (a clean one); a measured sweep is the data to move it.
constexpr float minimum_fit_quality = 2.0F;
constexpr double fine_1500_ppm = 1500.0;
constexpr double coarse_step_ppm = 5.0;
// The fine scan's reach either side of the coarse best, past the 5 ppm coarse step.
constexpr double fine_span_ppm = 6.0;
constexpr double fine_step_ppm = 0.1;
constexpr double grid_step_ppm = 250.0;
constexpr double grid_residual_ppm = grid_step_ppm / 2.0; // inside it the timing slides under 1.5 samples across a window
constexpr double grid_score_step_ppm = 10.0;
constexpr double grid_fine_residual_ppm = grid_step_ppm;
// The harness's saving. Scoring every window on every burst was tried, and it fixed some
// readings and broke others.
constexpr std::size_t grid_stride = 4U;
constexpr double mean_floor = 1.0e-30; // a profile of zeros divides by this, not by zero
// The front end's matched filter: the same taps, so the baseband here is the receiver's.
constexpr std::size_t matched_filter_taps = BodyAudioStreamFrontend::matched_filter_taps;
constexpr float matched_filter_rolloff = BodyAudioStreamFrontend::matched_filter_rolloff;
constexpr float mix_gain = 2.0F; // the front end's: 2 x[n] conj(carrier)

// A ppm figure as a change of the ratio: ppm / 1e6.
[[nodiscard]] double ppm_to_ratio_delta(double ppm) noexcept
{
    return ppm / parts_per_million;
}

// -----------------------------------------------------------------------------
// lag_half_width  (how far either side of the predicted lag a profile looks)
// -----------------------------------------------------------------------------
// 50K view: The lag half-width a residual clock error can move the burst by over its span,
//   with margin, so a profile holds its peak for any clock within the residual.
// Detailed view: lag_margin_samples (48) + ceil(residual_ppm 1e-6 span_samples). A clock
//   still wrong by r ppm against the line moves a window's peak by up to r 1e-6 times the
//   window's distance from the burst's start, and the last window is span_samples away.
//   The margin is the harness's; no measurement of its value is recorded.
// 5th-grade view: Decide how wide a net to hold out so the ball still lands in it, even if
//   the guess of how fast it flies is a little off.
// -----------------------------------------------------------------------------
[[nodiscard]] std::size_t lag_half_width(double residual_ppm, std::size_t span_samples) noexcept
{
    return lag_margin_samples + ::modem::common::floor_to<std::size_t>(std::ceil(ppm_to_ratio_delta(residual_ppm) * static_cast<double>(span_samples)));
}

// -----------------------------------------------------------------------------
// maximum_residual_ppm  (the widest residual a search scans with full profiles)
// -----------------------------------------------------------------------------
// 50K view: The residual the workspace's lag window must serve for the search chosen.
// Detailed view: fine_1500 scans +-1500 ppm around the nominal clock in its one fine
//   search. The grid's widest scan is its fine search, +-250 ppm (grid_fine_residual_ppm,
//   one grid step) around the best start; its +-125 ppm scoring needs less. prepare()
//   sizes the rows and the transform from this value over the reference's whole extent.
// 5th-grade view: Find the biggest guessing error the search will ever allow, so the
//   workspace is built big enough once.
// -----------------------------------------------------------------------------
[[nodiscard]] double maximum_residual_ppm(ClockSearch search) noexcept
{
    return search == ClockSearch::fine_1500 ? fine_1500_ppm : grid_fine_residual_ppm;
}

// -----------------------------------------------------------------------------
// reference_extent  (the reference baseband's length: the burst and its ring-out)
// -----------------------------------------------------------------------------
// 50K view: The reference baseband's extent: the burst, then the matched filter's response
//   to its last sample, so the burst's last window is measured.
// Detailed view: reference_samples + matched_filter_taps - 1, 160 more for the front end's
//   161 taps. A burst is a preamble and whole interleaver blocks, 0.6 s each at the short
//   interleave and 4.8 s at the long (a long preamble is 4.8 s too), so the transmitter's
//   last sample ends a 0.24 s window exactly for every long-interleave length and for a
//   short-interleave burst of an odd number of blocks, and that window is measured only
//   when the filtered burst reaches past it. Cut at the last sample, every long burst lost
//   its last window: on the harness's pathsim renders, 59 profiles where the harness,
//   measuring through the transmitter tool's trailing second of silence, stacked 60, and
//   the clock 0.7 to 3.5 ppm from the harness's on the flatter 14 of 1100 bursts.
// 5th-grade view: Let the last note ring out before you stop listening, or you miss the
//   end of the song.
// -----------------------------------------------------------------------------
[[nodiscard]] std::size_t reference_extent(std::size_t reference_samples) noexcept
{
    return reference_samples + matched_filter_taps - 1U;
}

// -----------------------------------------------------------------------------
// baseband  (one signal to the complex baseband the correlations run in)
// -----------------------------------------------------------------------------
// 50K view: The complex baseband both signals are correlated in, made as the receiver's
//   front end makes it, so the reference and the capture are compared as the receiver
//   sees them.
// Detailed view: Three steps over `out`. The 1800 Hz mix: out[n] = 2 audio[n]
//   conj(carrier[n mod 80]) from the body's 80-entry carrier table (the front end's mix
//   and gain), and zeros past the audio. The matched filter: the front end's 161
//   root-raised-cosine taps (roll-off 0.35), direct form, with zero history before the
//   first sample, in place from the newest sample down so every input a tap reads is still
//   unfiltered; an `out` longer than the audio rings the filter out through the silence
//   after it (reference_extent). Unit mean power: every value times 1 / (rms + 1e-30),
//   the rms taken over all of `out` in double.
// 5th-grade view: Tune both recordings to the same station and set them to the same
//   loudness before comparing them.
// -----------------------------------------------------------------------------
void baseband(std::span<const float> audio, std::span<const float> taps, std::span<std::complex<float>> out) noexcept
{
    const auto count = out.size();
    for (std::size_t n = 0U; n < audio.size(); ++n)
    {
        out[n] = mix_gain * audio[n] * std::conj(::modem::common::at(body_carrier_table, ::modem::common::to_offset(n % body_carrier_period_samples)));
    }
    std::ranges::fill(out.subspan(audio.size()), std::complex<float>{});
    for (std::size_t n = count; n-- > 0U;)
    {
        std::complex<float> acc{};
        const auto reach = std::min(n + 1U, taps.size());
        for (std::size_t t = 0U; t < reach; ++t)
        {
            acc += taps[t] * out[n - t];
        }
        out[n] = acc;
    }
    double power = 0.0;
    for (std::size_t n = 0U; n < count; ++n)
    {
        power += widen<double>(std::norm(out[n]));
    }
    const auto scale = static_cast<float>(1.0 / (std::sqrt(power / static_cast<double>(std::max<std::size_t>(count, 1U))) + mean_floor));
    for (std::size_t n = 0U; n < count; ++n)
    {
        out[n] *= scale;
    }
}

struct LiveBounds
{
    std::size_t first{};
    std::size_t last{}; // inclusive
};

// -----------------------------------------------------------------------------
// live_bounds  (where the rebuilt burst is in its own baseband)
// -----------------------------------------------------------------------------
// 50K view: Where the rebuilt burst is in its baseband: the first and last samples above
//   the threshold.
// Detailed view: The first sample from the front and the first from the back whose
//   magnitude exceeds live_threshold (0.3 at unit mean power); nullopt when none does (a
//   reference with no signal). The first lies a few dozen samples into the burst; with the
//   ring-out the last lies about 75 samples past the transmitter's last sample. The coarse
//   alignment and every profile window start from the first. The 0.3 is the harness's; no
//   measurement of it is recorded.
// 5th-grade view: Find where the sound gets loud enough to count, once from the front and
//   once from the back.
// -----------------------------------------------------------------------------
[[nodiscard]] std::optional<LiveBounds> live_bounds(std::span<const std::complex<float>> reference) noexcept
{
    const auto above = [](const std::complex<float>& value) { return std::abs(value) > live_threshold; };
    const auto first = std::ranges::find_if(reference, above);
    if (first == reference.end())
    {
        return std::nullopt;
    }
    const auto last = std::ranges::find_if(reference | std::views::reverse, above);
    const auto first_index = to_subscript(std::distance(reference.begin(), first));
    const auto last_index = reference.size() - 1U - to_subscript(std::distance((reference | std::views::reverse).begin(), last));
    return LiveBounds{first_index, last_index};
}

// The rows of one profile set in the workspace: `rows` profiles of `lags` values each, lag
// `half` being the line's prediction.
struct ProfileSet
{
    std::size_t rows{};
    std::size_t half{};
    std::size_t lags{};
};

} // namespace

// The measurement over one prepared workspace: the basebands, the coarse alignment, the
// profiles and the searches, each a step of its own.
class TransmitClockMeasurement
{
public:
    TransmitClockMeasurement(TransmitClockWorkspace& workspace, std::span<const float> reference_audio, std::span<const float> capture_audio) noexcept
        : mWorkspace(&workspace), mReferenceAudio(reference_audio), mCaptureAudio(capture_audio)
    {
    }

    [[nodiscard]] Result<ClockEstimate> run(const CoarseWindow& window, const ClockSearchOptions& options) noexcept;

private:
    [[nodiscard]] TransmitClockWorkspace& ws() const noexcept { return *mWorkspace; }
    [[nodiscard]] std::span<const std::complex<float>> reference() const noexcept { return std::span<const std::complex<float>>{ws().mReference}.first(reference_extent(mReferenceAudio.size())); }
    [[nodiscard]] std::span<const std::complex<float>> capture() const noexcept { return std::span<const std::complex<float>>{ws().mCapture}.first(mCaptureAudio.size()); }

    // |ifft(fft(segment) conj(fft(chunk)))|^2 for the first `lags` lags, added into `into`.
    void add_correlation_power(std::span<const std::complex<float>> segment, std::span<const std::complex<float>> chunk, std::size_t fft_size, std::span<float> into) noexcept;
    [[nodiscard]] std::optional<std::int64_t> coarse_offset(std::size_t first_sample) noexcept;
    [[nodiscard]] bool profile_window(std::int64_t predicted, std::size_t reference_start, std::size_t half, std::size_t fft_size, std::span<float> row) noexcept;
    [[nodiscard]] ProfileSet profiles(double start_ratio, double residual_ppm, std::size_t stride) noexcept;
    [[nodiscard]] double stacked_peak(const ProfileSet& set, double delta) noexcept;
    [[nodiscard]] ClockEstimate fine_search(double start_ratio, double residual_ppm) noexcept;
    [[nodiscard]] ClockEstimate grid_search(double limit_ppm) noexcept;

    TransmitClockWorkspace* mWorkspace; // never null: the measurement lives inside one call
    std::span<const float> mReferenceAudio;
    std::span<const float> mCaptureAudio;
    LiveBounds mLive{};
    std::int64_t mOffset{}; // the capture index of the reference's first live sample
};

// -----------------------------------------------------------------------------
// TransmitClockWorkspace::prepare  (every buffer, sized once per burst)
// -----------------------------------------------------------------------------
// 50K view: Sizes every buffer the measurement uses for one reference length, capture
//   length, coarse span and search, so measure_transmit_clock allocates nothing.
// Detailed view: Records the keys prepared_for() compares, builds the matched filter's 161
//   taps (a failure there is critical_error: the arguments are the front end's constants)
//   and sizes the basebands, the reference to reference_extent and the capture to its
//   length. The lag window is sized for the search's widest residual over the whole extent
//   (half = lag_half_width(maximum_residual_ppm, extent), 2 half + 1 lags); the FFT plan
//   and its two scratch spans for the larger of the coarse alignment's transform
//   (fft_size_for(span + 960), 2^14 for a span of one segment) and the profiles'
//   (fft_size_for(2 half + 960)); the rows and the window times for extent / 11520 + 1
//   windows. Allocates; the measurement after it does not.
// 5th-grade view: Lay out every bowl and spoon before you start cooking, so you never stop
//   halfway to look for one.
// -----------------------------------------------------------------------------
void TransmitClockWorkspace::prepare(std::size_t reference_samples, std::size_t capture_samples, const CoarseWindow& window, const ClockSearchOptions& options)
{
    mReferenceSamples = reference_samples;
    mCaptureSamples = capture_samples;
    mSearch = options.search;
    mGridLimitPpm = options.grid_limit_ppm;
    mCoarseSpanSamples = window.span_samples;
    mTaps.resize(matched_filter_taps);
    const auto taps = ::modem::common::make_root_raised_cosine_taps(body_audio_samples_per_symbol, matched_filter_rolloff, mTaps);
    if (!taps.is_ok())
    {
        ::modem::common::critical_error(taps);
    }
    const auto extent = reference_extent(reference_samples);
    mReference.resize(extent);
    mCapture.resize(capture_samples);
    const auto half_max = lag_half_width(maximum_residual_ppm(options.search), extent);
    const auto lags_max = 2U * half_max + 1U;
    const auto plan_size = std::max(fft_size_for(mCoarseSpanSamples + chunk_samples), fft_size_for(2U * half_max + chunk_samples));
    mPlan.prepare(plan_size);
    mSegment.resize(plan_size);
    mChunk.resize(plan_size);
    mCoarseTotal.resize(mCoarseSpanSamples);
    const auto windows_max = extent / window_samples + 1U;
    mRows.resize(windows_max * lags_max);
    mTimes.resize(windows_max);
    mStack.resize(lags_max);
}

// -----------------------------------------------------------------------------
// TransmitClockWorkspace::prepared_for  (whether prepare() ran for these inputs)
// -----------------------------------------------------------------------------
// 50K view: True when the workspace was prepared for exactly these lengths, this span and
//   this search, so a call never runs on buffers sized for another burst.
// Detailed view: Compares the recorded reference and capture lengths, search, grid limit
//   and span, then the buffers themselves: the coarse total holds the span, the basebands
//   hold the reference's extent and the capture, and the plan has a size. The window's
//   first sample is not a key: one workspace serves its span wherever the window starts.
// 5th-grade view: Check the bowls are the right size before cooking with them.
// -----------------------------------------------------------------------------
bool TransmitClockWorkspace::prepared_for(std::size_t reference_samples, std::size_t capture_samples, const CoarseWindow& window, const ClockSearchOptions& options) const noexcept
{
    return mReferenceSamples == reference_samples && mCaptureSamples == capture_samples && mSearch == options.search && mGridLimitPpm == options.grid_limit_ppm &&
           mCoarseSpanSamples == window.span_samples && mCoarseTotal.size() == window.span_samples && mReference.size() == reference_extent(reference_samples) && mCapture.size() == capture_samples &&
           mPlan.size() != 0U;
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::add_correlation_power  (one chunk's correlation power, by FFT)
// -----------------------------------------------------------------------------
// 50K view: |ifft(fft(segment) conj(fft(chunk)))|^2 for the first `lags` lags, added into
//   `into`: one reference chunk correlated against a capture segment at every lag kept.
// Detailed view: Both are copied, zero-padded, into the workspace's two scratch spans of
//   fft_size, transformed forward, multiplied as A conj(B) and transformed back, so
//   a[k] = sum over n of segment[n + k] conj(chunk[n]). The callers choose fft_size at
//   least the largest lag kept plus the chunk's length, so no kept lag wraps around.
//   |a[k]|^2 is added for k < into.size(): coherent within the chunk, and a caller that
//   adds several chunks into one row sums them noncoherently.
// 5th-grade view: Slide the short piece along the long one and note how well they line up
//   at every step, using a fast trick instead of sliding by hand.
// -----------------------------------------------------------------------------
void TransmitClockMeasurement::add_correlation_power(std::span<const std::complex<float>> segment, std::span<const std::complex<float>> chunk, std::size_t fft_size, std::span<float> into) noexcept
{
    const auto a = std::span<std::complex<float>>{ws().mSegment}.first(fft_size);
    const auto b = std::span<std::complex<float>>{ws().mChunk}.first(fft_size);
    std::ranges::fill(a, std::complex<float>{});
    std::ranges::fill(b, std::complex<float>{});
    std::ranges::copy(segment, a.begin());
    std::ranges::copy(chunk, b.begin());
    ws().mPlan.forward(a);
    ws().mPlan.forward(b);
    for (std::size_t k = 0U; k < fft_size; ++k)
    {
        a[k] *= std::conj(b[k]);
    }
    ws().mPlan.inverse(a);
    for (std::size_t k = 0U; k < into.size(); ++k)
    {
        into[k] += std::norm(a[k]);
    }
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::coarse_offset  (the reference's start in the capture)
// -----------------------------------------------------------------------------
// 50K view: The capture index of the reference's first live sample: half a second of the
//   preamble, chunk by chunk, correlated against the window's span of the capture from
//   first_sample and summed in power; the lag with the most power is where chunk j of the
//   reference meets the capture.
// Detailed view: Chunk j (j < 25) is reference [first + 960 j, + 960) and its segment is
//   capture [first_sample + 960 j, + span + 960), shorter at the capture's end; each
//   chunk's power per lag (add_correlation_power, fft_size_for(span + 960)) is added into
//   one total of span lags. The chunks stop at the first that runs past either signal;
//   with none the result is nullopt (a capture too short, or a window past its end). Both
//   sides step by the same 960 samples, so a clock spreads the summed peak by its drift
//   over the half second (24 samples at 1000 ppm). The answer is first_sample plus the lag
//   of the largest total, the first of equal maxima.
// 5th-grade view: Hold the first half second of the song you expect up against the
//   recording near where it should start, and mark the spot where it matches best.
// -----------------------------------------------------------------------------
std::optional<std::int64_t> TransmitClockMeasurement::coarse_offset(std::size_t first_sample) noexcept
{
    const auto total = std::span<float>{ws().mCoarseTotal};
    std::ranges::fill(total, 0.0F);
    const auto span = ws().mCoarseSpanSamples;
    const auto fft_size = fft_size_for(span + chunk_samples);
    std::size_t chunks = 0U;
    for (std::size_t j = 0U; j < coarse_chunks; ++j)
    {
        const auto reference_start = mLive.first + j * chunk_samples;
        const auto capture_start = first_sample + j * chunk_samples;
        if (reference_start + chunk_samples > reference().size() || capture_start >= capture().size() || chunk_samples > capture().size() - capture_start)
        {
            break;
        }
        const auto segment_length = std::min(span + chunk_samples, capture().size() - capture_start);
        add_correlation_power(capture().subspan(capture_start, segment_length), reference().subspan(reference_start, chunk_samples), fft_size, total);
        ++chunks;
    }
    if (chunks == 0U)
    {
        return std::nullopt;
    }
    const auto best = std::ranges::max_element(total); // the first of equal maxima, as the harness's argmax
    return to_offset(first_sample) + widen<std::int64_t>(std::distance(total.begin(), best));
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::profile_window  (one power-delay profile)
// -----------------------------------------------------------------------------
// 50K view: One profile: twelve chunks of the reference from reference_start, each
//   correlated with the capture around where the line predicts it, summed in power over
//   the lags, then normalized to a mean of one. False when the capture does not hold the
//   window.
// Detailed view: Chunk j's segment is capture [predicted + 960 j - half, + 2 half + 960),
//   so lag `half` of the row is the line's prediction and the row holds 2 half + 1 lags.
//   A segment that starts before the capture or ends past it returns false at once, the
//   row left partial (the caller neither counts nor keeps it). After the twelve chunks
//   every lag is divided by the row's mean (plus 1e-30), so each window adds the same
//   total to the stack however strong the signal was in it.
// 5th-grade view: Listen to a quarter second of the song against the recording, write down
//   how strongly each echo arrives, then scale the list so loud and quiet moments count
//   the same.
// -----------------------------------------------------------------------------
bool TransmitClockMeasurement::profile_window(std::int64_t predicted, std::size_t reference_start, std::size_t half, std::size_t fft_size, std::span<float> row) noexcept
{
    const auto lags = row.size();
    std::ranges::fill(row, 0.0F);
    for (std::size_t j = 0U; j < window_chunks; ++j)
    {
        const auto low = predicted + to_offset(j * chunk_samples) - to_offset(half);
        const auto segment_length = 2U * half + chunk_samples;
        if (low < 0)
        {
            return false;
        }
        const auto start = to_subscript(low);
        if (start + segment_length > capture().size())
        {
            return false;
        }
        add_correlation_power(capture().subspan(start, segment_length), reference().subspan(reference_start + j * chunk_samples, chunk_samples), fft_size, row);
    }
    double sum = 0.0;
    for (const auto value : row)
    {
        sum += widen<double>(value);
    }
    const auto scale = static_cast<float>(1.0 / (sum / static_cast<double>(lags) + mean_floor));
    for (auto& value : row)
    {
        value *= scale;
    }
    return true;
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::profiles  (the profile set for one starting clock)
// -----------------------------------------------------------------------------
// 50K view: The profiles along the burst for a starting clock, one per 0.24 s window of
//   the reference (every stride-th), predicted onto the capture by that clock.
// Detailed view: The half-width is lag_half_width(residual_ppm, last - first) and the FFT
//   size fft_size_for(2 half + 960). Window w starts at reference sample
//   t = first + 11520 w, for every w whose window ends before the last live sample, and is
//   measured only when w is a multiple of `stride`. Its prediction on the capture is
//   nearbyint(offset + first + start_ratio (t - first)), the coarse alignment's offset
//   carried along the starting clock's line. A window the capture holds becomes the next
//   row, its time t - first kept for the stack; one it does not hold is skipped, and the
//   set's rows count only the kept.
// 5th-grade view: Do the quarter-second listening all along the song, each time looking
//   where a guessed speed says that part should be.
// -----------------------------------------------------------------------------
ProfileSet TransmitClockMeasurement::profiles(double start_ratio, double residual_ppm, std::size_t stride) noexcept
{
    ProfileSet set{};
    set.half = lag_half_width(residual_ppm, mLive.last - mLive.first);
    set.lags = 2U * set.half + 1U;
    const auto fft_size = fft_size_for(2U * set.half + chunk_samples);
    const auto rows = std::span<float>{ws().mRows};
    std::size_t index = 0U;
    for (std::size_t t = mLive.first; t + window_samples < mLive.last; t += window_samples, ++index)
    {
        if (index % stride != 0U)
        {
            continue;
        }
        const auto offset = static_cast<double>(t - mLive.first);
        // nearbyint rounds half to even, as the harness's round(); floor_to then only converts.
        const auto predicted = floor_to<std::int64_t>(std::nearbyint(static_cast<double>(mOffset) + static_cast<double>(mLive.first) + start_ratio * offset));
        if (profile_window(predicted, t, set.half, fft_size, rows.subspan(set.rows * set.lags, set.lags)))
        {
            ws().mTimes[set.rows] = offset;
            ++set.rows;
        }
    }
    return set;
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::stacked_peak  (the score of one clock)
// -----------------------------------------------------------------------------
// 50K view: The stacked profiles' peak for a clock `delta` away from the set's starting
//   clock: each row shifted by delta times its window's time (linear interpolation on the
//   lag axis, zero beyond it), summed, the largest lag.
// Detailed view: For row r the shift s = delta * time[r] (capture samples) splits into a
//   whole step and a fraction, and stack[i] += row[i + step] (1 - fraction) +
//   row[i + step + 1] fraction, interpolated in float and summed in double. A source lag
//   outside the row adds nothing; the row's last lag adds only when
//   the fraction is zero, having no neighbour above it. Multipath ridges are parallel, so
//   the delta that lines up one path lines up every path, and the fit never has to choose
//   a path.
// 5th-grade view: Stack the echo lists on top of each other, sliding each one a little more
//   than the one before, and see how tall the tallest pile gets.
// -----------------------------------------------------------------------------
double TransmitClockMeasurement::stacked_peak(const ProfileSet& set, double delta) noexcept
{
    const auto stack = std::span<double>{ws().mStack}.first(set.lags);
    std::ranges::fill(stack, 0.0);
    const auto last = to_offset(set.lags) - 1;
    for (std::size_t r = 0U; r < set.rows; ++r)
    {
        const auto row = std::span<const float>{ws().mRows}.subspan(r * set.lags, set.lags);
        const double shift = delta * ws().mTimes[r];
        const double whole = std::floor(shift);
        const auto fraction = static_cast<float>(shift - whole);
        const auto step = floor_to<std::int64_t>(whole);
        for (std::size_t i = 0U; i < set.lags; ++i)
        {
            const auto source = to_offset(i) + step;
            if (source < 0 || source > last)
            {
                continue;
            }
            if (source == last)
            {
                stack[i] += fraction == 0.0F ? widen<double>(at(row, source)) : 0.0;
                continue;
            }
            const auto below = at(row, source);
            const auto above = at(row, source + 1);
            stack[i] += widen<double>(below * (1.0F - fraction) + above * fraction);
        }
    }
    return *std::ranges::max_element(stack);
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::fine_search  (the straight line through the burst)
// -----------------------------------------------------------------------------
// 50K view: The straight line through the burst: 5 ppm steps over +-residual_ppm around
//   the start, then 0.1 ppm steps +-6 ppm around the best, and whether to trust it.
// Detailed view: The profiles for start_ratio, every window, with a lag window for
//   residual_ppm. With fewer than minimum_windows (4) rows the estimate is the start, not
//   converged, quality 0. Otherwise the coarse scan scores floor(2 residual / 5) + 1 deltas
//   from -residual (101 for +-250, 601 for +-1500) and the fine scan 121 deltas from 6 ppm
//   below the coarse best to 6 ppm above; each keeps its first maximum (strict >, as the
//   harness's argmax). The deltas move the ratio (received samples per reference sample)
//   by ppm / 1e6, so a negative delta is a faster transmitter, and a 0.1 ppm step of the
//   ratio is 0.1 ppm of error_ppm() to within 0.2% for clocks within +-1000 ppm. ratio =
//   start + best delta; quality = best stacked peak / rows; converged unless the reading
//   is at the outer end of all that was scanned or quality < minimum_fit_quality (2.0).
// 5th-grade view: Try many speeds a big step apart, then many tiny steps around the best
//   one, and say whether the answer looks real.
// -----------------------------------------------------------------------------
ClockEstimate TransmitClockMeasurement::fine_search(double start_ratio, double residual_ppm) noexcept
{
    ClockEstimate estimate{};
    estimate.reference_offset = mOffset + to_offset(mLive.first);
    const auto set = profiles(start_ratio, residual_ppm, 1U);
    estimate.windows = set.rows;
    estimate.ratio = ClockRatio{start_ratio};
    if (set.rows < minimum_windows)
    {
        return estimate;
    }
    double best_delta = 0.0;
    double best_score = -std::numeric_limits<double>::infinity();
    std::size_t coarse_index = 0U;
    const auto coarse_steps = floor_to<std::size_t>(2.0 * residual_ppm / coarse_step_ppm) + 1U;
    for (std::size_t i = 0U; i < coarse_steps; ++i)
    {
        const double delta = ppm_to_ratio_delta(-residual_ppm + coarse_step_ppm * static_cast<double>(i));
        const auto score = stacked_peak(set, delta);
        if (score > best_score)
        {
            best_score = score;
            best_delta = delta;
            coarse_index = i;
        }
    }
    const double coarse_best = best_delta;
    best_score = -std::numeric_limits<double>::infinity();
    std::size_t fine_index = 0U;
    const auto fine_steps = floor_to<std::size_t>(2.0 * fine_span_ppm / fine_step_ppm) + 1U;
    for (std::size_t i = 0U; i < fine_steps; ++i)
    {
        const double delta = coarse_best + ppm_to_ratio_delta(-fine_span_ppm + fine_step_ppm * static_cast<double>(i));
        const auto score = stacked_peak(set, delta);
        if (score > best_score)
        {
            best_score = score;
            best_delta = delta;
            fine_index = i;
        }
    }
    estimate.ratio = ClockRatio{start_ratio + best_delta};
    estimate.quality = static_cast<float>(best_score / static_cast<double>(set.rows));
    // A reading at the outer end of all that was scanned is where the search stopped, not
    // where the clock is (a short burst's fine search around the nominal clock ended at
    // +-256 ppm): the coarse best at its range's edge and the fine best at the same side's
    // edge, past it. Either alone is not: a coarse best at the edge with the fine best inside
    // is a peak the fine search found (the grid's step equals the residual, so a clock one
    // step from the best start lies on the edge), and a fine best at its edge with the coarse
    // best inside is a ripple the coarse scan has already bounded ( sweep).
    const bool at_low_end = coarse_index == 0U && fine_index == 0U;
    const bool at_high_end = coarse_index + 1U == coarse_steps && fine_index + 1U == fine_steps;
    estimate.converged = !at_low_end && !at_high_end && estimate.quality >= minimum_fit_quality;
    return estimate;
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::grid_search  (the clock with no estimate to start from)
// -----------------------------------------------------------------------------
// 50K view: Clocks with no estimate to start from: starting clocks every 250 ppm out to
//   +-limit, each scored on every fourth window over +-125 ppm in 10 ppm steps, then the
//   fine search +-250 ppm around the best. With no start that holds four windows, the
//   nominal clock.
// Detailed view: floor(2 limit / 250) + 1 starts from -limit (9 at the default 1000 ppm),
//   each as a ratio 1 / (1 + ppm 1e-6). A start's profiles use a +-125 ppm lag window and
//   grid_stride (4); a set left with fewer than four rows is measured again on every
//   window (a burst under 13 windows, about 3.1 s of body, otherwise scored no start),
//   and a start still under four is skipped. Its score is the best stacked peak over 26
//   deltas, -125 to +125 ppm, divided by its rows so sets of different sizes compare; the
//   first best start wins. The fine search's +-250 ppm residual is one grid step, so a
//   clock between two starts lies inside it from either.
// 5th-grade view: With no idea of the speed, try a row of speeds spread wide, pick the one
//   that matches best, then search carefully around it.
// -----------------------------------------------------------------------------
ClockEstimate TransmitClockMeasurement::grid_search(double limit_ppm) noexcept
{
    double best_ratio = 1.0;
    double best_score = -1.0;
    const auto starts = floor_to<std::size_t>(2.0 * limit_ppm / grid_step_ppm) + 1U;
    const auto scores = floor_to<std::size_t>(2.0 * grid_residual_ppm / grid_score_step_ppm) + 1U;
    for (std::size_t s = 0U; s < starts; ++s)
    {
        const double ppm = -limit_ppm + grid_step_ppm * static_cast<double>(s);
        const double ratio = 1.0 / (1.0 + ppm_to_ratio_delta(ppm));
        auto set = profiles(ratio, grid_residual_ppm, grid_stride);
        if (set.rows < minimum_windows)
        {
            // A short burst holds too few windows at the stride: every window is scored, or
            // no start would be scored at all and the search would stay at the nominal clock
            //. A longer burst keeps the stride, so its reading is unchanged.
            set = profiles(ratio, grid_residual_ppm, 1U);
        }
        if (set.rows < minimum_windows)
        {
            continue;
        }
        double score = -std::numeric_limits<double>::infinity();
        for (std::size_t d = 0U; d < scores; ++d)
        {
            score = std::max(score, stacked_peak(set, ppm_to_ratio_delta(-grid_residual_ppm + grid_score_step_ppm * static_cast<double>(d))));
        }
        score /= static_cast<double>(set.rows);
        if (score > best_score)
        {
            best_score = score;
            best_ratio = ratio;
        }
    }
    return fine_search(best_ratio, grid_fine_residual_ppm);
}

// -----------------------------------------------------------------------------
// TransmitClockMeasurement::run  (the measurement's steps, in order)
// -----------------------------------------------------------------------------
// 50K view: Basebands, the reference's live bounds, the coarse alignment, then the search
//   the options name.
// Detailed view: Both signals to baseband (the reference over its extent, the capture over
//   its length). A reference with no live sample, or a capture that holds no chunk of the
//   coarse window, is invalid_argument. mOffset is the aligned index less the first live
//   sample, so the line's prediction for reference sample t is mOffset + t at the nominal
//   clock. fine_1500 runs one fine search around the nominal clock over +-1500 ppm; grid
//   runs grid_search to +-grid_limit_ppm.
// 5th-grade view: Tune in, find where the song starts, then work out its speed.
// -----------------------------------------------------------------------------
Result<ClockEstimate> TransmitClockMeasurement::run(const CoarseWindow& window, const ClockSearchOptions& options) noexcept
{
    baseband(mReferenceAudio, ws().mTaps, std::span<std::complex<float>>{ws().mReference}.first(reference_extent(mReferenceAudio.size())));
    baseband(mCaptureAudio, ws().mTaps, std::span<std::complex<float>>{ws().mCapture}.first(mCaptureAudio.size()));
    const auto live = live_bounds(reference());
    if (!live)
    {
        return Status{StatusCode::invalid_argument, "transmit clock: the rebuilt reference carries no signal"};
    }
    mLive = *live;
    const auto offset = coarse_offset(window.first_sample);
    if (!offset)
    {
        return Status{StatusCode::invalid_argument, "transmit clock: the capture is too short to align the reference"};
    }
    mOffset = *offset - to_offset(mLive.first);
    if (options.search == ClockSearch::fine_1500)
    {
        return fine_search(1.0, fine_1500_ppm);
    }
    return grid_search(static_cast<double>(options.grid_limit_ppm));
}

// -----------------------------------------------------------------------------
// measure_transmit_clock  (the public entry: the checks, then one measurement)
// -----------------------------------------------------------------------------
// 50K view: Checks the call and runs one measurement in the prepared workspace.
// Detailed view: In order: a seed is unavailable (the seeded +-600 ppm search is designed,
//   not built: pass 1's own clock reading is not trusted until); an empty reference or
//   capture, an empty window, or one wider than maximum_coarse_span_samples (one preamble
//   segment, 9600 samples, where two of the preamble's repeats could lie) is
//   invalid_argument; a workspace not prepared for these lengths, this span and these
//   options is invalid_configuration. Then the measurement, which allocates nothing.
// 5th-grade view: Check the order is filled in properly before starting the work.
// -----------------------------------------------------------------------------
Result<ClockEstimate> measure_transmit_clock(std::span<const float> reference_audio, std::span<const float> capture_audio, const CoarseWindow& window, const ClockSearchOptions& options,
                                             TransmitClockWorkspace& workspace) noexcept
{
    if (options.seed)
    {
        return Status{StatusCode::unavailable, "transmit clock: a seeded search is not implemented (the product's clock reading is not trusted, #76)"};
    }
    if (reference_audio.empty() || capture_audio.empty())
    {
        return Status{StatusCode::invalid_argument, "transmit clock: an empty reference or capture"};
    }
    if (window.span_samples == 0U)
    {
        return Status{StatusCode::invalid_argument, "transmit clock: an empty coarse alignment window"};
    }
    if (window.span_samples > maximum_coarse_span_samples)
    {
        return Status{StatusCode::invalid_argument, "transmit clock: a coarse window wider than one preamble segment can align on the wrong repeat (#92)"};
    }
    if (!workspace.prepared_for(reference_audio.size(), capture_audio.size(), window, options))
    {
        return Status{StatusCode::invalid_configuration, "transmit clock: the workspace was prepared for other lengths or options"};
    }
    TransmitClockMeasurement measurement{workspace, reference_audio, capture_audio};
    return measurement.run(window, options);
}

} // namespace modem::m110a

#endif // M110_BODY_RECEIVER_CIR_ENGINE
