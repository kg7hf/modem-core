// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// transmission_end - where a burst's transmission ends in the captured audio.
// =============================================================================
// When the live receiver cannot relock after a capture gap it releases the burst at
// the gap, seconds before the transmission ends. The gap
// repair needs the whole burst, its EOM included, so the worker watches the capture
// for the end: the energy in the waveform's band falls from the burst's level to the
// line's. Moved into the core by; kept free of the worker's threads and buffers so the tests can pin it.
// =============================================================================
#pragma once

#include <cstddef>
#include <optional>
#include <span>

namespace modem::m110a
{

// The mean energy of captured audio in the waveform's band: mixed down from the
// 1800 Hz carrier and averaged over one symbol (20 samples at 48 kHz), a low-pass
// whose first nulls sit 2400 Hz either side of the carrier, so the signal passes and a
// sound card's hiss far from it mostly does not. 0 for an empty span.
[[nodiscard]] float band_energy(std::span<const float> samples) noexcept;

// Decides, window by window after the receiver's release, when the transmission has
// ended: once quiet_windows windows in a row read under the threshold. With the line's
// energy before the burst measured, the threshold sits halfway, in decibels, between it
// and the burst's own, and never below a twentieth of the burst's (13 dB under it), so
// a line of digital silence still has one. Without it (a capture that starts with the
// burst), the threshold sits 3 dB under the burst: the line after the burst carries the
// noise the burst carried, so the energy falls by at least that once the signal stops.
// A fade dips under either for a moment; quiet_windows windows of a quarter second
// each ride through that.
class TransmissionEnd
{
public:
    TransmissionEnd(std::optional<float> line_energy, float burst_energy, std::size_t quiet_windows) noexcept;

    // The burst stands clear of the line (by at least 2 dB, when the line is known): an
    // end can be told.
    [[nodiscard]] bool usable() const noexcept;
    [[nodiscard]] float threshold() const noexcept { return mThreshold; }

    // One window's band energy; true once quiet_windows in a row have read under the
    // threshold. The run's first window is where the transmission ended.
    bool observe(float window_energy) noexcept;
    [[nodiscard]] std::size_t quiet_run() const noexcept { return mQuietRun; }

private:
    std::optional<float> mLineEnergy;
    float mBurstEnergy{};
    float mThreshold{};
    std::size_t mQuietWindows{};
    std::size_t mQuietRun{};
};

} // namespace modem::m110a
