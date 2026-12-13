// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// =============================================================================
// burst_reference - the body symbols a decode implies (the re-encode screen): the
// decoded octets framed with the EOM and the flush, encoded block by block through
// one continuous K=7 encoder state as the transmitter does, and mapped to 8-PSK.
// Beside the symbols, a mask of the known (probe) symbols, so a channel can be
// measured on the probes alone and the data symbols judged alone: at 600 bps half
// of every frame is probes, so a wrong decode still agrees with half of the body.
// -----------------------------------------------------------------------------
// Symbol k of the reference is body symbol k of the transmission: the symbol the
// receiver's burst tap reports at index first_body_symbol + k. The octets are a
// decode's; they are ciphertext and are read as bits only.
// Host-only (M110_BODY_RECEIVER_CIR_ENGINE): it came out of the campaign tools
// with the re-encode screen (reencode_screen.hpp).
// =============================================================================
#pragma once

#include "modem/common/status.hpp"
#include "modem/common/types.hpp"
#include "modem/m110a/body_waveform.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace modem::m110a
{

struct BurstReference
{
    BodyBlockPlan plan{};
    // Framed body blocks: the payload, the EOM and the flush, padded to whole blocks.
    std::size_t blocks{};
    // blocks * plan.transmitted_symbols unit-magnitude 8-PSK symbols, body symbol k at [k].
    std::vector<::modem::common::IQSample> symbols;
    // 1 where symbol k is a known probe, 0 where it carries data. The 75 bps
    // mode has no probes: every entry is 0.
    std::vector<std::uint8_t> known;
    std::size_t known_symbols{};
};

// The encoder's block buffers, kept by a caller that builds reference after reference
// so only the first one allocates.
struct BurstReferenceScratch
{
    std::vector<std::uint8_t> framed;
    std::vector<std::uint8_t> coded;
    std::vector<std::uint8_t> interleaver_matrix;
    std::vector<std::uint8_t> interleaved;
    std::vector<std::uint8_t> tribits;
};

// The reference for a mode and a decode, into a reference and a scratch the caller keeps:
// neither grows once it has held a burst of this size. invalid_configuration for a rate
// that is not a serial-tone body mode; the encoder's own status otherwise.
[[nodiscard]] ::modem::common::Status make_burst_reference(BodyMode mode, std::span<const std::uint8_t> octets, BurstReference& reference, BurstReferenceScratch& scratch) noexcept;
[[nodiscard]] ::modem::common::Result<BurstReference> make_burst_reference(BodyMode mode, std::span<const std::uint8_t> octets) noexcept;

// The reference of a burst whose octets are not known: at least `blocks` body blocks of
// a payload of zeros. The probes do not depend on the data (a known value scrambled by
// the frame's position), so the known symbols are right whatever was sent; the data
// symbols are not, and a caller reads the probes alone.
[[nodiscard]] ::modem::common::Result<BurstReference> make_probe_reference(BodyMode mode, std::size_t blocks) noexcept;

// The preamble a mode transmits, as unit-magnitude 8-PSK symbols: every one known (3
// segments of 480 symbols, 24 for the long interleave). The last `segments` of them
// (the countdown counting down from that length): what a stream holds when its start
// is a later segment boundary of the preamble, or when a transmitter sends fewer than
// the standard's count. 0 = the mode's.
[[nodiscard]] ::modem::common::Result<std::vector<::modem::common::IQSample>> make_preamble_symbols(BodyMode mode, std::size_t segments = 0U) noexcept;
constexpr std::size_t preamble_segment_symbols = 480U; // 15 channel symbols of 32 chips

} // namespace modem::m110a
