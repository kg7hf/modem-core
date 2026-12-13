// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once
#include "modem/common/status.hpp"
#include "modem/common/types.hpp"

#include "modem/m141/aqc/aqc_word.hpp"
#include "modem/m141/words/ale_frame.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>

// =============================================================================
// aqc_frame.hpp - AQC-ALE (A.5.8, optional) frame builders
// =============================================================================
// The AQC frame is an Ale2GFrame of AQC words (aqc_word.hpp), fed to the SAME
// ale_encode_frame / 8-FSK path as baseline - only the word encoding differs. These
// builders lay out the core AQC linking frames (A.5.8.2): the unit call, its response and
// acknowledgment, and the sounding. Every address is the two-word over-the-air form
// (A.5.8.1.3.4): the first three characters under TO/TIS/TWAS/INLINK, the last three under
// PART2, '@'-stuffed to six.
//
// Data Exchange (A.5.8.1.5, table A-XXXVIII): these builders set the fields that shape the
// frame and give AQC its headline benefit - end-of-call detection without a last-word
// timeout - namely DE(2) "number of TOs left in the calling cycle" on a call's TO words and
// DE(7) "number of TIS/TWAS left in the sound" on a sounding's TWAS words, both counting
// down to 1 and held at 15 until they can decrement (A.5.8.1.5.7), plus DE(1) "no data
// available" (all ones) on a call's conclusion. Until measurements and resource selection
// are supplied, DE(3) is undeclared traffic (15), DE(4) is no local-noise data (15), and
// DE(6) is no measurement (15). Table A-XLII then requires the receiver to ignore DE(5),
// which stays zero with its spare bit clear. Zero is not an unknown BER or LQA score.
//
// AQC group calls do not exist (A.5.8.1.4.3, "not applicable to AQC-ALE"). AllCall and
// AnyCall addresses are the baseline three-character pattern in BOTH words (A.5.8.1.4.4/.5,
// e.g. global AllCall TO-@?@ / PART2-@?@): aqc_add_address replicates a three-character Table
// A-XI special pattern into both words rather than '@'-stuffing it, so a broadcast target is
// carried correctly (aqc_build_allcall_probe / _anycall_probe / _starnet_probe build these).
// =============================================================================

namespace modem::m141
{

// DE(1) "no data available": all four bits set (table A-XXXVIII, A.5.8.1.5.1).
inline constexpr std::uint32_t aqc_de_no_data = 0x0FU;

// The DE(2)/DE(7) countdowns are a 4-bit field, so they saturate at 15 and are held there
// until the true count can decrement to 14 (A.5.8.1.5.7).
inline constexpr std::uint8_t aqc_countdown_max = 15U;

// Append an AQC address (1..6 characters) in its two-word over-the-air form (A.5.8.1.3.4):
// the first three characters under `first_preamble` (TO / TIS / TWAS / INLINK) then the last
// three under PART2, '@'-stuffed to six. `de_first` and `de_part2` are the two words' Data
// Exchange nibbles. Rejects an empty or over-long address, or one containing a character
// outside the AQC ordinal set (table A-XXXVI).
[[nodiscard]] ::modem::common::Status aqc_add_address(Ale2GFrame& frame, std::string_view address, Ale2GWordType first_preamble, std::uint32_t de_first, std::uint32_t de_part2) noexcept;

// A unit call (A.5.8.2.1 / A.5.8.2.2): the `target` address repeated `scanning_words` times
// for the calling cycle - each TO word carrying DE(2), the count of TO words still to come in
// the calling cycle (down to 1 at the last) - then the conclusion, `source` concluded TIS
// (invites a response) or TWAS (rejects one), the TIS carrying DE(1). `scanning_words` >= 1.
[[nodiscard]] ::modem::common::Status aqc_build_call(Ale2GFrame& frame, std::string_view target, std::string_view source, std::size_t scanning_words, Ale2GWordType conclusion) noexcept;

// A response to a unit call (A.5.8.2.2): TO the `caller`, then the conclusion as `responder`,
// TIS to link or TWAS to reject. No scanning call - the caller is stopped and listening.
[[nodiscard]] ::modem::common::Status aqc_build_reply(Ale2GFrame& frame, std::string_view caller, std::string_view responder, Ale2GWordType conclusion) noexcept;

// The acknowledgment (A.5.8.2.2): the conclusion section only - `source` concluded TIS or
// TWAS. "In the Acknowledgement frame, only the conclusion section shall be sent."
[[nodiscard]] ::modem::common::Status aqc_build_ack(Ale2GFrame& frame, std::string_view source, Ale2GWordType conclusion) noexcept;

// A sounding (A.5.8.2.6): the `source` address repeated `address_pairs` times as TWAS / PART2
// pairs, each TWAS carrying DE(7), the count of TIS/TWAS words still to come in the sounding
// (down to 1, held at 15 until it can decrement). `address_pairs` >= 1.
[[nodiscard]] ::modem::common::Status aqc_build_sounding(Ale2GFrame& frame, std::string_view source, std::size_t address_pairs) noexcept;

// Broadcast / net call PROBES (A.5.8.2.3/.4/.5, figures A-54/A-55/A-56). Structurally each is a
// unit call whose target is a special/broadcast address: aqc_add_address replicates the 3-character
// pattern into both words. AllCall (@?@ global, @A@ selective) requests no response - a hearer stops
// and listens; AnyCall (@@?, @@A, @AB) and StarNet request slotted responses. Each validates the
// target's address KIND before building; the responders / slot timing are the link layer's job.
[[nodiscard]] ::modem::common::Status aqc_build_allcall_probe(Ale2GFrame& frame, std::string_view allcall_address, std::string_view source, std::size_t scanning_words,
                                                              Ale2GWordType conclusion = Ale2GWordType::tis) noexcept;
[[nodiscard]] ::modem::common::Status aqc_build_anycall_probe(Ale2GFrame& frame, std::string_view anycall_address, std::string_view source, std::size_t scanning_words,
                                                              Ale2GWordType conclusion = Ale2GWordType::tis) noexcept;
[[nodiscard]] ::modem::common::Status aqc_build_starnet_probe(Ale2GFrame& frame, std::string_view starnet_address, std::string_view source, std::size_t scanning_words,
                                                              Ale2GWordType conclusion = Ale2GWordType::tis) noexcept;

} // namespace modem::m141
