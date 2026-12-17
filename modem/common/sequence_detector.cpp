// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Fixed-channel instantiation for the M110A sequence detector.
#include "modem/common/sequence_detector.hpp"

namespace modem::common
{

template Status detect_sequence<FixedCirChannel>(const FixedCirChannel&, const SequenceDetectorGeometry&, SequenceDetectorScratch, std::span<std::uint8_t>, std::span<float>) noexcept;

} // namespace modem::common
