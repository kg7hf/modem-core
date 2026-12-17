// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Golay(24,12) tests: the executable form of MIL-STD-188-141D Appendix A / FED-STD-1045A
// section A.5.2.2 and the golden vectors in core/MIL-STD-188-141D/M110-141D-2G-ALE-standards-facts.md
// section 6. If these pass, the clean-room encoder is bit-identical to the standard's code.
// Ported to Catch2 from the m141 test_support runner: one case per former section, the
// same checks in the same order.

#include "modem/m141/fec/golay.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace
{

using ::modem::m141::golay_decode;
using ::modem::m141::golay_encode;
using ::modem::m141::golay_max_correctable;
using ::modem::m141::GolayDecode;

struct EncodeVector
{
    std::uint16_t data;
    std::uint32_t codeword;
};

// The standard's own vector plus the 13 oracle-computed codewords cross-checked
// against five independent implementation tables and g(x) (standards-facts section 6.1).
constexpr std::array<EncodeVector, 14> encode_vectors{{
    {0x000U, 0x000000U}, // zero word
    {0xD15U, 0xD15566U}, // FED-STD-1045A Fig. 11 / MIL-STD-188-141D Fig. A-8 (the standard's example)
    {0x001U, 0x0015C7U}, // P row 12 (W12)
    {0x800U, 0x800AE3U}, // P row 1 (W1) == g(x)
    {0xFFFU, 0xFFFFFFU}, // all-ones is a codeword
    {0x555U, 0x5559E8U}, // family fingerprint
    {0xAAAU, 0xAAA617U}, // complement of 0x5559E8
    {0x005U, 0x005719U},
    {0x0CDU, 0x0CD811U},
    {0x54EU, 0x54E966U},
    {0x123U, 0x12310BU},
    {0xABCU, 0xABC43CU},
    {0x3A7U, 0x3A7227U},
    {0x7F0U, 0x7F0C34U},
}};

// The 32-entry check self-test table: check(data) for data = 0x000 .. 0x01F
// (standards-facts section 6.1). check == codeword & 0xFFF.
constexpr std::array<std::uint16_t, 32> check_table{{
    0x000U, 0x5C7U, 0xB8DU, 0xE4AU, 0x2DEU, 0x719U, 0x953U, 0xC94U, 0x5BCU, 0x07BU, 0xE31U, 0xBF6U, 0x762U, 0x2A5U, 0xCEFU, 0x928U,
    0xB78U, 0xEBFU, 0x0F5U, 0x532U, 0x9A6U, 0xC61U, 0x22BU, 0x7ECU, 0xEC4U, 0xB03U, 0x549U, 0x08EU, 0xC1AU, 0x9DDU, 0x797U, 0x250U,
}};

} // namespace

TEST_CASE("Golay encodes the standard's vector and the 13 cross-checked codewords", "[m141][golay]")
{
    for (const auto& vector : encode_vectors)
    {
        const std::uint32_t codeword = golay_encode(vector.data);
        CHECK(codeword == vector.codeword);
        CHECK((codeword >> 12U) == vector.data); // systematic: data in the high 12 bits
        CHECK(std::popcount(codeword) % 2 == 0); // every codeword is even weight (extended parity)
    }
}

TEST_CASE("Golay encodes the 32-entry check self-test table", "[m141][golay]")
{
    for (std::uint16_t data = 0U; data < check_table.size(); ++data)
    {
        CHECK((golay_encode(data) & 0x0FFFU) == check_table[data]);
    }
}

TEST_CASE("Golay is the 0xAE3 ALE code, not the 0xC75 family", "[m141][golay]")
{
    CHECK((golay_encode(0x800U) & 0x0FFFU) == 0x0AE3U);
    CHECK((golay_encode(0x555U) & 0x0FFFU) == 0x09E8U);
    CHECK((golay_encode(0x800U) & 0x0FFFU) != 0x0C75U);
    CHECK((golay_encode(0x555U) & 0x0FFFU) != 0x0D0DU); // the MMDVM/0xC75 layout value
}

TEST_CASE("Golay corrects 0 to 3 injected errors and detects 4", "[m141][golay]")
{
    // Flip sets from standards-facts section 6.3 (bit indices, 0 = LSB).
    for (const auto& vector : encode_vectors)
    {
        const std::uint32_t base = vector.codeword;
        const GolayDecode clean = golay_decode(base);
        CHECK(clean.corrected);
        CHECK(clean.errors == 0U);
        CHECK(clean.data == vector.data);
        const std::array<std::uint32_t, 4> single_and_triple_masks{{
            (1U << 0U),                            // {0}
            (1U << 23U),                           // {23}
            (1U << 0U) | (1U << 7U) | (1U << 15U), // {0,7,15}
            (1U << 5U) | (1U << 6U) | (1U << 7U),  // {5,6,7}
        }};

        for (const std::uint32_t mask : single_and_triple_masks)
        {
            const GolayDecode decoded = golay_decode(base ^ mask);
            CHECK(decoded.corrected);
            CHECK(decoded.errors == std::popcount(mask));
            CHECK(decoded.data == vector.data);
        }

        // Four errors: detected but uncorrectable - never a wrong data word.
        const std::uint32_t four = (1U << 0U) | (1U << 1U) | (1U << 2U) | (1U << 3U);
        const GolayDecode quad = golay_decode(base ^ four);
        CHECK(!quad.corrected);
        CHECK(quad.errors == golay_max_correctable + 1U);
    }
}

TEST_CASE("Golay corrects the standards-facts syndrome worked example", "[m141][golay]")
{
    // Received data 0x004, check 0x719 -> one error in W12, corrected data 0x005, count 1.
    const GolayDecode syndrome_example = golay_decode((0x004U << 12U) | 0x719U);
    CHECK(syndrome_example.corrected);
    CHECK(syndrome_example.errors == 1U);
    CHECK(syndrome_example.data == 0x005U);
}
