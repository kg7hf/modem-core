// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

#include "modem/common/status.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace modem::common
{

enum class DiagnosticLevel : std::uint8_t
{
    error,
    warning,
    info,
    debug,
    trace,
    off
};
enum class DiagnosticCategory : std::uint8_t
{
    all,
    host,
    session,
    audio,
    dte,
    module,
    dsp
};
enum class DiagnosticDelivery : std::uint8_t
{
    disabled,
    accepted,
    dropped,
    invalid
};

// Source-level optional service, NOT the frozen C module ABI. All record data
// is owned by value. The caller supplies monotonic time; the core reads no clock.
struct DiagnosticRecord
{
    std::uint64_t sequence{};
    std::uint64_t control_time_us{};
    std::uint64_t sample_position{};
    std::uint64_t session{};
    std::uint64_t request{};
    std::uint32_t message_id{};
    DiagnosticLevel level{DiagnosticLevel::info};
    DiagnosticCategory category{DiagnosticCategory::host};
    bool sample_position_valid{};
    std::array<char, 96U> message{};
};

// The host's diagnostic consumer. A typed interface rather than a function
// pointer plus void* context, so the consumer is never recovered by a cast;
// this service never crosses the C ABI, and void* lives only at that edge
// (modem/api). try_emit copies the record (it is owned by value) and must not
// block. enabled() filters before a record is built; a target that keeps the
// default accepts every level and category.
class DiagnosticTarget
{
public:
    [[nodiscard]] virtual DiagnosticDelivery try_emit(const DiagnosticRecord& record) noexcept = 0;

    [[nodiscard]] virtual bool enabled(DiagnosticLevel /*level*/, DiagnosticCategory /*category*/) noexcept { return true; }

protected:
    DiagnosticTarget() = default;
    DiagnosticTarget(const DiagnosticTarget&) = default;
    DiagnosticTarget& operator=(const DiagnosticTarget&) = default;
    ~DiagnosticTarget() = default;
};

// A small value binding: the target (nullptr = no diagnostics service, so a
// default-constructed binding is absent) and how it may be used.
struct DiagnosticService
{
    DiagnosticTarget* target{};
    // False means callers MUST NOT use this binding on an ISR/sample/DMA path.
    bool real_time_safe{};

    [[nodiscard]] bool accepts(DiagnosticLevel level, DiagnosticCategory category) const noexcept { return target != nullptr && target->enabled(level, category); }

    [[nodiscard]] DiagnosticDelivery emit(const DiagnosticRecord& record) const noexcept { return accepts(record.level, record.category) ? target->try_emit(record) : DiagnosticDelivery::disabled; }
};

// Single-owner fixed storage. Host adapters serialize it; it is not a new
// lock-free MPSC queue. Diagnostic loss never consumes functional-event credit.
class DiagnosticQueue
{
public:
    static constexpr std::size_t capacity = 128U;

    [[nodiscard]] DiagnosticDelivery push(const DiagnosticRecord& record) noexcept
    {
        if (record.level >= DiagnosticLevel::off || record.category <= DiagnosticCategory::all || record.category > DiagnosticCategory::dsp)
        {
            return DiagnosticDelivery::invalid;
        }

        if (mCount == mRecords.size())
        {
            ++mDropped;
            return DiagnosticDelivery::dropped;
        }

        mRecords[(mHead + mCount) % mRecords.size()] = record;
        ++mCount;
        return DiagnosticDelivery::accepted;
    }

    [[nodiscard]] Result<DiagnosticRecord> pop() noexcept
    {
        if (mCount == 0U)
        {
            return Status{StatusCode::unavailable, "No diagnostic record"};
        }

        const auto result = mRecords[mHead];
        mHead = (mHead + 1U) % mRecords.size();
        --mCount;
        return result;
    }

    [[nodiscard]] std::uint64_t dropped() const noexcept { return mDropped; }

private:
    std::array<DiagnosticRecord, capacity> mRecords{};
    std::size_t mHead{};
    std::size_t mCount{};
    std::uint64_t mDropped{};
};

static_assert(std::is_trivially_copyable_v<DiagnosticRecord>);

} // namespace modem::common
