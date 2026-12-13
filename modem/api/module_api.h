// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

#pragma once

/* Draft 0.5 executable contract. Not a frozen production modem ABI. */
#ifndef M110_MODULE_API_H
#define M110_MODULE_API_H

#include <stdint.h>

#if defined(_WIN32)
#define M110_MODULE_CALL __cdecl
#else
#define M110_MODULE_CALL
#endif
/* NOLINTBEGIN(modernize-use-using): a C header; typedef is the only spelling C has. */
#if defined(__cplusplus)
#define M110_MODULE_NOEXCEPT noexcept
extern "C" {
#else
#define M110_MODULE_NOEXCEPT
#endif

typedef uint32_t m110_module_status;
#define M110_MODULE_OK UINT32_C(0)
#define M110_MODULE_INVALID UINT32_C(1)
#define M110_MODULE_UNSUPPORTED UINT32_C(2)
#define M110_MODULE_BUSY UINT32_C(3)
#define M110_MODULE_STALE UINT32_C(4)
#define M110_MODULE_NOT_RUNNING UINT32_C(5)
#define M110_MODULE_INTERRUPTED UINT32_C(6)
#define M110_MODULE_ABI_MISMATCH UINT32_C(7)

#define M110_MODULE_ABI_MAJOR UINT32_C(0)
#define M110_MODULE_ABI_MINOR UINT32_C(5)
#define M110_MODULE_CAP_SYNC_F32 UINT32_C(1)
#define M110_MODULE_CAP_SERIAL_OWNER UINT32_C(2)
#define M110_MODULE_CAP_CONTROL_DIAGNOSTICS UINT32_C(4)
/* Optional data-plane capabilities follow. No real-time diagnostic,
 * production-family availability or radio-operation capability is implied. */

#define M110_MODULE_START UINT32_C(1)
#define M110_MODULE_SET_GAIN UINT32_C(2)
#define M110_MODULE_STOP UINT32_C(3)
#define M110_MODULE_EVENT_COMMITTED UINT32_C(1)
#define M110_MODULE_EVENT_COMPLETED UINT32_C(2)
#define M110_MODULE_EVENT_CANCELLED UINT32_C(3)
#define M110_MODULE_EVENT_FAILED UINT32_C(4)
#define M110_MODULE_EVENT_GAP UINT32_C(5)
#define M110_MODULE_EVENT_CLOCK_FAULT UINT32_C(6)
#define M110_MODULE_EVENT_RETRY_STOP UINT32_C(7)
#define M110_MODULE_EVENT_REQUIRED UINT32_C(1)
#define M110_MODULE_TIME_REARM UINT32_C(1)
#define M110_MODULE_STREAM_START UINT32_C(1)
#define M110_MODULE_GAP_KNOWN UINT32_C(2)
#define M110_MODULE_GAP_UNKNOWN UINT32_C(4)

#define M110_MODULE_CAP_PAYLOAD UINT32_C(8)
#define M110_MODULE_PAYLOAD_DISABLED UINT32_C(0)
#define M110_MODULE_PAYLOAD_FINITE UINT32_C(1)
#define M110_MODULE_PAYLOAD_CONTINUOUS UINT32_C(2)
#define M110_MODULE_PAYLOAD_FRAGMENT UINT32_C(1)
#define M110_MODULE_PAYLOAD_EOM UINT32_C(2)
#define M110_MODULE_PAYLOAD_INTERRUPTED UINT32_C(4)

typedef struct m110_module_payload_configuration
{
    uint32_t struct_size;
    uint32_t mode;
    uint64_t stream;
    uint64_t finite_bytes;
} m110_module_payload_configuration;

/* Copied records, never borrowed module storage. valid_bytes is a byte count,
 * not buffer capacity. EOM/interrupted terminals contain zero valid bytes;
 * their offset is the exact emitted prefix length. Sample starvation/Stop is
 * interruption, never EOM. Sequence and stream IDs identify ordered delivery. */
typedef struct m110_module_payload
{
    uint32_t struct_size;
    uint32_t version;
    uint32_t flags;
    uint32_t status;
    uint64_t sequence;
    uint64_t session;
    uint64_t stream;
    uint64_t sample_epoch;
    uint64_t offset;
    uint32_t valid_bytes;
    uint32_t reserved;
    uint8_t bytes[16];
} m110_module_payload;

typedef void* m110_module_handle;

typedef struct m110_module_token
{
    uint64_t session;
    uint64_t request;
} m110_module_token;

/* The host supplies time; modules never own a timer thread or read a clock.
 * REARM requires a new clock epoch after a reported clock discontinuity. */
typedef struct m110_module_time
{
    uint32_t struct_size;
    uint32_t flags;
    uint64_t epoch;
    uint64_t microseconds;
} m110_module_time;

typedef struct m110_module_diagnostic
{
    uint32_t struct_size;
    uint32_t message_id;
    m110_module_token token;
    uint64_t control_us;
    char text[48];
} m110_module_diagnostic;

/* Copied at create. Context and function code live until successful destroy.
 * Called only by serialized control operations, never process_samples.
 * emit returns 0 if delivered; other results mean diagnostic loss only. */
typedef struct m110_module_diagnostics
{
    uint32_t struct_size;
    uint32_t reserved;
    void* context;
    uint32_t (M110_MODULE_CALL* enabled)(void*) M110_MODULE_NOEXCEPT;
    uint32_t (M110_MODULE_CALL* try_emit)(void*, const m110_module_diagnostic*) M110_MODULE_NOEXCEPT;
} m110_module_diagnostics;

typedef struct m110_module_configuration
{
    uint32_t struct_size;
    uint32_t sample_rate_hz;
    uint32_t maximum_frames;
    uint32_t partial_limit_frames;
    uint32_t command_delay_ticks;
    uint32_t stop_failures;
    uint32_t control_resolution_us;
    uint32_t maximum_tick_gap_us;
} m110_module_configuration;

typedef struct m110_module_command
{
    uint32_t struct_size;
    uint32_t kind;
    m110_module_token token;
    uint32_t gain_milli;
    uint32_t reserved;
} m110_module_command;

/* All counts/positions are mono float frames, not bytes or capacity.
 * Borrowed only during process_samples. Non-overlapping buffers or exact
 * in-place processing are allowed; partial overlap is rejected.
 * The fixture produces one output per consumed input, not a waveform modem.
 * Unknown loss starts a new sample epoch. No EOF implies an EOM. */
typedef struct m110_module_samples
{
    uint32_t struct_size;
    uint32_t flags;
    uint64_t stream_epoch;
    uint64_t first_frame;
    uint64_t lost_frames;
    const float* input;
    float* output;
    uint32_t input_frames;
    uint32_t output_capacity_frames;
} m110_module_samples;

typedef struct m110_module_sample_result
{
    uint32_t struct_size;
    uint32_t consumed_frames;
    uint32_t produced_frames;
    uint32_t reserved;
} m110_module_sample_result;

#define M110_MODULE_CAP_ASYNC_F32 UINT32_C(16)
#define M110_MODULE_LEASE_COMPLETED UINT32_C(1)
#define M110_MODULE_LEASE_CANCELLED UINT32_C(2)
#define M110_MODULE_LEASE_INTERRUPTED UINT32_C(3)
#define M110_MODULE_LEASE_FAILED UINT32_C(4)

/* Admission copies this descriptor, not its sample storage. Both sample ranges
 * remain exclusively lent until the matching copied return is polled. A rejected
 * admission retains nothing. IDs increase independently of command IDs.
 * All calls still belong to the serialized worker, never an ISR/callback. */
typedef struct m110_module_sample_lease
{
    uint32_t struct_size;
    uint32_t reserved;
    m110_module_token token;
    m110_module_samples samples;
} m110_module_sample_lease;

typedef struct m110_module_lease_return
{
    uint32_t struct_size;
    uint32_t version;
    m110_module_token token;
    uint64_t sequence;
    uint32_t disposition;
    uint32_t status;
    uint32_t consumed_frames;
    uint32_t produced_frames;
} m110_module_lease_return;



#define M110_MODULE_CAP_DIRECTIONAL_F32 UINT32_C(32)
#define M110_MODULE_MODE_RX UINT32_C(1)
#define M110_MODULE_MODE_TX UINT32_C(2)
#define M110_MODULE_MODE_HALF_DUPLEX UINT32_C(4)
#define M110_MODULE_EVENT_TX_GENERATED UINT32_C(8)
#define M110_MODULE_TX_RENDER_GENERATED UINT32_C(1)
#define M110_MODULE_PLAYBACK_QUIESCED UINT32_C(1)

/* Stable family-scoped IDs, not combo-box indices. Enumeration copies records.
 * Individual direction capacities/rates are not assumed equal. */
typedef struct m110_module_mode_descriptor
{
    uint32_t struct_size;
    uint32_t version;
    uint32_t flags;
    uint32_t reserved;
    char mode_id[16];
    char display_name[48];
    uint32_t rx_sample_rate_hz;
    uint32_t tx_sample_rate_hz;
    uint32_t rx_maximum_frames;
    uint32_t tx_maximum_frames;
    uint32_t maximum_tx_payload_bytes;
    uint32_t reserved_tail;
} m110_module_mode_descriptor;

typedef struct m110_module_rx_samples
{
    uint32_t struct_size;
    uint32_t flags;
    uint64_t stream_epoch;
    uint64_t first_frame;
    uint64_t lost_frames;
    const float* input;
    uint32_t input_frames;
    uint32_t reserved;
} m110_module_rx_samples;

/* Payload bytes are copied on successful admission. The request and its bytes
 * can immediately go away. One TX is outstanding through host playback report.
 * Request IDs share the control-command sequence; stream epochs never repeat.
 * Rendered samples remain host-owned; neither admission nor generation is a
 * playback/radio completion. The host drives preparation outside sample calls. */
typedef struct m110_module_tx_request
{
    uint32_t struct_size;
    uint32_t payload_bytes;
    m110_module_token token;
    uint64_t stream_epoch;
    char mode_id[16];
    const uint8_t* payload;
} m110_module_tx_request;

typedef struct m110_module_tx_samples
{
    uint32_t struct_size;
    uint32_t output_capacity_frames;
    m110_module_token token;
    uint64_t stream_epoch;
    uint64_t first_frame;
    float* output;
} m110_module_tx_samples;

typedef struct m110_module_tx_result
{
    uint32_t struct_size;
    uint32_t produced_frames;
    uint32_t flags;
    uint32_t reserved;
    uint64_t total_generated_frames;
} m110_module_tx_result;

/* A terminal host report, delivered on the serialized owner, not by the driver
 * callback. QUIESCED asserts that playback has no remaining work for this TX.
 * OK requires the complete generated frame count; INTERRUPTED permits a valid
 * played prefix. This is not a claim about PTT, radio execution or reception. */
typedef struct m110_module_tx_playback
{
    uint32_t struct_size;
    uint32_t flags;
    m110_module_token token;
    uint64_t stream_epoch;
    uint64_t played_frames;
    uint32_t status;
    uint32_t reserved;
} m110_module_tx_playback;

#define M110_MODULE_CAP_RX_DELIVERY UINT32_C(64)
#define M110_MODULE_RX_INCREMENTAL UINT32_C(1)
#define M110_MODULE_RX_BLOCK UINT32_C(2)
#define M110_MODULE_RX_MESSAGE UINT32_C(3)
#define M110_MODULE_RX_COPIED_RESULTS UINT32_C(1)
#define M110_MODULE_RX_SIMULATED_WORKER UINT32_C(2)
#define M110_MODULE_RX_UNIT_READY UINT32_C(1)
#define M110_MODULE_RX_DATA UINT32_C(2)
#define M110_MODULE_RX_UNIT_END UINT32_C(3)
#define M110_MODULE_RX_TERMINAL UINT32_C(4)
#define M110_MODULE_RX_MESSAGE_VALIDATED UINT32_C(1)
#define M110_MODULE_RX_END_COMPLETE UINT32_C(0)
#define M110_MODULE_RX_END_CANCELLED UINT32_C(1)
#define M110_MODULE_RX_END_STOPPED UINT32_C(2)
#define M110_MODULE_RX_END_GAP UINT32_C(3)
#define M110_MODULE_RX_END_CLOCK UINT32_C(4)
#define M110_MODULE_RX_END_DECODE_FAILED UINT32_C(5)

typedef struct m110_module_rx_profile
{
    uint32_t struct_size;
    uint32_t version;
    uint32_t delivery_model;
    uint32_t capabilities;
    uint32_t maximum_input_frames;
    uint32_t maximum_retained_frames;
    uint32_t maximum_message_bytes;
    uint32_t maximum_decode_units;
    uint32_t maximum_transfer_bytes;
    uint32_t maximum_delay_steps;
    char mode_id[16];
} m110_module_rx_profile;

/* Fixture-only framing: message_frames is an explicit synthetic message size,
 * not EOF. All models map one retained float to one byte. Blocks are 16 frames;
 * incremental units contain up to 8; message units retain the entire message.
 * fail_decode_unit is zero for success, or the synthetic failing unit number.
 * Configure stopped after the base configuration. Reception IDs monotonically
 * increase in a separate RX namespace, independent of control-command IDs. */
typedef struct m110_module_rx_configuration
{
    uint32_t struct_size;
    uint32_t delivery_model;
    uint64_t reception;
    uint32_t message_frames;
    uint32_t block_frames;
    uint32_t decode_delay_steps;
    uint32_t fail_decode_unit;
    uint32_t reserved;
} m110_module_rx_configuration;

/* A copied output stream. UNIT_READY means decode finished, not retrieval.
 * DATA carries at most 16 bytes; UNIT_END returns that unit's output credit.
 * A successful TERMINAL requires validated message and all bytes retrieved.
 * MESSAGE_VALIDATED is an independent decode fact: interrupted retrieval can
 * retain this flag without becoming a successful reception terminal.
 * No message-buffer lease or real worker thread is advertised in draft 0.5.
 * Gap terminals retain the original sample_epoch plus separate loss metadata.
 * Unknown loss: STREAM_START|GAP_UNKNOWN and a fresh, increasing epoch. */
typedef struct m110_module_rx_delivery
{
    uint32_t struct_size;
    uint32_t version;
    uint32_t kind;
    uint32_t flags;
    uint32_t status;
    uint32_t reason;
    uint64_t sequence;
    uint64_t session;
    uint64_t reception;
    uint64_t sample_epoch;
    uint64_t unit;
    uint64_t offset;
    uint32_t unit_offset;
    uint32_t unit_bytes;
    uint32_t message_bytes;
    uint32_t valid_bytes;
    uint64_t loss_epoch;
    uint64_t loss_first_frame;
    uint64_t lost_frames;
    uint32_t loss_flags;
    uint32_t reserved;
    uint8_t bytes[16];
} m110_module_rx_delivery;

/* Every event is copied. Validate size/version/flags before type dispatch.
 * Unknown advisory types can be skipped by size; unknown required types must
 * retain the instance and fault the host, not silently retire outstanding work. */
typedef struct m110_module_event
{
    uint32_t struct_size;
    uint32_t version;
    uint32_t type;
    uint32_t flags;
    uint64_t sequence;
    m110_module_token token;
    uint32_t status;
    uint32_t reserved;
    uint64_t stream_epoch;
    uint64_t first_frame;
    uint64_t frames;
} m110_module_event;

typedef struct m110_module_snapshot
{
    uint32_t struct_size;
    uint32_t active;
    uint32_t resources_retained;
    uint32_t clock_faulted;
    uint32_t queued_commands;
    uint32_t queued_events;
    uint32_t stop_retry_required;
    uint32_t gain_milli;
    uint64_t session;
    uint64_t processed_frames;
    uint64_t diagnostics_dropped;
} m110_module_snapshot;

/* All calls for an instance have one serialized owner, including polling.
 * Host-side admission/capture queues hand work to that owner. The fixture
 * supports no concurrent control/sample calls. The optional minor-3 lease
 * profile retains buffers; the synchronous call never does. Do not mix them
 * while a lease or its unread return is outstanding.
 * Inputs require the known prefix; appended input fields are ignored. Payload is opt-in in draft 0.2.
 * Outputs take a separately supplied actual writable extent. */
typedef struct m110_module_api
{
    uint32_t struct_size;
    uint32_t abi_major;
    uint32_t abi_minor;
    uint32_t capabilities;
    uint32_t workspace_bytes;
    uint32_t workspace_alignment;
    uint32_t maximum_frames;
    uint32_t event_capacity;
    char family_id[32];
    m110_module_status (M110_MODULE_CALL* create)(void*, uint32_t, uint64_t, const m110_module_diagnostics*, m110_module_handle*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* destroy)(m110_module_handle) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* configure)(m110_module_handle, const m110_module_configuration*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* submit)(m110_module_handle, const m110_module_command*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* cancel)(m110_module_handle, m110_module_token) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* retry_stop)(m110_module_handle, m110_module_token) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* tick)(m110_module_handle, const m110_module_time*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* process_samples)(m110_module_handle, const m110_module_samples*, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* poll_event)(m110_module_handle, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* snapshot)(m110_module_handle, void*, uint32_t) M110_MODULE_NOEXCEPT;
    /* Optional tail, present only when negotiated minor >= 2 and CAP_PAYLOAD.
     * Disabled by default. Configure while stopped; poll copies owned records.
     * Unread payload records prevent destroy, even after Stop has completed. */
    m110_module_status (M110_MODULE_CALL* configure_payload)(m110_module_handle, const m110_module_payload_configuration*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* poll_payload)(m110_module_handle, void*, uint32_t) M110_MODULE_NOEXCEPT;
    /* Optional minor-3 retained-buffer tail. Four outstanding credits include
     * unread returns. Service advances at most one partial block per call after
     * two synthetic delay calls. No timer or DMA hardware is owned here. */
    m110_module_status (M110_MODULE_CALL* submit_sample_lease)(m110_module_handle, const m110_module_sample_lease*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* cancel_sample_lease)(m110_module_handle, m110_module_token) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* service_sample_leases)(m110_module_handle) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* poll_sample_lease_return)(m110_module_handle, void*, uint32_t) M110_MODULE_NOEXCEPT;
    /* Minor 4 separates RX consumption, TX preparation and TX rendering.
     * No audio device is owned. RX reports consumed_frames, produced_frames=0.
     * Render initializes valid output capacity to silence but produced_frames
     * counts only waveform data. TX_GENERATED is nonterminal; a matching
     * quiesced host playback report closes the TX request. */
    m110_module_status (M110_MODULE_CALL* get_mode)(uint32_t, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* consume_rx)(m110_module_handle, const m110_module_rx_samples*, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* submit_tx)(m110_module_handle, const m110_module_tx_request*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* service_tx)(m110_module_handle) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* render_tx)(m110_module_handle, const m110_module_tx_samples*, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* report_tx_playback)(m110_module_handle, const m110_module_tx_playback*) M110_MODULE_NOEXCEPT;
    /* Minor 5: optional, mutually exclusive copied RX delivery profile.
     * consume_rx stages input and reports exact partial consumption; it never
     * performs deferred decoding. service_rx advances a deterministic worker
     * simulation with no sleeps/threads. Real long-running decoders require a
     * separately owned worker handoff, not a blocking facade service call.
     * Cancellation is asynchronous before worker commit; after commit Stop
     * invalidates results but must wait for worker quiescence. */
    m110_module_status (M110_MODULE_CALL* get_rx_profile)(uint32_t, void*, uint32_t) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* configure_rx)(m110_module_handle, const m110_module_rx_configuration*) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* service_rx)(m110_module_handle) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* cancel_rx)(m110_module_handle, m110_module_token) M110_MODULE_NOEXCEPT;
    m110_module_status (M110_MODULE_CALL* poll_rx)(m110_module_handle, void*, uint32_t) M110_MODULE_NOEXCEPT;
} m110_module_api;

/* Discovery writes no bytes on rejection and never exceeds api_bytes.
 * Minor 1 copies only the prefix before configure_payload, without CAP_PAYLOAD.
 * Minor 2 copies the prefix before submit_sample_lease, without CAP_ASYNC_F32.
 * Minor 3 copies the prefix before get_mode, without CAP_DIRECTIONAL_F32.
 * Minor 4 copies the prefix before get_rx_profile, without CAP_RX_DELIVERY.
 * Minor 5 and newer request the complete 0.5 table. Unknown output suffix is
 * untouched. Different major or requests for minor 0 reject. */
typedef m110_module_status (M110_MODULE_CALL* m110_module_query_fn)(
    uint32_t requested_major, uint32_t requested_minor, void* api, uint32_t api_bytes) M110_MODULE_NOEXCEPT;

#if defined(__cplusplus)
}
#endif
/* NOLINTEND(modernize-use-using) */
#endif
