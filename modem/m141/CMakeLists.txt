# Copyright (C) 2026 Paul R. Decker (KG7HF)

# SPDX-License-Identifier: GPL-3.0-or-later
# 2G ALE depends on Common. Applications link this family explicitly.
add_library(modem_m141 STATIC
    aqc/aqc_frame.cpp
    aqc/aqc_frame_assembler.cpp
    fec/golay.cpp
    fec/golay_soft.cpp
    fec/word_coding.cpp
    link/link_station.cpp
    lp/halfloop.cpp
    lp/linking_protection.cpp
    lp/lp_receiver.cpp
    lqa/lqa_memory.cpp
    modulation/ale_tx_render.cpp
    modulation/tone_synth.cpp
    orderwire/ale_arq.cpp
    orderwire/ale_dbm.cpp
    orderwire/ale_orderwire.cpp
    rx/frame_assembler.cpp
    rx/receive_stream.cpp
    rx/reception_decoder.cpp
    rx/receiver.cpp
    rx/signal_presence.cpp
    rx/soft_word_decoder.cpp
    rx/symbol_timing.cpp
    rx/tone_background.cpp
    rx/tone_detector.cpp
    rx/tone_snr.cpp
    rx/word_tracker.cpp
    scan/scan_engine.cpp
    station/ale_station.cpp
    words/ale_frame.cpp
)
target_link_libraries(modem_m141 PUBLIC Modem::Common PRIVATE $<BUILD_INTERFACE:modem_project_options>)
add_library(Modem::M141 ALIAS modem_m141)

set_target_properties(modem_m141 PROPERTIES EXPORT_NAME M141 POSITION_INDEPENDENT_CODE ON)
