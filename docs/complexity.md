<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Paul R. Decker (KG7HF) -->
# Complexity without hiding the backlog

The public gate keeps CCN 25 as the limit for new functions. Thirteen existing
functions exceed it. They remain visible maintenance work, with each current
value recorded in [the baseline](../tools/complexity-baseline.json). An improvement
in one function cannot offset a regression in another. This change does not alter
any modem algorithm or claim that the deferred functions meet the usual limit.

## Run the same gate as CI

Create a virtual environment with Python 3.9 or newer, activate it, then run:

```sh
python -m pip install lizard==1.24.0
python tests/policy/test_public_complexity.py
python tools/check_complexity.py
```

The checker defaults to the repository containing the script. `--root PATH`
selects another complete public source tree; `--baseline FILE` selects a reviewed
baseline for that tree. It never writes or regenerates the baseline. Exit status
0 means the policy passed, 1 means new/worsened debt or a stale baseline entry,
and 2 means invalid input or an analyzer failure. CI runs both the regression
tests and the checker and treats either failure as a failure.

Each `DEFERRED` line shows the source path, full Lizard signature, measured CCN
and recorded ceiling. Line numbers are deliberately absent: inserting a comment
must not change a function's identity. A rename, moved function or changed
signature needs an explicit baseline review, including overloads. Ambiguous
high-complexity or baseline identities fail instead of choosing a match.

The pinned analyzer visits all C-like files under `modem`, including headers.
Missing family directories, unreadable or non-UTF-8 source, analyzer diagnostics,
empty results and malformed baseline records fail. Lizard is a source metric
parser, not a compiler; normal build/tests still check C++ correctness.

## Deferred functions

| Source under `modem/` | Function | Maximum CCN |
|---|---|---:|
| `common/fec/siso_decoder.cpp` | `siso_decode_rate_half` | 27 |
| `m110a/body_receive_stream.cpp` | `BodyReceiveStream::attempt_capture_relock` | 39 |
| `m110a/body_receive_stream.cpp` | `BodyReceiveStream::attempt_capture_relock_75` | 37 |
| `m110a/probe_relock.cpp` | `search_body_probes` | 39 |
| `m110a/probe_relock.cpp` | `search_75_groups` | 35 |
| `m110a/receiver.cpp` | `BodyAdaptiveReceiver::seed_cir_state` | 26 |
| `m110a/receiver.cpp` | `BodyAdaptiveReceiver::equalize_block_mlse` | 49 |
| `m110a/serial_burst_decode.cpp` | `decode_attempt` | 28 |
| `m110a/serial_burst_decode.cpp` | `decode_serial_burst` | 52 |
| `m110a/turbo_equalizer.cpp` | `TurboEqualizer::configure` | 28 |
| `m110a/turbo_equalizer.cpp` | `TurboEqualizer::solve_anchor` | 80 |
| `m110a/turbo_equalizer.cpp` | `TurboEqualizer::equalize_symbol` | 33 |
| `m110a/turbo_equalizer.cpp` | `TurboEqualizer::run` | 52 |

The JSON retains the exact signatures used for matching. Refactoring stays a
separate behavior-preserving change. When a function improves, lower its recorded
limit in the same review. When it reaches 25 or less, remove its entry; the gate
requires that cleanup. Do not regenerate the list from a failing candidate or
raise a limit merely to turn CI green.

Three host-only CIR exceptions were already accepted before this backlog:
`cir_mmse_dfe_solve`, `BodyAdaptiveReceiver::equalize_block_cir`, and
`BodyAdaptiveReceiver::equalize_block_supervised_cir`. Their exact paths and
signatures are explicit in the checker. It neutralizes Lizard suppression
comments during analysis, so adding a new `#lizard forgive` annotation cannot
silently remove another function from coverage. These existing exceptions are
separate from the 13 deferred limits; this packet adds no numerical refactoring.
