# CW reference test inputs

Copyright (C) 2026 Paul R. Decker (KG7HF).
SPDX-License-Identifier: GPL-3.0-or-later

These synthetic test inputs, numerical reference outputs and accompanying reports
are free software/data: you may redistribute and modify them under version 3 of
the GNU General Public License, or (at your option) any later version. They are
provided without warranty, including merchantability or fitness for a particular
purpose. The complete license is included as COPYING.

The three WAV files are generated 48 kHz mono, signed 16-bit audio, not off-air
recordings. Their payload phrases are "CW CANCELLER REFERENCE VECTOR ONE" and
"THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789 ". The generator adds seeded
noise, tones and keyed interference. The five .f32 files hold little-endian
float32 reference outputs; the three reports describe cancellation events.

manifest.json records the public Python prototype hashes, NumPy version and
vector parameters. INDEX.sha256 records every package file except the index
itself. The public modem-core repository contains the matching pack.json inventory
and tests/reference/cw/{make_reference.py,cw_fixed_lag.py,canceller.py,package.py}.
See docs/m110a/testing.md in that repository for generation and test commands.
No hardware, personal runner, private credentials or private reference source is
needed. These tests are not a military conformance certification.
