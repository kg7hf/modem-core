# M110A test coverage and reference data

The imported M110A tests exercise the same public implementation as applications.
They complement the original article tests, which retain their source and inputs.
The generated cases cover framing, timing, stream continuity, acquisition, capture
selection, equalization, end detection, and CW cancellation. They run offline;
they do not open a radio or require a personal runner.

## Run the tests

Initialize the public Catch2 submodule, then use CMake, Ninja and a C++23 compiler
as described in [Contributor testing](../testing.md). The default quick suite
includes generated M110A cases. CIR, CW cancellation and receive band limiting
are enabled by default; disabling a feature removes only its feature-specific
cases. A feature-disabled run is not a full receiver qualification.

The full recipe also requires the CW reference pack. Without a local override,
CMake downloads the public release named in `tests/data/cw/pack.json` using
anonymous HTTPS, verifies its exact size/hash and flat member inventory, and
extracts it into the build's `test-data` directory. No token or personal runner
is needed. Network failure, missing assets or corrupt data fail configuration.

**Release preparation:** the URL in this candidate is planned, not published.
The release owner must upload and anonymously verify this exact pack before
publishing the source that enables the full recipe. Reviewers can use the
staged local pack in the meantime.

Extract `cw-reference-v1.zip` into a directory of your choice and pass the inner
`cw-reference-v1` directory, not the ZIP file:

```sh
cmake -DSUITE=full -DMODEM_CW_REFERENCE_DATA=/data/cw-reference-v1 -P tools/test.cmake
```

The full recipe enables all three receiver features and `MODEM_CW_REFERENCE_TESTS=ON`,
including when a build directory previously disabled a feature. CMake verifies all 14 required
files against the committed sizes and SHA-256 hashes before registering the
reference tests. A missing or changed file fails configuration. Direct CMake
users can select the same behavior:

```sh
cmake -S . -B build/full -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMODEM_BUILD_TESTS=ON -DMODEM_ARTICLE_DATA=ON \
  -DMODEM_CW_REFERENCE_TESTS=ON -DMODEM_CW_REFERENCE_DATA=/data/cw-reference-v1
cmake --build build/full --parallel 2
ctest --test-dir build/full --output-on-failure --no-tests=error --parallel 2
```

Quick and article recipes explicitly disable external CW references. The six
self-generated CW cases remain available when the feature is enabled. The two
reference cases are included only with the verified pack. They are not reported
as passed or silently skipped by a full run.

For Docker, mount the data read-only and pass its container path, for example
`--mount type=bind,source=/host/cw-reference-v1,target=/cw,readonly` and
`-DSUITE=full -DMODEM_CW_REFERENCE_DATA=/cw -P tools/test.cmake`.

## Recreate the CW inputs

The pack contains three synthetic 48 kHz, mono, signed 16-bit WAV inputs, three
JSON reports, five little-endian float32 outputs and a provenance manifest. A redistribution README and complete GPLv3 license
travel with the standalone data pack.
There are no off-air recordings. The payloads are the explicit phrases in
`tests/reference/cw/make_reference.py`; interferers and noise use the recorded
seeds. `keyed` tests keyed interference, `pileup` tests nearby tones, and `comb`
tests rejection of the modem's own spectral lines.

The included Python reference implementations use NumPy and the standard library.
The frozen vectors were regenerated with Python 3.13 and NumPy 2.4.2. Build the
public waveform-generator's `m110_tx_to_pcm` tool against this core, then run:

```sh
python -m pip install numpy==2.4.2
python tests/reference/cw/make_reference.py \
  --prototype tests/reference/cw --tx /tools/m110_tx_to_pcm --out build/cw-regenerated
```

`make_reference.py` renders the known payload, adds the seeded impairment, invokes
`cw_fixed_lag.process`, and writes the inputs, expected outputs and provenance.
`cw_fixed_lag.py` implements tracking/cancellation; `canceller.py` supplies numeric
and line-detection helpers. These are offline reference tools, not real-time DSP
or a driver API. Input/output formats and parameters are in each script's docstring
and `--help` for the command-line entry point.

The public pack was generated with these bundled reference scripts. Its manifest
records their actual source hashes and NumPy version. All 11 input, report and
numerical-output files are byte-identical to the original reviewed vectors;
only the provenance manifest changed when license notices and self-contained
comments were added to the public reference scripts. No numerical test oracle
or assertion was changed.

Use the inventory to compare regenerated files. Different NumPy/compiler versions
may require investigating numeric differences; do not replace golden outputs to
make a failing test pass. Regeneration with the recorded tool versions is checked
separately from C++ agreement with the reference data.

## Repackage the reviewed inputs

`package.py` accepts a directory containing the reviewed public pack files, the
committed inventory, and a new output filename. It checks each member and creates
a deterministic ZIP plus `INDEX.sha256`, then checks the archive against the
record. Existing output files are never overwritten. It does not upload anything.

```sh
python tests/reference/cw/package.py --input /data/cw-reference-v1 \
  --record tests/data/cw/pack.json --output build/cw-reference-v1.zip
```

The command also verifies the pinned manifest contents. A source or tool-version change
requires reviewing the resulting differences before updating the inventory.

## Boundaries

This suite tests the released M110A implementation and retained public M110B scope.
It is not a military conformance certification, hardware timing proof, or a claim
that unfinished private modem families are included. Optional recorded-capture
CLI modes need separately documented public data; they are not silently included
in the generated-input suite. The 2G ALE recorded replay packages are tracked
separately from this M110 closure.
