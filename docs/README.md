# Documentation

## Current libraries

- [M110A/B package](m110a/README.md): the complete serial-tone receive and transmit paths, build options and memory choices.
- [2G ALE](../modem/m141/README.md): the word, coding, receiver, framing and station explainers.
- [ALE usage reference](ale/usage.md): caller storage, streaming input, channel changes and station integration.
- [Installed packages](ale/packages.md): CMake targets, installation and downstream examples.

## Article reading order

[Start here](start-here.md) introduces the published *Signal Path* series.
The articles describe the code as each installment introduced it. Their
examples and tests remain available; statements about a future receiver stage
refer to that installment. Use the current library guides above when choosing
an API for a new application.

## The series

This code accompanies the *Signal Path* article series, "Building a MIL-STD-188-110
HF Modem in Modern C++":

- [An Introduction](articles/01-introduction.md): what the waveform is and why it still matters.
- [The rules I build by](articles/02-embedded-cpp-philosophy.md): the embedded-first engineering philosophy behind the code.
- [The transmit chain](articles/03-transmit-chain.md): the companion to this repository; from user bytes to an 1800 Hz waveform, one stage at a time.
- [The audio front end](articles/04-audio-front-end.md): the receiver's first stage; mixing down, the matched filter, and finding and keeping each symbol's sampling instant, with the unit tests that check each piece.
- [Acquisition: finding the burst](articles/05-acquisition.md): the receiver's second stage; finding the preamble in noise, reading the mode and the countdown, the front end's phase search and clock loop, the first part on testing, and the runner, which runs every stage so far on your own message.

- [The first path](articles/06-first-path.md): earliest-path anchoring; why the receiver anchors on the first path and not the strongest, how it finds a path the scan never grouped, the window that follows the equalizer, the recordings its walkthrough runs on, and the second part on testing.

- [The equalizer](articles/07-equalizer.md): how far behind the anchor the channel reaches, the window sized from that, training on the preamble, and two ways to undo the channel: the adaptive decision-feedback equalizer that follows it and the CIR-MMSE equalizer that measures it; what each does on the same recordings, and the third part on testing, the genie.

The published series currently ends at the equalizer. The current library
also includes soft demapping, decoding and complete receive orchestration;
[M110A receive APIs](m110a/receive-api.md) document those entry points.

## Code-level walkthroughs

The transmit stages have detailed explainers next to their source:

- [`transmitter-and-dsp-explainer.md`](../modem/m110a/transmitter-and-dsp-explainer.md): the transmit orchestrator, from octets to audio.
- [`body-waveform-and-scrambler-explainer.md`](../modem/m110a/body-waveform-and-scrambler-explainer.md): the body burst; framing, encoding, scrambling, modulation.
- [`demapper-and-deinterleaver-explainer.md`](../modem/m110a/demapper-and-deinterleaver-explainer.md): the 8-PSK constellation and the body interleaver.
- [`standard-interpretations.md`](../modem/m110a/standard-interpretations.md): where the standard needs interpretation, and the call made.

The receiver's stages have them too:

- [`audio-front-end-explainer.md`](../modem/m110a/audio-front-end-explainer.md): the streaming front end (mix, matched filter, symbol timing, and from Part 4 the phase search and the rate integrator) and the carrier tracker.
- [`synchronization-and-acquisition-explainer.md`](../modem/m110a/synchronization-and-acquisition-explainer.md): acquisition; the prefix reference, the carrier estimate, the block correlation, reading the mode and the countdown, the groups and the vote, from Part 5 the earliest-path anchoring, and from Part 6 the delay-spread estimate.
- [`receiver-core-equalizer-explainer.md`](../modem/m110a/receiver-core-equalizer-explainer.md): the equalizer; the window, training and the frequency race, the adaptive decision-feedback equalizer frame by frame, and the CIR-MMSE equalizer's channel estimate and solve.

The unit tests in [`tests/front_end_tests.cpp`](../tests/front_end_tests.cpp) and
[`tests/acquisition_tests.cpp`](../tests/acquisition_tests.cpp) and
[`tests/first_path_tests.cpp`](../tests/first_path_tests.cpp) and
[`tests/delay_spread_tests.cpp`](../tests/delay_spread_tests.cpp),
[`tests/equalizer_tests.cpp`](../tests/equalizer_tests.cpp) and
[`tests/equalizer_walkthrough_tests.cpp`](../tests/equalizer_walkthrough_tests.cpp) show each piece working, and
[`tests/runner.cpp`](../tests/runner.cpp) runs the article stages. The [current M110A guide](m110a/README.md)
covers the complete receiver and its PCM-to-payload example.
