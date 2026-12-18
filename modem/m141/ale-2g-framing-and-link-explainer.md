# 2G ALE framing, linking and scanning

## 1. Scope

This article follows accepted words through frame assembly into link and
scan decisions. It covers [frame_assembler](rx/frame_assembler.hpp),
[reception_decoder](rx/reception_decoder.hpp),
[link_station](link/link_station.hpp),
[ale_station](station/ale_station.hpp) and
[scan_engine](scan/scan_engine.hpp).

The core returns actions. The application performs radio tuning, playback,
PTT, input fencing and operator policy. A link action is not confirmation
that hardware completed those operations.

## 2. The 50,000-foot view

The assembler groups word chains into destination, command and origin
elements. It records incomplete chains and overflow instead of hiding them.
The reception adapter turns those frames into a consistent description
for display and protocol handling.

The link state machine uses complete identities, conclusions and current
state to select a response. A separate scan engine selects channels and
requests periodic soundings. An application coordinates both so that a
scan retune cannot interrupt a handshake.

## 3. Plain-language explanation

Hearing some letters is different from hearing a complete address.
The receiver may join a transmission in the middle, or lose one word.
The frame layer preserves that distinction.

Linking requires three transmissions: a call, a response and an
acknowledgment. Each station must send and receive the appropriate part
before treating the exchange as complete. A timeout means the expected
step did not complete; it does not prove the other station was absent.

## 4. Frame elements and completeness

`Ale2GFrameAssembler::add(word)` consumes one accepted word. When it
returns true, `completed()` provides the frame just completed.
A subsequent call can replace that storage, so consume or copy it promptly.

An element carries type, text and completeness information.
`chain_broken` indicates a missing or inconsistent continuation;
`truncated` indicates capacity loss. Its `complete()` test is not
a substitute for checking that the whole frame concluded with valid
identities.

`flush()` publishes pending data when a transmission ends.
`reset()` discards assembly state. A source discontinuity must not
be treated as ordinary word spacing: it can invalidate the relationship
between all words on opposite sides of the boundary.

The received frame provides `destination()` and `origin()`
pointers that can be null. Inspect them before use. A sounding has an
origin and conclusion but no destination.

### Address-end confirmation for soundings

- **50K view:** A sounding must identify the station that transmitted it. A lost
  final continuation must not turn `N4TCW` into a different station named `N4T`.
- **Detailed view:** The baseline assembler sets `end_unconfirmed` on an ordinary
  address whose last word is full. Fill, the 15-character maximum, a fixed special
  address pattern, or an adjacent next element establishes the end. A lead after
  a missing-word gap does not establish it. Matching repeats retain any end already
  established, but repeated scanning `TO` prefixes alone do not prove a whole
  destination. Sounding origin selection prefers a chain with an established end;
  reception publication labels an unresolved sounding as `partial_frame` and does
  not deliver it to the station as a complete sounding.
- **Plain-language view:** Keep the letters that arrived, but do not report a new
  station when the end of its name may be missing.

```text
TIS[N4T] then silence                -> partial N4T
TIS[N4T] DATA[CW@] then silence      -> sounding N4TCW
TIS[HFN] TIS[HFN] then silence      -> sounding HFN
TIS[N4T] DATA[CW@] TIS[N4T] silence -> sounding N4TCW
```

I check the spacing of AMD words as well. If the sender transmits
`CMD[QSY] DATA[ 14] REP[285] TIS[KG7]` and the DATA word fades out, the
surviving characters spell `QSY285`. A peer can start with REP, but the
extra 49 symbols before REP expose the loss. A missing word between the
last received triplet and TIS can hide the end of the message. Both cases
produce a partial reception. A missed scanning repeat before CMD leaves
the message intact.

`complete()` keeps its existing chain-integrity meaning for addressed calls and
replies. The reception decoder also checks the selected addresses
against Basic-38 and the special address patterns. An invalid identity stays
visible as a partial reception. The check cannot identify a wrong address
that happens to be legal.

Suppose I hear TO `K3X`, miss one word and then hear TIS. The missing
word could have been another TO `K3X` or the `YZ@` at the end of `K3XYZ`.
Both calls can begin with several identical scanning words. I show what I
heard as a partial reception and withhold the call from the station, even
if it accepts a lost leading repeat. That costs a real call to `K3X` when
the fade took only a repeat. An adjacent TIS or CMD confirms the end of
a three-character destination. A padded address already carries its own end.

A valid reply from `KM4CZU` or another 3/6/9/12-character address can end
without fill or a repeated conclusion. A lost tail and that valid reply cannot
always be distinguished from received words alone. I check for an observed end
on a sounding origin and a call destination. The final origin of an addressed
reply keeps its existing rule. A lone
unpadded 3/6/9/12-character sounding remains visible as a partial reception;
repeated short soundings, padded addresses and maximum-length addresses remain
usable. No callsign-length blacklist or contact-list inference is used.

## 5. Reception classification

`Ale2GReceptionFramer` accumulates raw words, command descriptions and
quality while feeding the assembler. A frame can be a sounding, call or
partial frame. Missing leading data, interrupted input, broken chains and
truncation remain visible.

An intact sounding can be useful even if acquisition began mid-chain:
a later complete repetition supplies the origin. An addressed frame needs
more caution because an earlier destination or command may be missing.

A protocol sink can opt in to
`accept_recovered_leading_repeat()`. That permits delivery of the
narrow intact-addressed-frame recovery supported by the adapter. It does
not change the display classification or authorize arbitrary partial
frames. The consumer must still validate exchange state, addresses and
frame shape before responding.

### Worked continuation failure

Consider the five-character destination NORTH:

```text
TO NOR, DATA TH@, TO NOR, DATA TH@, TIS ABC
```

The repeated leading address contains two whole chains. If the second
DATA is lost, the final TO NOR must not silently become a complete NORTH
identity. Conversely, REP in place of the second TO is not a general
abbreviation for repetition: outside the group-address rules it can
indicate a broken continuation. Reusing group builder rules for an
individual reply changes receive interpretation.

Inspect the elements' repeated count, complete flag and chain-broken flag,
not just the concatenated text. Tests that compare only a printed address
can miss an incorrect eligibility decision.

### Framer function sequence

`accept_word` first feeds the assembler. If that word ended the previous
frame, it emits the previous frame before adding the new word to its
quality totals. Otherwise the first word of a new frame would contaminate
the preceding frame's measurements.

`advance(position)` checks elapsed sample position and flushes after the
applicable silence interval. Its true result requests alignment release
after the supported intact addressed AMD/TIS case; it does not request
a stream reset on every received frame.

`emit_frame` describes address completeness, classifies command elements,
computes local quality and SNR, then lends a reception to the sink. It
clears per-frame totals afterward. A later callback therefore cannot use
a saved pointer to those same detail arrays.

## 6. Quality and orderwire data

The reception details keep local quality separate from peer reports.
Local vote quality averages accepted words and inferred missing words;
a missing word contributes the worst count of 48. Raw accepted-word count
and missed-word count remain separate so a UI need not label them as
the same observation.

A CMD element may carry AMD text or an LQA report. Its
`valid` field requires complete framing and content checks. An absent
peer SINAD or BER field is not a zero measurement. Estimated local SNR
also remains separate from a peer's LQA fields.

For example, two accepted words with disagreement counts 4 and 8,
separated by one inferred missing word, give a local mean of
(4 + 8 + 48) / 3 = 20. Dividing only by the two accepted words would
misrepresent the lost word. The record still states two accepted and one
missed word. This is a coarse quality calculation, not a count of twenty
incorrect payload bits.

The core does not submit reports to a network service. An application can
record receptions and report appropriate complete events with its own
timestamps and network policy.

## 7. Three-way individual linking

A simplified exchange with short addresses is:

```text
A                                      B
TO[B] ... TO[B] TIS[A]       ->          initial call
                            <-         TO[A] TO[A] TIS[B]
TO[B] TO[B] TWAS[A]          ->          acknowledgment
```

The repeated leading destination in a reply supplies the leading redundant
word. The initial scanning prefix can be longer than the diagram shows.

`Ale2GLinkStation::begin_call` constructs the outgoing call and
returns an event. For `transmit`, render and play `outgoing()`
under application control. Call `on_transmit_complete(now_ms)`
only after the corresponding transmission is complete.

The caller then waits for the response. A valid response produces the
acknowledgment transmission. Completion of that acknowledgment establishes
the caller's linked state. The responder reaches linked state when the
matching acknowledgment is received. The two transitions occur at different
times and can differ if the last transmission is lost.

## 8. Address and response gates

`on_frame(frame, now_ms)` evaluates the frame in the current link
state. A sounding cannot trigger the individual response path merely
because its conclusion is TIS. The address must pertain to this station
and satisfy the applicable completeness rules.

An individual call, net call, AnyCall, group call and AllCall do not share
one response rule. Some responses require slots. An AllCall produces a
`stop_and_listen` action and does not request a reply.

Additional self addresses and net memberships are explicit configuration.
A radio adapter's name, USB identity or audio selection is not an ALE
network membership.

`on_frame` first refreshes response obligations and received peer reports,
then dispatches to the handler for the current link state. The handlers keep
address checks, reply construction and state transitions together. Retry
admission still clears the old receive deadline; transmit completion starts
the next acknowledgment window. Separately, the frame assembler classifies
a word as a lead before `append_lead` coalesces the preceding
element and checks fixed storage capacity. Word timing is recorded afterward.

## 9. Timeouts and progress

`Ale2GLinkStation` takes a monotonic 32-bit millisecond count.
Deadline comparisons use wrap-safe differences; all supported windows
must remain within the valid half-range. Do not pass UTC or a clock that
jumps when synchronized.

`on_tick(now_ms)` advances timeout decisions without requiring audio.
`note_reply_word(word, now_ms)` reports an arriving reply word before
the complete frame is available. The engine only extends a relevant reply
wait and caps that extension from the first counted reply word.
Unrelated words must not keep a handshake open indefinitely.

The default established-link inactivity timer is 30 seconds;
`wait_for_activity_ms = 0` disables it. `note_link_traffic`
refreshes activity only for the established peer. Do not call it for
background noise or a transmission from another station.

An inactivity `link_ended` action is local departure. No over-the-air
termination is implied by that action.

### Worked inactivity timeline

With `wait_for_activity_ms = 30000`, a link established at 1000 ms has
an initial inactivity deadline of 31000 ms. Confirmed peer traffic at
10000 ms moves it to 40000 ms. A delayed report stamped 9000 ms must not
move that deadline backward. Traffic from a different peer must not
move it at all.

At expiry, the application handles `link_ended` and can resume scanning.
There is no outgoing termination frame attached to that expiry. If
operator policy requires one, schedule `terminate_link` while the link
still exists and complete its normal transmit path.

## 10. Messages, LQA and unlink

`set_lqa_report` supplies this station's measured fields for an
exchange. `has_peer_lqa_report` and `peer_lqa_report` expose
what arrived from the other station. These directions must remain distinct
in a UI and in logs.

`send_linked_message` prepares AMD while linked. Its
`message_sent` action means local transmission finished. It does
not mean the peer acknowledged or read that text.

`terminate_link()` prepares an addressed termination. Transmit it
and report completion through the same path as other outgoing frames.
`release()` simply clears local link state. Calling release on
both implementations in a loopback can hide a missing termination on the air.

A policy such as automatic unlink after a directed LQA exchange belongs
in the station coordinator. It must wait for the required exchange and
outgoing completion before termination. The generic link class does not
infer that operator policy from the existence of a quality report.

## 11. Coordinating scan and link

`Ale2GScanEngine::configure` takes an own address, channel count
and scan policy. Channel indices refer to the application's frequency
table; the core does not tune a radio.

`start(now_ms)` returns a listen action for the first channel.
`on_tick` advances dwell or requests a sounding when due.
`observe` updates quality for the current listening channel.
`suspend()` stops scan stepping and periodic sounding while a call
or other operation owns the radio. `resume(now_ms)` rearms timing.
There is no hardware completion implied by a listen action.

For a sounding action, read `outgoing()`, prepare the radio and
play the audio. Then call `on_transmit_complete` to continue the
pass. Serialize this path with link transmissions. The library cannot
resolve two application owners keying the same radio.

Use `select_call_channel` or `ranked_channels` to select among
the application's channels. A ranking reflects stored observations and
aging policy; it is not a prediction that a peer is currently listening.

## 12. The station facade has a sample clock

`Ale2GStation` composes word reception, assembly and linking.
Unlike `Ale2GLinkStation`, it advances its time from
`process_audio` sample counts and
`on_transmit_complete(samples_played)`. Its `on_tick()` has
no timestamp parameter and does not advance time by itself.

That model is convenient for offline audio and sample-driven applications.
If capture stalls, repeatedly calling its `on_tick()` does not
substitute for elapsed wall time. Applications needing independently
scheduled timeouts can compose the reception adapter and
`Ale2GLinkStation` with their own monotonic clock.

Drain `next_event` regularly and consume outgoing frame views before
another operation changes them. The facade's fixed event queue is not an
unbounded application history.

## 13. Debugging and reading map

For a failed link, record the complete ordered sequence: received frame
classification, source/destination, state before the event, action, outgoing
frame, transmit completion and time. A missing completion callback can
leave the station in a transmit state even when the radio is already quiet.

For an unexpected reply, inspect destination completeness and call class.
For a scan interruption, inspect the coordinator's suspend/resume ordering.
For a peer that stays linked, distinguish missed RF termination from local
release and inactivity timeout.

Read frame assembly, reception description, link handling and scan policy
in that order. The [integration reference](../../docs/ale/usage.md)
provides API call sequences. The [exported tests](../../tests/ale_import/m141)
exercise controlled state transitions; they do not replace live radio
timing and interoperability checks.
