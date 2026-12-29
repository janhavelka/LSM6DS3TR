# LSM6DS3TR-C audit triage

Reviewed 2026-12-29 against [main at 87ca643](https://github.com/janhavelka/LSM6DS3TR/tree/87ca643d8f7e136b5efd53a3b279629914060ae3).

**None of the original findings identifies a remaining driver bug.** A
separate native test exposed a low-severity wait reporting problem.
[Prompt 05](prompts/README.md#maintenance-after-the-december-audit) closed it on 2026-12-29.

This review covers 62 numbered entries, including overlapping reports.
The [December audit](#december-functional-audit) raised no defect. The tables
cover [11 code findings](#original-code-audit), [12 follow-ups](#september-follow-ups),
[21 retained branch findings](#retained-branch-findings) and
[18 archived integration findings](#archived-integration-audit).
The [October review](#october-independent-review) also has ten unnumbered
items, checked individually.

| Follow-up | Decision |
| --- | --- |
| [Reference wait reporting](#reference-wait-reporting) | **Closed, low.** Zero-budget polls now report the armed retry interval. |
| [R1](#qualification) | Before claiming deployment readiness, qualify the actual firmware on the proposed fixture and transport. |
| [R2](#qualification) | Keep gyro high-pass filter (HPF) output explicitly unqualified. A qualified mode would need evidence beyond the available timing tables. |

The tables below preserve the original IDs. **Closed** means the failure or gap
existed and the current implementation addresses it. **Narrowed** retains the
supported part of a claim and drops the excess. **Reject** means the evidence
does not support the alleged defect. **External** means the decision belongs
to the installer or product owner. None of those rows adds a driver fix to the
work list. Test references such as `test_basic.cpp:2275` are in [test/](../test)
at the reviewed revision. Driver symbols refer to [LSM6DS3TR.cpp](../src/LSM6DS3TR.cpp).

## Reference wait reporting

Finding 2.3 concerned self-test sampling. This case occurs **between
accelerometer reference readiness checks**. [PollResult::waiting](../include/LSM6DS3TR/LSM6DS3TR.h#L457)
tells the owner that time or data must advance. A caller could schedule extra
polls here. There was no early bus access, shortened settle interval, failed
discard, or bad sample in the reproduction.

### Failing trace from 2026-12-29

Reproduce on [the pre-fix baseline](https://github.com/janhavelka/LSM6DS3TR/tree/b2ab4bc45e1af0367f08fd8987b49145512aa772)
with [FakeBus](../test/support/FakeBus.h) and an idle, freshly bound
driver. Use the default 104 Hz profile with `accelFilter.highPassSlopeEnabled`
and `referenceEnabled` true and `hpcf = AccelHpcf::DIV_100`.

1. Set `bus.notReadyStatusReads = 1`. Start configure with a 30 s deadline.
   Poll once per millisecond with budget 1 until the first `STATUS_REG` read
   consumes that override. Stop if it takes 1,000 polls.
2. On the next millisecond, call `poll(t, 0)` to arm the retry. At each time
   below compare budgets 0 and 1 without advancing the clock between them.
   Check the fake's transfer count as well as `transactionsUsed`.
3. At `t + 11` permit one transaction. Drive the operation to completion and
   check `referenceDiscardConfirmed` in the matching result.

| Time after arming | Budget 0, waiting | Budget 1, waiting | Fake transport calls |
| --- | --- | --- | --- |
| 1 through 10 ms | false | true | 0 with either budget |
| 11 ms | — | false | 1 status read |

Configure, reset, boot and recovery reproduced the same result. For replay,
start with the verified reference profile and inject the miss during replay.
All four operations succeeded. As a control, during self-test restoration
inject the miss after the final managed readback. Both budgets then reported
true throughout the wait.

### Resolution on 2026-12-29

[The reference stage](../src/LSM6DS3TR.cpp#L2081-L2109) sets `_waitUntilMs`
and enters `CONFIGURE_REFERENCE_READY`. [Zero-budget polling](../src/LSM6DS3TR.cpp#L3585-L3654)
used to clear the hint for these four jobs. It now compares the caller's
time with the existing timestamp. Repeated polls cannot extend the interval.
At or after expiry the hint clears and the status read stays pending until
the owner grants a callback.

The [native regressions](../test/test_filter_operations.cpp) observed
`waiting == true` with both budgets at every millisecond from 1 through 10.
At 11 ms both budgets reported false. Budget zero left the status read
pending and budget one performed it once at the same timestamp.
The tests cover configure, reset, boot, recovery,
a second miss, cancellation and deadline expiry. Self-test restoration
remained a passing control. All 256 native tests passed.

A separate comparison used `referenceProfile()` with FIFO in Bypass and 6D
orientation routed to INT1. All 531 fake transfers and their timestamps
matched before and after the fix. With one injected miss per operation,
configure used 90 callbacks, reset and boot used 95 each, recovery used 94
and five-sample self-test used 157, including restoration.
Physical qualification remains [open](#qualification).

## December functional audit

The [December 25 report](functional-audit-2026-12-25.md) filed **zero defect
findings**. Only the report and `AGENTS.md` changed from `4b6c43d` to the
reviewed revision. Keep the report's conclusion limited to what it exercised.

| Claim checked | Result |
| --- | --- |
| Signed motion conversion | Confirmed for the integer decoders. They widen before multiplying. The minimum gyro code at 2,000 dps gives −2,293,760,000 micro-dps. Floating calibration uses a different path, covered under 1.1. |
| FIFO chunking and patterns | Confirmed. `_stepFifoRead` limits bursts to 16 words, tracks capacity and wraps the pattern. `test_fifo.cpp:295,321` and `test_fifo_fourth.cpp:355,408` cover partial groups and starting positions. |
| Overwrite, partial consumption and loss | Confirmed within the sole-consumer contract. Failure clears output and retains consumption evidence. Continuous mode can conservatively reject a coherent near-full burst. See `test_fifo.cpp:450,468,879,1060` and the [occupancy argument](chip-reference/12_source_ambiguities.md#fifo-overrun-persistence-during-consumption). |
| Caller buffer lifetime | Confirmed. A wrong token leaves ownership pending. Matching `takeResult` drops the pointer. Before retrieval, `unbind` clears pending storage. After retrieval it leaves returned records intact (`test_fifo.cpp:557`). |
| Admission, polling, cancellation and replay | The checked callback budgets, identity checks and terminal evidence stand (`test_basic.cpp:397,896,1030,1618`). Zero bus activity alone cannot establish the value of `waiting`. See the reproduction above. |
| CLI budgets and test count | Confirmed with `test_profile_cli.cpp:833,893,1316,1509` and a fresh 249-case native run. These checks do not measure scheduling jitter or physical timing. |

## Original code audit

The [August findings](https://github.com/janhavelka/LSM6DS3TR/blob/0183f63/docs/CODE_AUDIT.md)
were renamed unchanged from `AUDIT_2026-08-27.md`. Count them once. The
[September report](CODE_AUDIT.md) describes the fixes in `7d44e39`, `f820714`
and `7710af3`. Its counts and timings belong to those revisions.

| Finding | Verdict | Evidence and correction |
| --- | --- | --- |
| **1.1** Calibration mean | Narrowed, fixed | Integer division lost less than one raw count toward zero. A universal half-count bias and a guaranteed zero result for a physical input were unjustified. `meanRawAxesToFloat` preserves fractional means for both sensors (`test_basic.cpp:2275`). |
| **1.2** Soak rejection | Narrowed, fixed | A persistent rejection could repeat while the soak was active. Its duration was finite. [acceptStart](../examples/02_owner_soak/main.cpp#L86) now emits one failure and enters `COMPLETE`. The host recognizes that marker. |
| **1.3** Wire read errors | Narrowed, fixed | The Wire combined read lost the native error. A zero byte count cannot identify an address NACK. [The adapter](../examples/common/I2cTransport.h#L46) preserves HAL detail, reports `I2C_TIMEOUT` for timeouts and leaves ambiguous errors generic. One bus owner is still required to avoid lock contention. |
| **1.4** IDF CLI startup | Closed | [app_main](../examples/idf/basic/main/main.cpp#L1796) retains `bus_init` and reaches the CLI on I2C initialization failure. This assumes a functioning console. |
| **2.1** Mismatch evidence | Narrowed, fixed | `_finish` formerly copied lifetime mismatch evidence into later results. `_recordMismatch` now records it locally and separately for diagnostics. Power-down proves isolation. Successful reconciliation proves clearing (`test_basic.cpp:818,864`). The proposed primary self-test mismatch lacked a matching failure path. |
| **2.2** Reconcile timing | Closed | Read-only reconcile used to restart a trusted settling gate. `_stepConfigure` now preserves the timestamp and generation for `KNOWN`, `SETTLING` and `FILTER_UNQUALIFIED`. Untrusted profiles have separate admission checks (`test_basic.cpp:3051,3074`, `test_filter_operations.cpp:449`). |
| **2.3** Self-test waits | Closed | Self-test sample cadence now reports the wait under both budgets (`test_basic.cpp:1815,2140`). The old symptom affected scheduling advice. A busy loop depended on the owner. See the separate reference case above. |
| **2.4** Guard timing | Closed | Arming at poll entry could count transfer time toward a guard. Command, self-test and profile gates now use a later owner timestamp and a tick margin. The subsequent profile-readback defect was real too (`test_basic.cpp:640,718,1467,1520,1573`). |
| **3.1** Status values | Narrowed | [Err](../include/LSM6DS3TR/Status.h#L11) assigns `DEVICE_NOT_FOUND` 18 and `FIFO_EMPTY` 23. The proposed numbers 19 and 25 were wrong. Transports can supply the former. An otherwise valid empty purge succeeds. Preserve both public values. |
| **3.2** BDU validation | Narrowed, fixed | The duplicate BDU check was unreachable. `validateProfile` rejects disabled BDU before a profile can become verified (`test_basic.cpp:191`). This was redundant code, with no demonstrated incorrect sample. |
| **3.3** Soak thresholds | Narrowed, fixed | The soak's 251 dps limit rejected a legitimate signed conversion of −286.72 dps at the default scale. Correct conversions never reached its 2.1 g guard. Both runners now check raw × sensitivity (`tools/test_run_hil.py:268,285`). This verifies arithmetic only. |

### Five deliberate nonchanges

| Claim | Decision |
| --- | --- |
| 33-byte write limit | Keep. This sizes the owner's buffer. A two-byte register write fits. `test_compile_contracts.cpp:99` pins both transfer bounds. |
| Ordinary output reads have no reported hardware effect | Superseded by `e4523fa`. A high-byte read can acknowledge data-ready. `_read` reports possible effects before the callback and confirmed acknowledgement on success (`test_interrupts.cpp:1113`). No FIFO purge is implied. |
| `CTRL7_G` mask | Keep `0xF8`. Bit 3 is `ROUNDING_STATUS` and bits 2–0 are reserved (datasheet Rev 3, p. 67, `test_basic.cpp:2581,2610`). |
| Reset delay and BOOT clearing | Keep the distinction. AN5130 Rev 1 p. 49 gives 15 ms for BOOT and about 50 µs for reset. The longer reset guard is policy. BOOT clearing is [a hardware observation](chip-reference/12_source_ambiguities.md#ctrl3_cboot-self-clearing-is-undocumented). |
| Host integration limits | Keep seven sample scalars, fixed storage and the 33/32-byte limits. One callback per poll applies when the owner grants one. A larger budget can permit more (`poll`, lines 3657–3669). |

### September follow-ups

The [three residual items](CODE_AUDIT.md#independent-follow-up-three-residual-issues)
were addressed in `9210593`. The [P-series](CODE_AUDIT.md#findings-and-corrections)
followed in `3162993`. Only P1 in that series established incorrect runtime
behavior. Each coverage finding concerned a missing assertion or scenario.

| Finding | Verdict | What the evidence supports |
| --- | --- | --- |
| **Residual 1** Mapper checker | Closed, checker | Mapper ordering or a forward declaration could hide a bad mapping from the checker. It now extracts each definition independently. `tools/test_check_idf_example_contract.py:64–91` covers 11 variants. No misclassification in a running device was established by this finding. |
| **Residual 2** Reset comment | Closed, comment | The old comment treated the shared delay as a vendor minimum for both commands. `_stepResetBoot` distinguishes BOOT from reset policy. |
| **Residual 3** Mismatch tests | Closed, attribution | `test_basic.cpp:864` retains the older diagnostic across power-down. The separate test at line 818 clears it by reconciliation. |
| **P1** CLI deadlines | Closed, CLI | Fixed deadlines could expire during legitimate settling. Both CLIs budget the staged profile for configure, desired for replay and reconcile, verified for self-test restoration. [ProfileCli.h](../examples/common/ProfileCli.h#L30) includes the tick and reference waits. The old 25 s maximum is obsolete. At 1.6 Hz, ODR/400 takes 321 periods or 200.625 s before the tick (`test_filters.cpp:228`). |
| **P2a** Callback ceilings | Closed, tests | `test_basic.cpp:4113–4306` exercises three readiness checks at multiple sample counts and separately lowers read/write ceilings to trigger the guards. Calibration reaches `4n` callbacks in these tests. See the self-test counts below. |
| **P2b** Settling admission | Closed, tests | After cancellation during verified settling, sample, calibration and self-test starts return `SETTLING` without I/O. The profile query succeeds at expiry. A raw write then gives `UNKNOWN` (`test_basic.cpp:1413`). |
| **P3a** FIFO high bits | Closed, tests | Count 1,500 and pattern 1,023 exercise both high fields in 1,505 callbacks (`test_basic.cpp:2803`). No high-bit decoding bug was shown. |
| **P3b** Gyro readiness | Closed, tests | Mixed reads with XLDA and TDA alone still wait for GDA (`test_basic.cpp:1277`). |
| **P3c** Sampling cadence | Closed, tests | Nine cases cover gyro and low-power temperature cadence (`test_basic.cpp:3162`). At 1.6 Hz, predicted temperature cadence is [policy](chip-reference/12_source_ambiguities.md#temperature-cadence-at-16-hz-accelerometer-odr). TDA remains mandatory. |
| **P3d** Diagnostic limits | Closed, tests | `test_basic.cpp:2508–2615` checks that reads through `0x75` and timestamp reset `0xAA` succeed. Reads past that boundary and unsafe encodings are rejected without I/O. |
| **P4a** HIL provenance | Narrowed, documentation | The S2 banner identified a dirty `40ba050` tree. The [contemporaneous record](https://github.com/janhavelka/LSM6DS3TR/blob/08ae29581529434750785b35d7b49ac6de5687e3/docs/HIL_VALIDATION.md#L154-L176) associates those changes with `1419ea2`. Neither a clean build of that commit, the v2.1.0 release, nor current main was demonstrated. |
| **P4b** Guard list | Closed, instructions | [README](../README.md#L914) and [IDF guide](IDF_PORT.md#L109) now list the checker self-test. CI already ran it. |

For P2a, under maximum readiness delays the default-profile tests measure
`16 × (n + 1) + 98` on success and `+99` with the injected shutdown failure.
The older `+86/+87` totals belong to September. The public ceiling reserves
`+130` across profiles. Its [fixed work](chip-reference/11_self_test_and_calibration.md)
is 3 preflight + 8 route mask + 20 normal + 1 cleanup + 98 restoration.
The corrected comment in `maximumSelfTestTransactions()` includes the possible
held-output release in the 98 restoration callbacks. The compiled ceiling stayed unchanged.

## Retained branch findings

Compared the [industry-readiness report](https://github.com/janhavelka/LSM6DS3TR/blob/035eff530e72ea43e4b42b02df0ea2ff05e33383/docs/LSM6DS3TRC_INDUSTRY_READINESS_AUDIT.md)
with its `4e0ce5f` source and the [later dispositions](RETAINED_BRANCH_AUDIT.md).
The exploration branch had one unique commit. All 11 files were under `docs/`.
The other six retained tips were ancestors of `87ca643`. No implementation
merge is indicated.

| Finding | Verdict | What changed or was overstated |
| --- | --- | --- |
| **H1** Framework coupling | Narrowed, fixed | The Arduino include and clock fallback were real. The old native environment also existed. The current [binding](../include/LSM6DS3TR/Config.h) injects callbacks and `poll` takes owner time. The core timing guard passes. |
| **H2** Raw writes | Closed | Raw access once allowed hazardous bank/interface changes. `_safeDiagnosticWrite` rejects those encodings. Accepted writes invalidate trust before the attempt, including ambiguous failures (`test_basic.cpp:2508,2679`). |
| **H3** Partial configuration | Closed | Restoring the old software FIFO config could conceal partial writes. `_fail` and `_invalidateConfiguration` preserve unknown state and effects. Tests cover failed writes and cancellation (`test_basic.cpp:761,797,932`, `test_fifo.cpp:599`). |
| **H4** Fourth dataset | Narrowed, fixed | Missing fourth-source/decimation controls were real. The old raw-word API did not demonstrate corrupt decoded records. Typed mutually exclusive layouts now follow AN5130 Tables 73–74 (`test_fifo_fourth.cpp:96,169,197`). External datasets remain outside scope. |
| **H5** Reset sequence | Narrowed, fixed | Missing sensor preparation and immediate BOOT polling were real. SW_RESET bit polling itself is allowed. `_stepResetBoot` orders preparation, delay, bounded polls and replay (`test_basic.cpp:1467,1520,1674`). |
| **H6** Error reporting | Narrowed, fixed | Identity reads flattened transport errors but retained detail and distinguished a wrong ID. `_stepProbe` now forwards failures (`test_basic.cpp:477`). Configuration state and application health policy need no duplicate error enums. |
| **H7** FIFO latency | Narrowed, fixed | The cost estimate applied to a full caller loop. One successful `readFifoWord` took two transfers. Current `startFifoRead` limits total callbacks to `2 × maxWords + 3` and respects the poll budget. Purge is separate (`test_fifo.cpp:321,763`). |
| **H8** Hardware evidence | Narrowed, R1 | Missing evidence at the old snapshot did not prove hardware failure. Older S2 and S3 results exist. They cannot qualify a later firmware image. |
| **M1** Ignored time | Closed | `tick` ignored its argument and used a status read plus one burst. `poll` uses owner time, absolute deadlines and a transaction budget (`test_basic.cpp:397,507`). |
| **M2** Driver copies | Narrowed, fixed | Copying state was possible. No observed dual-owner failure was supplied. Copy and move are now deleted and checked (`test_compile_contracts.cpp:59–66`). |
| **M3** Timeout detail | Narrowed, fixed | The old adapter reported a short read without its underlying cause. This overlaps 1.3. Native HAL status survives, without guessing which ACK failed. |
| **M4** Validation coverage | Narrowed, fixed | Old code already validated callbacks and timeout. Missing individual negative tests and an optional clock were the gaps. `validateDriverConfig` and `test_basic.cpp:169,3670` cover validation and forwarding. |
| **M5** Gyro HPF labels | Narrowed, fixed | Old cutoff labels were wrong. The ODR-dependent explanation was also wrong. Datasheet Rev 3 Table 70 specifies 16, 65, 260 and 1,040 mHz (`test_compile_contracts.cpp:32–39`). Settling is a separate R2 question. |
| **M6** Sample freshness | Narrowed, fixed | At `4e0ce5f` the converted getter consumed readiness, the raw getter could repeat, and temperature lacked its own ready check. `_stepSample` now limits freshness to requested ready fields and gives direct reads none (`test_basic.cpp:1128,1157,1252`). |
| **M7** SPI scope | Narrowed, documentation | The old README already described an injected I2C transport. Discussing silicon SPI capabilities could confuse readers, but supplied no evidence of a promised SPI API. The [support matrix](chip-reference/13_library_support_matrix.md) explicitly excludes SPI host transport. |
| **M8** CI coverage | Narrowed, fixed | The missing IDF checker/builds were real. A search tool skipping dotfiles shows nothing about CI coverage. [CI](../.github/workflows/ci.yml) now runs checker tests and builds IDF 5.4.4 for S2 and S3. |
| **L1** SA0 voltage | Narrowed, fixed | `AGENTS.md` now specifies logic high in the `VDD_IO` domain (datasheet pp. 20, 24, 39–40). The public `SA0_VDD` name and both addresses are unchanged. |
| **L2** Consumer macros | Closed | The public header no longer undefines `DISABLED`. The consumer macro survival check is in `test_compile_contracts.cpp:6–16`. |
| **L3** Wiring notes | Narrowed, guidance | Some wiring facts were already in the old manual. [Pin selection](chip-reference/02_pinout_and_signals.md) and [electrical limits](chip-reference/03_electrical_and_timing.md) cover CS, SA0 and pull-ups. Physical proof belongs to R1. |
| **L4** Scaling tables | Narrowed, maintenance | The report identified possible drift between tables. Its recommendation to centralize units was reasonable. The scale checks found no wrong multiplier. See datasheet p. 21 and `test_basic.cpp:241,261,278`. |
| **L5** Package archive | Reject as a live finding | The auditor already removed the generated archive. `.gitignore` excludes archives and `tools/check_package_contract.py` checks the exported files and links. |

Three additional partial marks in the old checklist warrant separate treatment.

- **1.6 Hz** — Reject a missing-validation interpretation. `4e0ce5f` already tested
  rejection for high-performance acceleration and for gyro. See current
  `accelOdrAllowed`, `gyroOdrAllowed` and `test_basic.cpp:191`.
- **FIFO status** — Retain only the historical high-bit coverage gap, closed
  under P3a. A zero count alone cannot decide overrun or empty status.
- **Interrupt routing** — Software now checks pin/source combinations, activation
  order and fault effects (`test_interrupts.cpp:132,241,402`). Electrical
  verification still belongs to R1.

### Qualification

**R1 remains open for deployment.** The [HIL guide](HIL_VALIDATION.md)
records an S2 campaign with no validated +Z calibration fixture or hour soak.
The [S3 soak](https://github.com/janhavelka/LSM6DS3TR/blob/08ae29581529434750785b35d7b49ac6de5687e3/docs/HIL_VALIDATION.md#L236-L243)
ran on `94126c8`. Test the actual candidate, backend, strap, orientation,
expected bus load and failure recovery before making corresponding claims.
Host tests cannot close these items.

**R2 delivered its four software features.** Motion FIFO
(`0cc5ef2`), fourth datasets and counters (`f7c2d5d`), routes and events
(`d35165d`), and filters (`10f6898`) are implemented. Their physical campaigns
remain outstanding. AN5130 Rev 1 Tables 14–16 exclude gyro HPF. Readback and
data-ready cannot establish [qualified settling](chip-reference/12_source_ambiguities.md#gyroscope-hpf-has-no-qualified-settling-bound).
The driver requires explicit direct opt-in and reports `FILTER_UNVERIFIED`.
Gyro FIFO and gyro bias calibration reject HPF. This is an intentional boundary.

## October independent review

The [prompt review](prompts/README.md#independent-audit-of-prompts-01-04)
compared `fc8bdef` with the corrections in `e4523fa`. Its individual claims
hold with the following limits.

| Topic | Verdict and current evidence |
| --- | --- |
| Self-test preflight | Closed. `_stepSelfTest` checks bank, identity and actual FIFO Bypass before writes (`test_interrupts.cpp:721,762`). |
| Last discarded output | Closed conservatively. `requiredSettleUs` reserves a replacement period beyond the vendor discard count. The extra period is library policy (`test_filter_operations.cpp:710`). |
| Interrupted output reads | Closed. A failed transfer can leave a pair held. The driver blocks sampling and calibration until replay releases the pair with a complete 14-byte read (`test_filter_operations.cpp:922,962`). |
| Acknowledgement effects | Closed. Sample and calibration reads now expose possible and confirmed effects as appropriate (`test_interrupts.cpp:1113`). |
| FIFO burst addresses | Closed, metadata. `_read` accounts for wrap at `0x3F`. A long FIFO burst cannot imply a later embedded-source read (`test_interrupts.cpp:1084`). |
| Diagnostic partial pairs | Closed. `_validDiagnosticRange` rejects an output range beginning on a high byte or ending on a low byte (`test_filter_operations.cpp:899`). |
| Read-only reconciliation | Closed. A trusted byte check preserves held-output uncertainty. Without verified state, `startReconcile` rejects that uncertainty (`test_filter_operations.cpp:922,1005`). |
| FIFO full-stop and rearm | Closed, tests. A whole-set producer model exercises retained coherent records, loss reporting and Bypass rearming (`test_fifo.cpp:389`). Hardware behavior remains unmeasured here. |
| BDU wording | Closed. A started byte pair is held. An entirely unread pair can update. No same-instant XYZ guarantee follows (AN5130 §4.4, p. 25). |
| Routes always disabled | Reject for current profiles. Typed routes exist. A zero watermark does not enable a route by itself (`test_interrupts.cpp:132,609`). |

## Archived integration audit

The [TunnelMonitor report](https://github.com/janhavelka/LSM6DS3TR/blob/d465e63/docs/TUNNELMONITOR_NODE_SUITABILITY_AUDIT.md)
and [reassessment](https://github.com/janhavelka/LSM6DS3TR/blob/a91a82a/docs/TUNNELMONITOR_NODE_SUITABILITY_AUDIT.md)
were retired in `c44a91a`. The following cross-check avoids reopening old
driver requests under different IDs. Current TunnelMonitor firmware, capacity
and wiring were outside this repository review.

| Finding | Verdict against this library |
| --- | --- |
| **LSM6-01** Sensing role | External. Product sensing role and board assignment require a product decision. Their absence cannot establish a library bug. |
| **LSM6-02** Lifecycle | Closed. `bind` and `unbind` are bus-silent. Configuration, recovery and power-down are explicit jobs (`test_basic.cpp:343,538,2696`). The old cumulative timeout was a budget estimate. |
| **LSM6-03** Exclusivity | Closed. `_checkStart`, diagnostic exclusion, bus-silent cancellation and token matching enforce ownership (`test_basic.cpp:432,447,896,2472`). |
| **LSM6-04** Freshness | Closed. At `d465e63`, `getMeasurement` checked `_hasSample` and could repeat data. Current results carry validity and freshness masks. Ready-checked temperature requires TDA (`test_basic.cpp:1177,1252,1362`). |
| **LSM6-05** Cached scale | Closed. `convertSample` uses scales stored in the result. A later reconfiguration cannot rescale the previous sample (`test_basic.cpp:1390`). |
| **LSM6-06** Coherence | Narrowed, fixed. BDU is required even for one managed sensor. It protects byte pairs. Simultaneous multi-axis capture is outside this guarantee. |
| **LSM6-07** Untrusted state | Closed. A diagnostic dirty flag alone once allowed interpretation. `_checkReadyForVerifiedConfiguration` now gates unknown and settling states (`test_basic.cpp:1413`). |
| **LSM6-08** Profile replay | Narrowed, fixed. The managed image is replayed and verified for supported fields. Arbitrary raw recipes have no replay guarantee (`test_basic.cpp:567,3011`). |
| **LSM6-09** Reset and boot | Closed. Same sequence issue as H5. The reset, boot and recovery regressions include transfer failures and bounded command polls (`test_basic.cpp:1618,1674`). |
| **LSM6-10** Settling | Closed. `validAfterUptimeMs` and deferred activation gate interpreted output (`test_basic.cpp:989`, `test_fifo.cpp:180`). |
| **LSM6-11** Health ownership | Narrowed, fixed. Competing health ownership was an integration risk. Diagnostics are now passive. A transport error alone cannot latch the driver offline (`test_basic.cpp:477`). |
| **LSM6-12** FIFO acquisition | Superseded. The old drain discarded data. The reassessment's purge-only restriction also expired. `startFifoRead` returns typed records and purge remains separate (`test_fifo.cpp:247`). |
| **LSM6-13** Event routing | Narrowed. Supported routing is replayable and source reads report effects (`test_interrupts.cpp:277,622`). GPIO choice is external. Unsupported event engines remain excluded. |
| **LSM6-14** Maintenance timing | Closed. The old optional clock could skip a wait. Maintenance jobs now use the same caller clock, deadlines and callback ceilings (`test_basic.cpp:1815,2248`). |
| **LSM6-15** Calibration | Narrowed. Finite bias and gravity checks plus an explicit fixture vector address the driver issue (`test_basic.cpp:312,2347,3285`). Product axes and persistence remain external. |
| **LSM6-16** Units and macros | Closed. The old helpers' units disagreed with their comments. Present sensitivity names specify micro-units per LSB. Macro hygiene is covered by L2. |
| **LSM6-17** Version mismatch | Narrowed, fixed. At `d465e63` the IDF manifest said 1.1.0 versus library 1.2.0. Both now say 2.3.0. Version checks and pinned CI builds cover that mismatch. The consumer's compatible IDF range is intentional. |
| **LSM6-18** Host capacity | External. Product IDs, schema and queue capacity are firmware questions. Historical capacity counts cannot be applied to today's host without inspecting it. |

## Verification and limits

- `.\scripts\pio.cmd test -e native` passed 249/249 with PlatformIO Core 6.1.19.
  The IDF checker tests passed 3/3 and HIL runner host tests passed 18/18.
  Core timing, CLI, IDF, generated version and chip documentation checks passed.
- Separate temporary C++17 checks compared all 65,536 signed inputs across
  four accel and five gyro scales with the [sensitivity table](chip-reference/03_electrical_and_timing.md#sensitivity-anchors).
  All 589,824 motion cases and 65,536 integer temperature conversions matched.
  The latter truncate the scaled delta toward zero before adding 25,000 m°C.
- A transport-injected `DEVICE_NOT_FOUND` and its detail reached the result
  and diagnostics. With BDU and IF_INC absent, purge rejected the setup.
  With both present, an empty FIFO succeeded without consuming a word.
- Strict Doxygen generation and the package contract passed. The package
  contained 37 files and 20 linked Markdown documents. Audit reports remain
  repository-only.
- The separate wait reproduction used the real core and the repository fake.
  No board was flashed, no firmware target was built locally, and no physical
  validation or deployment claim follows from these checks.
