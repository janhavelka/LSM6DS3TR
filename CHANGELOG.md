# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Complete typed accelerometer LPF1/LPF2/HPCF/input, slope/high-pass/reference
  and analog-bandwidth choices, gyro LPF1 FTYPE, and orientation LPF2 selection.
- Gyro HPF readback and explicit direct opt-in with FILTER_UNQUALIFIED state,
  FILTER_UNVERIFIED quality and independent per-quantity qualification. Qualified
  gyro HPF sampling remains unsupported because vendor settling tables exclude it.
- Immutable filter/rate/mode provenance in samples, FIFO/event and calibration
  results, and staged first reference-output discard before FIFO/route activation.
  Both CLIs expose the same typed edits, quality and low-ODR-aware deadlines.


- Typed shared INT1/INT2 electrical controls, supported per-pin DRDY/FIFO/step/
  timestamp routes and 6D/4D orientation profiles with exact thresholds.
- Bounded `startEventRead` with independent raw source observations, generation,
  host read times and explicit partial-read/acknowledgement evidence. Both CLIs
  expose atomic route/orientation edits and effectful event reads; external ISR
  notification examples keep all driver calls in the owner task.
- Typed mutually exclusive temperature and timestamp/step FIFO fourth datasets,
  shared internal/step-event collection triggers and 6.4 ms/25 us timer policy.
  Complete records retain raw counters, generation, counter epoch and truthful
  buffered-temperature quality without inferred clocks, totals or freshness.
- Fixed pedometer bank-A policy with powered-down staged writes/readback and
  proved main-bank restoration, plus explicit bounded `startCounterReset` and
  matching Arduino/native-IDF `counterreset` commands. Reset/bank/continuity
  effects remain visible after faults and cancellation. New physical cases are
  documented as **NOT RUN**.
- Typed internal gyro/accelerometer FIFO profiles with Bypass, FIFO stop-on-full
  and Continuous modes, ODR/decimation/watermark validation, a bounded untagged
  pattern helper and caller-buffer `startFifoRead` acquisition. Complete vectors
  carry token, configuration generation, immutable full scales and capture time;
  status/pattern, consumption, truncation and continuity evidence remain explicit.
- Matching Arduino/native ESP-IDF FIFO/profile commands, bounded behavioral FIFO
  fault regressions, precise support checks and repeatable physical qualification
  cases. New FIFO hardware qualification is **NOT RUN**; external sources,
  unrelated event engines and other omitted features stay unsupported.

- Added native behavioral coverage for parameterized transaction ceilings,
  their read/write enforcement, settling-state admission, FIFO high bits,
  gyro readiness, low-power temperature cadence, and diagnostic guards. The
  fake FIFO encoder now uses independent wire masks; the shipped decode was
  already correct.

### Changed

- Unified author, copyright and contact metadata: THYMOS Solution s.r.o.,
  Jan Havelka, info@thymos.cz.
- Validate canonical inactive filter fields and incompatible paths before I/O;
  slope/HP/reference calibration is rejected for its selected channel. Self-test
  preserves the actual verified filter profile and separate restoration failure.
- Extend source-backed timing across HPCF/FTYPE codes while preserving default
  encodings and trusted-reconcile gates. Configure/reset/recover ceilings are
  111/132/131; self-test reserves `16 * (samples + 1) + 130` callbacks.
  Filter transient and 6D physical qualification remain **NOT RUN**.


- Mask and verify routes before dependency changes, then activate and verify
  selected routes after full profile readback and settling. Maintenance restores
  the verified route profile and reports possible event-history loss. Power-down
  verifies routes and sensors off; raw nonzero route-mask writes are rejected.
- Keep DRDY pulse mode separate from global embedded-event latching. Timestamp
  end-counter has no readable source flag; explicit reset acknowledgement breaks
  its counter epoch. Physical electrical/pulse/loss/orientation tests are NOT RUN.
- Extended the single untagged pattern/decoder to three datasets (at most 96
  trigger ticks and 393 words) and reserved the complete enabled trigger group
  in the Continuous occupancy proof. Counter source/resolution/lifecycle changes
  invalidate continuity; ordinary reads/reconcile and same-resolution configure
  do not reset counters. Step-event batching makes no regular motion ODR claim.
- Read actual timestamp resolution before every configure/replay, including
  counter disable, and stage the required reset when the resolution changes.
  Preserve fixed bank-policy proof only for trusted read-only reconcile;
  destructive raw-read attempts and bind/unbind break counter continuity, and
  unknown-bank diagnostics remain fenced until main-bank selection is proved.
- Configuration establishes and verifies sensor/FIFO interpretation in Bypass,
  waits for settling, then activates collection. Interpretation-changing lifecycle
  operations reject a live FIFO before writes and require explicit bounded
  purge/stop maintenance first. Stop reports possible arrivals/residual loss and
  invalidates verified state; read-only reconciliation cannot reinterpret unknown
  queued words. The first complete vector from each enabled sensor is discarded
  after activation. Default polling snapshots remain the default configuration.
- Kept Continuous FIFO burst validity independent of undocumented OVER_RUN
  stickiness: a conservative post-read occupancy bound rejects possible hidden
  overwrite even when the bit clears and the pattern wraps to the expected
  index. Stop-on-full can retain coherent buffered records while FULL_SMART
  evidence marks global continuity lost.
- Extended callback and fixed-memory bounds for FIFO evidence while retaining
  32-byte maximum receive transfers, zero-I2C admission, owner budgets, immutable
  deadlines and exactly-once terminal results. Additive features select minor
  version 2.2.0 in package metadata and regenerate version artifacts; these
  changes remain unreleased, with no release tag or publication.

- Documented that `getDesiredProfile()`/`getVerifiedProfile()` can return
  `NOT_BOUND`, and restated `ConfigurationState::APPLYING` as "writing or
  verifying" to match the read-only reconcile that publishes it.

**Documentation**

- Scoped retained HIL evidence to its actual tested revision, not current
  `main`, and added the IDF checker mutation tests to both guard command lists.
- Rechecked all 11 original audit findings on 2026-09-08 and documented the
  remaining configuration-settling defect found while reviewing finding 2.4,
  its minimal fix, regression evidence, and fresh validation results in
  `docs/CODE_AUDIT.md`.
- Re-verified all 11 original code-audit findings against synchronized `main`
  on 2026-09-05. Refreshed `docs/CODE_AUDIT.md` with current code evidence,
  simpler-solution decisions, independent edge-case checks, and explicit
  validation limits; all findings were already resolved in the reviewed source.
- Completed the repository-only source-backed audit worklist as the
  `docs/CODE_AUDIT.md` finding-by-finding resolution report, including
  corrections to three proposed remedies and exact closure evidence.
- Recorded in the ambiguity ledger that `CTRL3_C.BOOT` self-clearing is a
  hardware observation, not a documented ST guarantee. ST attaches the
  automatic-clear statement to `SW_RESET` only.
- Replaced the accumulating per-release HIL evidence log with the single
  campaign that validates the current source, and generalized the
  third-party-specific integration section into a portable host-firmware
  integration boundary.

### Removed

- Removed the vestigial `mayChangeConfiguration` parameter from `_writeByte()`;
  all call sites passed `true`, so the flag suggested configuration-neutral
  writes that do not exist.
- Removed a dead store in `_pollOne()`: `poll()` is the sole authority for
  `PollResult::transactionsUsed` because only it knows the caller's budget.
- Removed unused boolean return values from the owner-soak start helpers; start
  rejection is already handled internally as a terminal harness failure.

### Fixed

- `poll(nowMs, 0)` now reports `waiting` between accelerometer reference
  readiness checks during configure, reset, boot and recovery. The status
  read still requires a positive transaction budget.
- Self-test now proves the current main bank, chip identity and FIFO Bypass
  before its first write. Failed preflight leaves hardware untouched; observed
  contradictions invalidate configuration provenance.
- Filter qualification waits one further output period after the vendor discard
  interval so the last rejected output has been replaced, including slow ODRs.
  Clarified that BDU locks a pair only after its read begins.
- Failed output reads retain possible BDU-held data evidence. Replay releases
  those pairs with one bounded discard before arming qualification; incomplete
  diagnostic output-pair ranges are rejected before I/O.
- Sample and calibration output reads now report their possible DRDY
  acknowledgement through the common hardware-effect flag, including ambiguous
  failed reads, without invalidating the verified configuration.
- FIFO bursts respect output-address rounding when reporting read side effects;
  long bursts no longer claim acknowledgement of later embedded-event sources.
- Included profile settling in both CLI examples' configure, reset/boot/
  recovery, reconcile, and self-test restoration deadlines, so supported slow
  profiles no longer time out solely because their settling exceeds a fixed
  command budget. Shared the bounded budget helper through `ProfileCli.h`.
- Made the native-IDF mapper-boundary checker inspect balanced definition
  bodies, so function reordering or forward declarations cannot bypass error
  classification checks. Added mutation regressions to CI.
- Armed new configuration settling gates from a fresh owner timestamp after
  the final managed-register readback, with one millisecond of quantization
  margin for nonzero intervals. Changing transaction budgets and time spent
  in callbacks can no longer cause early data validity. The shared fix also
  covers reset/boot/recovery replay, self-test restoration, and reconciliation
  from untrusted state; trusted reconciliation retains its original gate.
- Preserved fractional raw means in accelerometer and gyroscope calibration;
  the conversion now divides in floating point after accumulating the complete
  fixed-count sample set instead of truncating through an `int16_t` mean.
- Kept per-operation mismatch evidence separate from lifetime diagnostics, so
  a later successful operation no longer inherits an older configuration
  mismatch while `diagnostics()` still retains that evidence.
- Made owner-visible timing evidence consistent: self-test and calibration now
  report post-burst cadence waits for positive and zero callback budgets, and
  final self-test averages clear the completed gate. Reset/boot/recovery and
  all four vendor self-test settle intervals are armed from a fresh
  post-write clock sample with a one-tick millisecond quantization margin.
  Ready-sample retries and self-test/calibration cadence gates now use the same
  fresh post-callback rule, so synchronous callback time cannot shorten them.
- Preserved an unexpired `SETTLING` gate across successful read-only
  reconciliation instead of recomputing and extending data validity.
- Replaced the Arduino `Wire` write and repeated-start read paths, which
  compressed or discarded native results, with pinned ESP32 HAL transactions.
  Timeouts stay typed and context-ambiguous failures retain raw native detail
  without being mislabeled as busy or as an address/data NACK.
- Kept the native ESP-IDF CLI available after I2C bus/device initialization
  failure and retained the typed initialization status in diagnostics. Error
  mapping is now context-specific: only address probing classifies
  `ESP_ERR_NOT_FOUND` as an address NACK, while resource/transfer errors remain
  generic with raw detail.
- Made owner-soak start rejection terminal instead of spinning in a phase with
  no accepted token, and replaced invalid full-scale range assertions in both
  HIL paths with exact raw-to-fixed-unit conversion checks while retaining
  maxima telemetry.
- Removed the redundant managed-sample BDU guard after verified-profile
  validation and clarified the retained, append-only optional status codes.
- Corrected the `DRDY_PULSE_CFG_G` (`0x0B`) diagnostic writable mask from
  `0xC0` to `0x81`. Datasheet Table 43 defines only `DRDY_PULSED` (bit 7) and
  `INT2_WRIST_TILT` (bit 0) as writable; the old mask permitted a reserved
  must-be-zero bit and rejected the one bit AN5130's wrist-tilt recipe writes.
  Added `MASK_DRDY_PULSED`/`MASK_INT2_WRIST_TILT` to `CommandTable.h` and
  pinned both directions in the native suite.
- Resolved the pre-operation configuration snapshot through
  `configurationState(nowMs)` instead of the raw member, so an expired settle
  gate is captured as `KNOWN` before an operation begins.
- Fixed `tools/run_owner_soak.py`, which crashed immediately with a `TypeError`
  because its `watchdog_reset()` call was never updated for the required `chip`
  argument. The runner now takes `--chip` like `run_hil.py` and records it in
  the summary.
- Stop recompiling the framework on every PlatformIO build: `generate_version.py`
  also runs as a `post:` script and adds the build time and commit to project
  sources only.

- Corrected the `gyroSettleSamples` source citation to AN5130 Tables 15/16; the
  previous comment named Table 13, which is the accelerometer table and has no
  FTYPE column. The returned counts were already correct.

**Documentation**

- Corrected the reset/boot guard comment to distinguish the vendor's 15 ms
  BOOT interval from the conservative SW_RESET policy, and corrected the
  audit report's attribution of mismatch-clearing evidence to reconciliation.
- Repaired stale repository-audit and changelog links exposed by the strict
  Doxygen and package-contract validation passes.
- Corrected seven off-by-one/two datasheet page citations in the chip-reference
  register map, added the missing ESP32-S2 build/upload step to the HIL guide,
  brought the `AGENTS.md` repository tree and target statement up to date, and
  refreshed the `SECURITY.md` supported-version table.

## [2.1.0] - 2026-08-05

### Added

- Expanded the fixed-memory Arduino and native ESP-IDF bring-up CLIs with
  complete bus/configuration/transport diagnostics, current-job progress,
  cached last-result inspection, the `help`/`version` aliases, and explicit
  bus-readiness evidence.
- Added application-owned ACK scanning of both valid SA0 addresses, runtime
  `0x6A`/`0x6B` selection, and 100/400 kHz bus-frequency controls. Address
  changes reset driver provenance and require a new identity/configuration
  proof; ACK scanning never substitutes for WHO_AM_I.
- Added a shared framework-neutral `ProfileCli.h` with atomic staged setters for
  every `DeviceProfile` field, complete-profile validation, explicit rejection
  of the BDU/FIFO/interrupt/filter invariants that version 2 does not support,
  and exhaustive native parser/atomicity tests.
- Added cooperative `stress` and `stress_mix` sessions with exact counts,
  cancellation, bounded progress output, terminal/result/transaction checks,
  sample provenance validation, stable configuration-generation checks, and
  first/last failure plus transport-delta summaries.
- Extended the targeted HIL runner with bus scan/address/frequency ownership,
  staged profile apply/readback/restore, all sample quantity/readiness modes,
  exact stress rotations and cancellation, complete diagnostic/mismatch
  evidence, cached-result inspection, and an expanded bus-silent invalid-input
  matrix. The expanded campaign completed on the ESP32-S2 fixture with 1,634
  final successful callbacks, zero final transport failures, both self-tests,
  gyroscope calibration, and 94 strict invalid-input checks. Accelerometer
  calibration was explicitly omitted because no validated gravity-orientation
  fixture was available.

### Changed

- Kept the Arduino and native ESP-IDF operator grammars aligned while retaining
  native transports: application-owned `Wire` on Arduino and
  `driver/i2c_master.h` add-before-remove device-handle replacement on ESP-IDF.
- Documented self-test/calibration arguments, maintenance boundaries, staged
  profile values and ordering, cooperative stress semantics, diagnostic
  evidence, and the short `PLATFORMIO_CORE_DIR=C:\pio` Windows extraction
  workaround throughout the README, native-IDF, and HIL guides.
- Updated CLI/IDF contract guards and HIL-runner unit tests for the expanded
  command surface, strict arity, output records, and framework boundary.

### Fixed

- Prevented more than one completed console command from running in an owner
  turn and sampled monotonic time after input handling, so a newly started job
  cannot be polled with an earlier timestamp or share a turn with another
  immediate diagnostic transfer.
- Made failed Arduino bus initialization remain explicit and gate later bus
  operations instead of allowing a zero-I2C bind to imply that the application
  transport was ready.
- Cleared cached terminal evidence when binding identity changes, preventing an
  old-address result from being presented as evidence for the newly selected
  device.
- Reset poll-progress evidence at job admission, rejected zero-transaction
  stress results, and made calibration deadlines scale with the verified ODR
  and requested sample count instead of imposing a fixed 30-second ceiling.
- Preserved the working native ESP-IDF device handle until its replacement is
  allocated, exposed candidate-cleanup evidence, retained at most one failed
  cleanup handle for bounded retry, and kept selected/actual address state
  repairable after a rollback failure.
- Hardened the targeted HIL oracle against truncated profile/sample records,
  successful-status invalid commands, zero-I2C stress summaries, reversed job
  timestamps, stale serial result records, missing raw/full-scale/quality
  evidence, valid zero-byte transport-error details, and incomplete
  default/custom calibration grammar coverage.
- Added explicit ESP32-S2 HIL endpoint support with target-selectable watchdog
  reset, asserted-DTR TinyUSB operation, and fixture-specific flash/PSRAM
  metadata assertions while preserving the existing ESP32-S3 defaults. The
  runner can explicitly skip accelerometer calibration when no validated
  gravity-orientation fixture is available and records the omitted coverage.
- Made Arduino example bus startup pass the owner-selected clock atomically to
  `Wire.begin()` instead of requiring an immediate S2 clock reconfiguration,
  and retained the exact bus-initialization code/detail/message in diagnostics.

### Removed

- Removed the superseded implementation-manual forwarding stub and unsafe
  legacy monolithic extraction. The maintained chip reference, official ST
  datasheet and application note, their offline text extracts, and the optional
  application-math design-tip PDFs remain available in the repository.

## [2.0.1] - 2026-08-03

### Added

- Promoted the vendor-audited LSM6DS3TR-C notes into a packaged,
  Doxygen-linked `docs/chip-reference/` source of truth for engineers and AI
  coders, with an official-source manifest, explicit ST ambiguity ledger,
  filter/settling and FIFO semantics, exact self-test procedures, and a
  library support matrix.

### Changed

- Updated the pinned pioarduino platform from `54.03.20` to `55.03.311`
  (Arduino-ESP32 3.3.11, ESP-IDF 5.5.5) and raised the CI PlatformIO Core pin
  to the platform's required 6.1.19 release.
- Declared the validated ESP32-S3 fixture's 4 MB flash and 2 MB QSPI PSRAM
  explicitly and removed the obsolete original-ESP32 PSRAM cache workaround
  from ESP32-S3 builds. Other S3 hardware must override these fixture values.
- Updated the physical HIL runner for esptool 5 command names, runtime platform
  and memory verification, strict self-test/calibration success, and zero final
  transport failures.
- Revalidated the upgraded stack at commit `94126c8` on the ESP32-S3 fixture
  with the complete targeted campaign and a one-hour owner soak: 35,989 ordered
  samples, 54,461 successful transport callbacks, 11 paired maintenance
  cycles, and zero operation, contract, or transport failures. Later driver
  corrections received focused campaigns rather than another soak.
- Made both HIL runners require an explicit serial port, derive the expected
  library version from `library.json`, and share their temporary evidence-path
  helper instead of retaining fixture-specific or duplicated defaults.
- Consolidated current repository-only links and physical evidence in the
  README and HIL guide, including exact tested revisions and the prior platform
  baseline. Reclassified the implementation extraction as non-API source
  material and removed it from the generated public API reference.
- Preserved the old monolithic extraction as a clearly unsafe repository-only
  audit archive instead of allowing its stale recipes and duplicated sections
  to compete with the maintained reference.
- Re-audited the live ST product page, Rev. 3 datasheet, Rev. 1 AN5130, current
  v2.2.2 standard driver, near-name parts, and current manufacturing notices.
  No newer LSM6DS3TR-C silicon-document revision or programming migration was
  found; expanded the maintained reference with the newly checked electrical,
  protocol, filter, FIFO, sensor-hub, embedded-engine, and ambiguity details.
- Made the Windows PlatformIO wrapper honor `PLATFORMIO_CORE_DIR` before the
  default user package store, matching the HIL tooling and allowing a
  short-path Core to avoid incomplete framework/toolchain extraction.
- Enabled the native build's warning set to match embedded builds, centralized
  internal self-test/calibration/FIFO bounds, and reused the canonical
  accelerometer sensitivity helper in calibration.
- Hardened package validation to compare every archived file byte-for-byte
  with the release tree, preventing a stale same-name archive from passing.

### Fixed

- Made the Windows watchdog-reset HIL path recognize esptool 5's observed
  post-reset serial-disconnect error only after it reports the expected chip
  and watchdog reset, while retaining the port-reappearance proof.
- Updated the ESP32-S2 post-upload reset spelling for esptool 5.
- Replaced invalid email CODEOWNERS entries and their redundant path-specific
  copies with the repository administrator's verified GitHub account.
- Aligned the bounded accelerometer and gyroscope self-test stages with AN5130
  Figures 37 and 36: exact control images, 52 Hz / +/-4 g and 208 Hz /
  +/-2000 dps modes, one discarded sample per phase, and the vendor's
  100/150/50 ms settling gates.
- Requalified the corrected self-test and all other public operation families
  on the ESP32-S3 fixture: 1,178 successful transport callbacks, zero transport
  failures, both self-tests and calibrations successful, and all 40 strict
  invalid-input checks passing.
- Corrected translated chip guidance for I2C auto-increment, SPI framing,
  `XL_HM_MODE`, FIFO mode values and transitions, embedded-bank defaults,
  gyroscope filter bandwidth/current, dynamic register defaults, and
  mode-dependent ODR encoding; vendor contradictions are now recorded rather
  than silently resolved.
- Corrected self-test sample cadence to the configured vendor test ODRs
  (20 ms accelerometer, 5 ms gyroscope) and enforced the AN5130 terminal order:
  tested sensor Power-Down, self-test disable, then managed-profile restoration.
- Applied that self-test terminal order to active-stimulus failure exits as a
  bounded cleanup pass. The hard ceiling is now
  `16 * (samples + 1) + 87`, including one worst-case cleanup callback.
- Made reset, boot, and recovery explicitly activate the accelerometer in
  high-performance mode before the command even when the desired profile has
  it powered down. The exact reset/boot and recovery ceilings are now 89 and
  88 callbacks.
- Made FIFO purge require the unread count and `FIFO_EMPTY` to agree in both
  directions, preventing both false success and a destructive read while the
  device asserts that the FIFO is empty.
- Corrected the maintained high-ODR HM-mode table: 416 Hz through 6.66 kHz are
  high-performance regardless of the HM bit; the public API rejects an
  impossible low-power/normal request rather than an invalid register code.
- Made `convertSample()` reject contradictory ready-checked/direct freshness
  provenance atomically instead of accepting evidence the driver itself never
  emits.
- Re-ran the targeted physical campaign after the datasheet corrections,
  failure-path hardening, and final `2.0.1` release audit. The release-candidate
  run covered every public operation family, both self-tests/calibrations, and
  all 40 invalid inputs with 825 successful callbacks and zero transport
  failures. Per request, no additional one-hour soak was run.

### Removed

- Removed obsolete native Arduino stubs, unused example/checker symbols,
  no-op source-filter entries, empty timing-guard exception machinery, a dead
  probe parameter, and the unused generic internal block-write path.
- Removed the tracked post-tag `LSM6DS3TR-2.0.0.tar.gz` build artifact and
  redundant native PlatformIO entries; generated release archives are now
  ignored.

## [2.0.0] - 2026-07-22

### Added

- Zero-I2C `bind()`/`unbind()` lifecycle with an application-owned
  `DriverConfig` transport binding.
- One fixed-memory operation model for probe, configuration, sampling, reset,
  boot, recovery, reconciliation, power-down, self-test, calibration, and
  destructive FIFO purge.
- Absolute 64-bit operation deadlines, caller-selected transport budgets,
  hard total callback ceilings, bus-silent cancellation, 64-bit nonzero
  operation tokens, and exactly-once terminal result delivery.
- Atomic raw sample results with validity/freshness masks, a 64-bit sequence,
  configuration generation, read uptime, and immutable full-scale provenance.
- Explicit configuration states, verified profile readback, settling gates,
  mismatch diagnostics, and ambiguous/partial hardware-effect reporting.
- Allocation-free fixed-unit conversion, sensitivity, timing, validation, and
  calibration helpers independent of mutable driver state.
- Native ESP-IDF CI jobs for ESP32-S2 and ESP32-S3 using the published
  ESP-IDF 5.4.4 image.
- Repeatable targeted CLI HIL tooling and a low-output ESP32-S3 owner-soak
  harness that validates all measurement quantity/readiness combinations,
  operation identity, transaction budgets, provenance, conversion, and
  transport health.

### Changed

- Completed Doxygen contracts for the owner-safe public types, helpers,
  operations, result provenance, and diagnostic boundary.
- Made undocumented public API, missing parameter documentation, and Doxygen
  documentation errors fail both clean local generation and CI.
- Consolidated ESP-IDF guidance into `docs/IDF_PORT.md`, removed the duplicate
  implementation note, included the maintained guide in package exports, and
  clarified documentation validation and ownership language across the README
  and contributor guidance.
- Added a documentation map that distinguishes maintained contracts from
  source references and generated pages.
- Replaced the managed synchronous/offline driver with an externally scheduled
  owner-safe driver. Applications own bus locking, retries, health, backoff,
  and recovery policy.
- Production configuration is one replayable `DeviceProfile`. Version 2
  supports polling snapshots and requires FIFO plus interrupts disabled.
- Reset, boot, self-test, and calibration are staged operations with visible
  waits and restoration outcomes.
- Self-test and calibration enforce three-check per-sample readiness limits and
  zero-I2C sampling cadence; self-test reserves its full restoration budget
  and explicitly wakes then restores a configured sleeping gyro.
- Poll progress now includes cumulative callback use and its hard ceiling.
  Self-test exposes a failed primary status at a bus-silent poll boundary before
  a later poll begins restoration.
- Public callback ceilings are probe 2, configure 68, sample 66, reset/boot 88,
  recover 87, reconcile 35, and power-down 8 worst case (6 from the main bank).
  Self-test remains `16 * (samples + 5) + 80`, calibration is `4 * samples`,
  and FIFO purge is `maxWords + 5`.
- Ready-checked sampling spaces unsuccessful status reads by the slowest
  requested cadence instead of a fixed 1 ms loop. Motion follows its configured
  ODR; temperature follows the AN5130 12.5/26/52 Hz cases and remains available
  from a non-power-down sleeping gyro.
- Calibration requires an explicit expected acceleration vector instead of
  assuming a Z-up product installation.
- Diagnostic raw register access is one-transaction, excluded during active
  jobs, and invalidates configuration provenance on accepted writes. Writes
  now enforce per-register masks and reject reserved bits or illegal encodings
  before I2C.
- Arduino and native ESP-IDF examples now demonstrate the same compact
  token/start/poll/cancel/take command surface with fixed input buffers.
- The examples reject entire overlength command lines and validate sample and
  calibration arguments exactly instead of executing truncated/defaulted input.
- Every CLI command now rejects surplus arguments, and terminal records are
  flushed before accepting more console work.
- Public fixed-memory transport bounds are exposed as 33 write bytes including
  the register prefix and 32 read bytes for external-owner capacity checks.
- PlatformIO Core, pioarduino platform archive, and CI ESP-IDF version are
  pinned. The IDF component supports the ESP-IDF 5.4 line.
- Library packages use an explicit minimal export whitelist, with archive
  contents enforced by a CI contract check.

**Documentation**

- Re-audited every TunnelMonitor suitability finding against the version 2
  API and the authoritative local TunnelMonitor-node ownership/capacity
  contracts.
- Documented operation classes, transaction/deadline behavior, concurrency,
  ISR restrictions, cancellation, ambiguous effects, provenance, migration,
  TunnelMonitor-node ownership fit, physical validation, and the remaining
  product decisions.
- Recorded the completed one-hour ESP32-S3 owner-path HIL result: 35,988
  samples and 54,459 successful transport callbacks with zero failures.

### Removed

- Removed completed TunnelMonitor audit/fit artifacts and obsolete version 1
  HIL evidence from the current documentation set; their history remains in
  Git rather than appearing as version 2 validation.
- Removed duplicate generated text and derived summaries for optional vendor
  design-tip PDFs. The original PDFs remain available as source material.
- Synchronous `begin()`/`end()`/`recover()`, `tick()`, synchronous setters and
  reads, cached measurement getters, driver-owned `OFFLINE` admission policy,
  and blocking self-test/calibration APIs.
- The incomplete FIFO acquisition/configuration surface and raw interrupt/event
  configuration claims. FIFO purge remains explicitly destructive maintenance.
- Stale broad CLI helpers and version 1 command-contract requirements.
- The version 1-only HIL runner and obsolete evidence. Version 2 now has
  separate targeted CLI and low-output owner-soak procedures.

### Fixed

- Fixed GitHub Actions documentation generation by installing Graphviz and by
  giving the documentation map a non-README filename compatible with Ubuntu's
  Doxygen 1.9.8 package.
- Replaced the unavailable `espressif/idf:v5.4.0` CI image with the published
  `v5.4.4` image for native ESP32-S2 and ESP32-S3 builds.
- Updated first-party GitHub Actions to their Node.js 24 majors, removing
  runtime deprecation warnings from hosted CI runners.
- Prevented stale results from being attributed to a later request through
  token correlation and exactly-once consumption.
- Prevented cached raw samples from being converted with a newer full-scale
  setting by carrying scale provenance in each sample.
- Prevented interpreted measurements while configuration is unknown or sensor
  output is settling.
- Enforced BDU for managed multi-byte samples and independent validity of
  acceleration, angular-rate, and temperature fields, including TDA readiness
  for every request containing temperature.
- Enforced the 208 Hz low-power/normal ceiling for both sensors and made
  power-down available from any bound idle state while proving only exact zero
  accelerometer/gyro ODR registers and leaving configuration unconfigured.
- Partitioned total callback limits so sampling reserves its burst and
  reset/boot/recovery reserve a complete profile replay/readback budget.
- Made configure validate WHO_AM_I before its first write and made positive
  chip-ID mismatches from probe, configure, reset, boot, reconcile, recovery,
  and FIFO purge invalidate prior verified provenance. Reconcile checks
  identity before managed readback.
- Added main-register-bank prechecks before identity-dependent operations.
  Reset/boot verify an explicit bank clear; power-down does so conditionally
  when its precheck finds an alternate bank, then validates identity before its
  ODR writes. Public ceilings include these callbacks.
- Added the required bus-silent boot/reset inaccessible interval and verified
  profile replay/readback.
- Rejected non-finite or invalid calibration inputs and removed the public
  `DISABLED`, `LOW`, and `HIGH` macro collisions.
- Rejected gyroscope bias calibration while the verified gyro is sleeping,
  without performing I2C.
- Corrected the sensor-sync register addresses to `TIME_FRAME=0x04` and
  `RES_RATIO=0x05`. Sensor-sync and DRDY-pulse controls are now managed and
  verified as zero; diagnostic writes invalidate provenance for reconciliation.
- Corrected gyro high-pass cutoff names/encodings as register facts and made
  high-pass production profiles explicitly unsupported because authoritative
  settling tables exclude them. Also restricted offset and snapshot-profile
  combinations whose register effects were not safely represented.
- Made settling calculations account for documented accelerometer discard
  counts and gyro turn-on/filter delay instead of using a coarse fixed bound.
- Made self-test use at least five averaged samples per phase, temporarily
  remove user-offset effects, establish the required opposite-sensor modes,
  preserve the exact original profile, and reserve the corrected restoration
  ceiling.
- Made conversion reject internally inconsistent raw provenance while carrying
  sample quality into converted output.
- Made FIFO purge verify device identity and IF_INC/BDU before consuming data,
  and treat an overrun's zero encoded unread count as full/data-lost state; it
  also verifies the main bank and its public ceiling is `maxWords + 5`.
- Made passive diagnostic time identify the last transport error specifically,
  rather than moving on successful transfers.
- Prevented zero-length/null internal transfers and transfers larger than the
  driver's fixed transaction buffers before invoking application callbacks.
- Synchronized `library.json`, `Version.h`, `idf_component.yml`, and Doxygen
  project versions from one source.
- Removed unrelated TunnelMonitor dependency-pin generation from the library's
  version metadata script.

## [1.2.0] - 2026-06-25

### Added

- ESP-IDF component metadata (`CMakeLists.txt`, `idf_component.yml`) for the
  framework-neutral driver core.
- Native ESP-IDF basic example using `app_main`, fixed-buffer CLI input, and
  ESP-IDF `driver/i2c_master.h` callbacks.
- IDF example contract check covering native command coverage, required ESP-IDF
  components, native I2C symbols, and absence of Arduino compatibility facades.
- `Err::I2C_BUSY`, `Err::FIFO_OVERRUN`, `Err::CALIBRATION_UNSTABLE`, and
  `Err::CALIBRATION_ORIENTATION`.
- `CalibrationLimits` in `Config` plus blocking/staged calibration quality
  checks that reject unstable or wrongly oriented captures without updating bias.
- Core `SelfTestResult` and `runSelfTest()` API for bounded accelerometer and
  gyroscope self-test.

### Changed

- `library.json` now advertises both Arduino and ESP-IDF framework support.
- Removed the private platform time shim; the core now relies on injected
  `Config::nowMs` and otherwise uses 0 for timestamps.
- Staged sample jobs now arm ready deadlines from the first positive-budget
  `poll(nowMs, ...)` that executes the status-read step, and poll-completed
  samples use the raw-burst poll timestamp.
- FIFO convenience reads now report overrun explicitly and treat zero unread
  words as empty even if the empty flag is not set.
- Arduino and ESP-IDF CLI `selftest` commands now call the core self-test API.

**Documentation**

- Documented the staged poll clock contract, `poll(..., 0)` no-progress
  behavior, CLI job grammar, job cancel caveat, HIL evidence, and remaining
  release gates.

### Fixed

- Transport callback `IN_PROGRESS` leakage is normalized to `I2C_BUSY` and
  tracked as a transport failure.
- README transport callback sample now applies `timeoutMs` and points to the
  tested example transport helper.

## [1.1.0] - 2026-05-17

### Added

- `SettingsSnapshot`, `getSettings()`, `settings()`, `driverState()`, `hasSample()`, `sampleTimestampMs()`, and `sampleAgeMs()` for cache-only diagnostics.
- `StatusReg` / `readStatus(StatusReg&)` and `SensorHubData` / `readSensorHub()` for decoded status and sensor-hub output readback.
- `Err::CONVERSION_NOT_READY` alias and `Status::is(Err)` for cross-library status handling.
- CLI commands for `begin`, `whoami` / `id`, `shub [N]`, decoded `status`, and expanded FIFO status output.
- CLI diagnostics for `steps`, `funcsrc1`, `funcsrc2`, and `wtstatus`, including decoded pedometer, embedded-function, wrist-tilt, sensor-hub, and slave-NACK source flags.
- Command-table masks for `FUNC_SRC1`, `FUNC_SRC2`, and `WRIST_TILT_IA` source-bit decoding.
- Native coverage proving latched `OFFLINE` blocks normal I2C operations without touching the bus while explicit recovery/reset paths remain available.
- Native coverage asserting exact datasheet `CTRL10_C` writes for timestamp, pedometer, significant motion, tilt, wrist tilt, and step-counter reset.
- README documentation for the single-threaded, non-ISR driver contract and explicit recovery model.

### Changed

- Doxyfile inputs now include the implementation manual while keeping extracted
  math-heavy design tips out of generated API docs.
- Reference documentation now uses human-readable vendor PDF names and separates compact IMU notes from full PDF/application-note extractions under `docs/extracted-md/` and `docs/pdf-extracted-md/`.
- Explicit recovery/reset bypass internals now use the shared `ScopedOfflineI2cAllowance` / `_reassertOfflineLatch()` procedure so failed recovery attempts that begin from `OFFLINE` keep the latch asserted.
- Hardened cached configuration setters so invalid enum values are rejected before I2C and cached state rolls back on failed writes.
- `begin()` now clears stale health, config, feature, and sample state before validation, and normalizes `offlineThreshold = 0` to one.
- `IN_PROGRESS` statuses are health-neutral.
- Documented direct-register access bounds and bounded calibration/reset polling behavior.
- Health behavior is now standardized on latched `OFFLINE`: normal public I2C operations return `BUSY` with `Driver is offline; call recover()` and do not touch I2C until `recover()` succeeds.
- CLI `odrxl` now bridges power-mode transitions automatically when moving into or out of accel-only 1.6 Hz low-power operation.
- CLI `stress` now uses independent data-ready polling for active accel/gyro channels, reports per-channel sample rates, stops reading channels once their target is reached, and keeps progress counts tied to the requested target.
- CLI stress progress keeps coloring limited to `ok=` and `fail=` values.

### Fixed

- Made accel/gyro bias capture exit with `TIMEOUT` even if the injected millisecond source stalls while data-ready never asserts.
- Made `recover()` record chip-ID mismatches in health tracking and made reset/boot raw polling failures update health.
- Rejected out-of-range public raw register addresses and invalid register blocks before touching the bus.
- Corrected `CTRL10_C` embedded-function bit positions so timestamp, pedometer, significant motion, tilt, wrist tilt, and step reset write the datasheet-defined values.
- Fixed pedometer enable behavior observed on hardware: `pedo 1` now enables the durable step counter path instead of setting the wrong control bits.
- Improved invalid ODR/power-mode error messages for accel and gyro low-power constraints.
- Removed the async combined-measurement restriction from CLI `stress` by reading active ready channels independently, so mismatched accel/gyro ODRs can be stress-tested.
- Prevented temperature-ready events from masking accel/gyro stress timeouts.

## [1.0.0] - 2026-04-06

### Added

- Initial full-featured release of the LSM6DS3TR-C IMU driver library
- Managed synchronous driver with 4-state health tracking (UNINIT, READY, DEGRADED, OFFLINE)
- Transport-agnostic I2C interface via function pointer callbacks
- Full register map in `CommandTable.h`
- Accelerometer support: +/-2g, +/-4g, +/-8g, +/-16g full-scale, 1.6 Hz to 6.66 kHz ODR
- Gyroscope support: +/-125, +/-250, +/-500, +/-1000, +/-2000 dps full-scale, 12.5 Hz to 6.66 kHz ODR
- Temperature sensor readout (256 LSB/degC, +25 degC offset)
- Blocking direct-read API (`readAccelRaw`, `readGyroRaw`, `readTemperatureRaw`, `readAllRaw`)
- Non-blocking measurement API via `requestMeasurement()` + `tick()` + `getMeasurement()`
- Burst read of all 14 bytes (temp + gyro + accel) in a single I2C transaction
- Raw-to-physical-unit conversion helpers for g, dps, and degC
- Runtime configuration of ODR and full-scale via `setAccelOdr()` / `setGyroOdr()` / `setAccelFs()` / `setGyroFs()`
- Managed support for timestamp control, step counter access, embedded motion features, FIFO configuration, source-register reads, and direct register/block access
- Software bias calibration API: `setAccelBias()` / `setGyroBias()` / `accelBias()` / `gyroBias()`
- Blocking at-rest bias capture via `captureAccelBias(samples)` and `captureGyroBias(samples)` with bounded data-ready polling
- In-place bias correction helpers: `correctAccel()` / `correctGyro()`
- Software reset with bounded polling
- Probe (raw, no health tracking) and recover (tracked) diagnostics
- Block Data Update (BDU) and auto-increment (IF_INC) enabled by default
- Example CLI application (`01_basic_bringup_cli`) with calibration commands, FIFO control, register diagnostics, source-register reads, stress tests, and continuous streaming
- Common example helper headers and repository contract checks aligned with the other production I2C libraries in this workspace
- Native host tests with FakeBus coverage for lifecycle, validation, timestamp/FIFO helpers, direct-register refresh, failed-begin recovery, and bias workflows
- `generate_version.py` for automatic `Version.h` generation

### Changed

- Standardized the bringup CLI around the workspace family conventions with broader command coverage, version output, register dump/read/write commands, mixed stress testing, and real hardware self-test flow
- Converted CLI sample output to one line per sample and aligned converted CLI reads with software bias correction
- Expanded README coverage to document managed features, CLI usage, validation rules, and the managed-vs-raw split for advanced chip functionality
- Cleaned repository documentation links so they resolve correctly on GitHub instead of using machine-specific local paths

### Fixed

- Enforced documented accelerometer and gyroscope ODR versus power-mode constraints
- Enforced documented dependencies for timestamp, embedded functions, FIFO use, and async combined measurements
- Fixed `recover()` after a failed `begin()` by copying stored config before retrying initialization
- Added sensor-sync register constants (corrected in 2.0.0).
- Made public headers safe to include from Arduino translation units by removing the `DISABLED` macro collision around `FifoDecimation`

[Unreleased]: https://github.com/janhavelka/LSM6DS3TR/compare/v2.1.0...HEAD
[2.1.0]: https://github.com/janhavelka/LSM6DS3TR/compare/v2.0.1...v2.1.0
[2.0.1]: https://github.com/janhavelka/LSM6DS3TR/compare/v2.0.0...v2.0.1
[2.0.0]: https://github.com/janhavelka/LSM6DS3TR/compare/v1.2.0...v2.0.0
[1.2.0]: https://github.com/janhavelka/LSM6DS3TR/compare/v1.1.0...v1.2.0
[1.1.0]: https://github.com/janhavelka/LSM6DS3TR/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/janhavelka/LSM6DS3TR/releases/tag/v1.0.0
