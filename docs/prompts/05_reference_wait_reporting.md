# 05 - Correct zero-budget reference wait reporting

**Implemented on 2026-12-29.** See the [execution record](README.md#maintenance-after-the-december-audit).
The original maintenance instructions follow. The [December triage](../AUDIT_TRIAGE.md#reference-wait-reporting)
at [3bd1d39](https://github.com/janhavelka/LSM6DS3TR/commit/3bd1d39bb90f7266ab4b5c6e9737718b15c45561)
records the reproduction. Use the actual synchronized branch tip for execution.

Implement the fix, regression tests and two wording corrections below. Review,
verify, commit, push and confirm synchronization in the same task. Keep the
existing hardware sequence and transaction counts. The only intended runtime
difference is the value of `PollResult::waiting` during an armed reference
readiness interval when the owner grants zero transactions.

## Start and delegate

1. Read [AGENTS.md](../../AGENTS.md), the [CI workflow](../../.github/workflows/ci.yml),
   [platformio.ini](../../platformio.ini), this prompt and the [prompt index](README.md).
   Follow the repository's current rules. The feature rollout instructions
   for 01–04 are historical context. Use the verification steps below for 05.
2. Fetch and inspect the branch, upstream, recent commits, staged, unstaged
   and untracked changes. Fast-forward only when safe. Record the baseline SHA
   and preserve concurrent work. Stay on the existing branch and worktree.
   Only the lead may mutate Git or run shared builds.
3. **Spawn two independent subagents before editing.** Give each this prompt,
   the baseline SHA and the repository rules. Use read-only assignments so the
   lead can reproduce the baseline without races.
   - **State machine reviewer** — trace the configuration, reset, boot,
     recovery, self-test restoration and reconcile paths. Identify exactly
     when each can arm, observe or expire the reference wait, and any path
     where a proposed change could spend a callback at budget zero.
   - **Regression reviewer** — independently design a failing public-API
     test using the current fake, propose expiry and cancellation controls,
     and verify the two wording corrections against their owning sources.
   - Ask each reviewer to challenge their own conclusions and return specific
     symbols, evidence and counterexamples. Review their reports yourself.
     If delegation is unavailable, perform and record both reviews yourself.
4. Read the [chip reference index](../chip-reference/00_reference_index.md),
   [filter timing](../chip-reference/09_filters_and_settling.md) and
   [ambiguity ledger](../chip-reference/12_source_ambiguities.md). Check
   [the public poll contract](../../include/LSM6DS3TR/LSM6DS3TR.h) and
   [the implementation](../../src/LSM6DS3TR.cpp). Explain the failing
   observation and intended behavior before editing. If the branch already
   contains a fix, prove it and close only the remaining gaps.

## Reproduce first

Extend [test_filter_operations.cpp](../../test/test_filter_operations.cpp).
Reuse `referenceProfile`, `filterTiming`, `filterFindRead`, `filterTake` and
[FakeBus](../../test/support/FakeBus.h) where useful. Register every new test
with `RUN_TEST` in `runFilterOperationTests()`, already called by
[test_basic.cpp](../../test/test_basic.cpp). Use bounded loops and the
public API. No private state access or production test hooks.

Use one small shared scenario for four operations. Give each a fresh driver
and fake. Start with the default 104 Hz accelerometer. Set
`accelFilter.highPassSlopeEnabled = true`, `accelFilter.hpcf = AccelHpcf::DIV_100`
and `accelFilter.referenceEnabled = true`. Keep FIFO in Bypass. The existing
`referenceProfile()` also enables a supported orientation route.

- For `startConfigure`, bind and start with this profile.
- For `startReset`, `startBoot` and `startRecover`, first configure that
  profile successfully, take the result, then clear the fake trace. Arm the
  miss only for the operation under test.
- Use `bus.notReadyStatusReads = 1` and a generous absolute deadline, for
  example 30 s. Poll with budget 1, advancing fake time by 1 ms per call,
  until the override is consumed. Bound this search to 1,000 calls and assert
  the observed read was `STATUS_REG` (`0x1E`). The missing XLDA bit ends that
  poll. The retry interval starts on the **next** poll using fresh owner time.
- Call `poll(t, 0)` to arm it. At 104 Hz one period rounds up to 10 ms.
  Add one clock tick for **11 ms** total. Use that independent literal in
  the test. Keep `bus.nowMs` equal to the time passed to `poll`.

| Owner time | Budget | Expected result after the fix | Callback delta |
| --- | --- | --- | --- |
| `t`, arming | 0 | Active, waiting | 0 |
| `t + 1` and `t + 10` | 0, then 1 at each identical time | Both active and waiting | 0 on each call |
| `t + 11` | 0 | Active, no longer waiting for time, status read still pending | 0 |
| `t + 11`, same timestamp | 1 | Exactly one status read, now ready | 1 |
| Next positive-budget poll | 1 | One six-byte accelerometer discard from `0x28` | 1 |

Check `transactionsUsed` against the actual change in `bus.transferCalls`
on every call. Check cumulative `transactions`, `transactionLimit`, active
token and kind. Waiting polls must leave counts unchanged. Inspect the trace
so a hidden callback cannot pass by reporting zero. The earlier 14-byte
held-output release at `0x20` is required on a fresh binding and conditional
on replay. Count only the six-byte `0x28` read as the reference discard.

Run `.\scripts\pio.cmd test -e native` against the unchanged core. Record the
failing assertion. The known failure is `waiting == false` at budget 0
inside the interval while budget 1 reports true with no callback. Establish
that this is the failure before changing production code. The baseline
suite had 249 tests. Confirm execution of the new tests by name.

## Make the smallest correction

In `LSM6DS3TR::poll`, inspect the zero-budget branch after the safe compute
dispatch. `_waiting` is cleared at entry. `_stepConfigure` has already armed
`_waitUntilMs` and selected `CONFIGURE_REFERENCE_READY`. A positive budget
observes the wait before reading status. The zero-budget fallback currently
covers the reset command guard and sample, calibration and self-test waits,
but misses the reference retry in the four operations above.

- Report the existing comparison `nowMs < _waitUntilMs` for that reference
  stage in configure and in the profile replay part of reset, boot and recovery
  (currently `_substep == 8U`). Keep the condition local to the relevant job
  and stage. Reuse existing state. Check for reused step numbers and stale
  timestamps in unrelated jobs.
- Keep `CONFIGURE_REFERENCE_ARM` compute-only. **Never add the ready stage
  unconditionally to `safeComputeStep` or `configurationCompute`.** At expiry,
  `_stepConfigure` can issue a real read. A zero-budget poll must leave that
  read pending. Preserve deadline precedence, the original wait origin and
  the initial unarmed readiness check.
- Keep the three-check bound, one complete XYZ discard, the separate fresh
  output period before publication, and FIFO/route activation order. Preserve
  self-test primary and restoration status, bus-silent cancellation, exact
  token consumption and all callback ceilings. No new fields, API or ABI
  changes, new clocks, retries, allocations, delays or platform dependencies.

## Prove the limits

1. Finish each successful operation with bounded polling. Require two
   reference status reads for one injected miss, one XYZ discard and a
   successful result retrievable once. Assert both
   `configuration.referenceDiscardMayHaveOccurred` and
   `configuration.referenceDiscardConfirmed`. Verify the generation increments
   once and any enabled routes activate only after the final fresh period.
   Check terminal counts against the trace.
2. In a configure case, inject two misses. Repeat the boundary checks after
   the second fresh arming time. Prove a ready third check succeeds.
   Retain the existing three-miss `DATA_NOT_READY` test and its checks for
   no published generation, FIFO activation or reference discard.
3. Use separate configure runs for cancellation and deadline expiry during
   an armed wait. Measure the arm offset from a successful run. Repeat the
   same polling schedule with a deadline set at admission to start time plus
   that offset plus 5 ms. Assert the wait is still armed just before the
   deadline, then call `poll(deadlineMs, 0)`. In the cancellation case call
   `cancelActiveJob(t + 5)` with the original generous deadline. Require zero
   additional callbacks, terminal `TIMED_OUT` / `DEADLINE_EXPIRED` or
   `CANCELLED` / `CANCELLED` respectively, `hardwareStateMayHaveChanged == true`,
   both discard flags false and one matching terminal retrieval. Never renew
   a deadline.
4. Use self-test restoration as a passing control. Configure the reference
   profile, take the result and clear the trace. Start a five-sample self-test.
   Inject the miss **after** the final managed readback of `0x75` in restore
   so the measurement phases cannot consume it. Check both budgets inside
   the wait. Keep existing failure/restoration, low-ODR, saturation, trusted
   reconcile, changing-budget, FIFO and route regressions passing.
   Reuse existing tests for unchanged invariants where they already assert them.

## Correct the two remaining descriptions

- In `maximumSelfTestTransactions()` replace the stale 97-callback comment.
  [The self-test reference](../chip-reference/11_self_test_and_calibration.md)
  accounts for 3 preflight + 8 route masking + 20 normal + 1 cleanup + 98
  restoration callbacks, including a possible held-output release. Leave
  `16 * (samples + 1) + 130` and every executable limit unchanged.
- In `AGENTS.md` correct only the `SA0=VDD` shorthand in the address requirement.
  State that SA0 low selects `0x6A` and SA0 high in the `VDD_IO` domain selects
  `0x6B`. Check [pin selection](../chip-reference/02_pinout_and_signals.md)
  and [logic levels](../chip-reference/03_electrical_and_timing.md). Preserve
  the public `SA0_VDD` name, both address values, identity and workflow rules.

Add a concise `[Unreleased]` / `Fixed` entry in [CHANGELOG.md](../../CHANGELOG.md).
Clarify `PollResult::waiting` and the README polling example only if needed
to explain budget versus readiness. After proving the fix, record the
resolution and tests in the triage and prompt index. Keep the dated failing
trace as historical evidence. Distinguish the old self-test finding 2.3.
Keep R1 physical qualification open and R2 gyro HPF explicitly unqualified.
No new physical claims, fixture access, feature rollout, version bump or tag.

## Verify and self-audit

Run the following from the root on Windows. Use only the selected PlatformIO
installation. If the wrapper cannot find it, stop and report per `AGENTS.md`.

```powershell
.\scripts\pio.cmd test -e native
python tools/check_core_timing_guard.py
python scripts/generate_version.py check
python tools/check_chip_docs_coverage.py
python tools/check_cli_contract.py
python tools/check_idf_example_contract.py
python tools/test_check_idf_example_contract.py
python tools/test_run_hil.py
git diff --check
```

The changelog is packaged. Run the [documentation and package checks](README.md#executable-verification-and-ci-closeout)
using a fresh temporary archive. Check each exit code and preserve existing archives.

```powershell
python tools/build_docs.py
$archive = Join-Path $env:TEMP ("LSM6DS3TR-" + [guid]::NewGuid().ToString("N") + ".tar.gz")
.\scripts\pio.cmd pkg pack --output $archive
python tools/check_package_contract.py $archive
```

Have the subagents independently review the integrated diff and test evidence.
Ask one to find a way to trigger an early callback or stale wait and the other
to find a false-positive test or inaccurate closure claim. **Audit your own
work as lead.** Trace the budget-zero branch before, exactly at and after
expiry. Explain why no callback can escape and why a repeated poll cannot
extend the interval. Compare the before/after traces, confirm test registration,
inspect every changed hunk and resolve substantive findings. Rerun affected
checks after corrections.

Follow `AGENTS.md` for staging only owned changes, checking `git diff --cached --check`,
committing, pushing and verifying the upstream SHA and zero ahead/behind.
Apply its impact-based CI policy. This is an isolated reporting fix as scoped.
If the work becomes a major behavior or integration change, use the existing
workflow and verify the exact final commit through terminal results. Do not
change triggers, weaken tests, force-push or claim an older run.

Report the reproduction, correction, regression results by path, reviewer
findings and their disposition, remaining qualification limits, checks passed,
failed or omitted, commit IDs and sync status. Record only known commit IDs.
