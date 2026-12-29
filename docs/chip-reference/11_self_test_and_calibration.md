# Self-Test And Calibration

> Both procedures are bounded, owner-scheduled operations. Self-test follows
> the vendor procedure and reports profile restoration separately. Calibration
> estimates bias using the verified profile and makes no configuration writes.

## Accelerometer Self-Test — AN5130 Figure 37

Keep the device stationary for the complete operation. The driver tests the
accelerometer first, then the gyroscope, and restores the verified profile
once after both tests.

1. Write `CTRL1_XL=0x38` (52 Hz, +/-4 g), `CTRL2_G=0x00`,
   `CTRL3_C=0x44` (BDU and IF_INC), and `CTRL4_C..CTRL10_C=0x00`.
2. Wait 100 ms.
3. Wait for `STATUS_REG.XLDA`, read and discard the first XYZ sample.
4. Average five XYZ samples with self-test disabled.
5. Write `CTRL5_C=0x01` for positive accelerometer self-test.
6. Wait 100 ms.
7. Wait for XLDA, read and discard the first stimulated sample.
8. Average five stimulated XYZ samples.
9. Convert using the +/-4 g sensitivity, compute the absolute stimulated minus
   baseline delta per axis, and require 90..1700 mg inclusive.
10. Write `CTRL1_XL=0x00` to power down the accelerometer, then
    `CTRL5_C=0x00` to disable self-test before starting the gyroscope phase.

Source: AN5130 Rev 1, Figure 37, pp. 99-100; datasheet mechanical
characteristics, pp. 21-22.

## Gyroscope Self-Test — AN5130 Figure 36

1. Write `CTRL2_G=0x5C` (208 Hz, +/-2000 dps). The accelerometer phase has
   already established `CTRL1_XL=0x00`, `CTRL3_C=0x44` and `CTRL4_C..CTRL10_C=0x00`.
2. Wait 150 ms.
3. Wait for `STATUS_REG.GDA`, read and discard the first XYZ sample.
4. Average five XYZ samples with self-test disabled.
5. Write `CTRL5_C=0x04` for positive gyroscope self-test.
6. Wait 50 ms.
7. Wait for GDA, read and discard the first stimulated sample.
8. Average five stimulated XYZ samples.
9. Convert using 70 mdps/LSB, compute the absolute delta per axis, and require
   150..700 dps inclusive.
10. Write `CTRL2_G=0x00` to power down the gyroscope, then
    `CTRL5_C=0x00` to disable self-test, in that order. Only then restore the
    complete pre-test managed profile.

Source: AN5130 Rev 1, Figure 36, pp. 97-98; datasheet mechanical
characteristics, pp. 21-22.

The public request permits 5..100 averaged samples per phase. Five is ST's
specified procedure; a larger caller-selected count is a bounded library policy
that only increases averaging after the same required first-sample discard.
Each needed sample allows at most three status checks before failing visibly.
The first readiness check for each discard follows the phase's settling
interval. Each missed check and each nonfinal burst starts a wait for the
next output period, rounded up to 20 ms at the 52 Hz accelerometer
setting and 5 ms at the 208 Hz gyroscope setting. The driver
arms each gate from a fresh caller-clock sample after the preceding callback
and adds one millisecond so callback duration and integer-clock truncation
cannot shorten the interval. Reading the high output byte clears the
corresponding latched ready flag, so a previously observed flag cannot justify
the next sample.

The four vendor settle intervals above are minima. The owner-scheduled driver
arms each one from a fresh caller-clock sample after the controlling register
write and adds one millisecond tick so truncating a monotonic clock to whole
milliseconds cannot shorten the required 100, 100, 150, or 50 ms interval.

As a deliberate library extension, the managed X/Y/Z user offsets are cleared
during the test so their asymmetric add/add/subtract behavior cannot alter the
vendor thresholds. The exact prior offset registers and all other managed state
are restored and read back afterward.

The operation records primary test status separately from restoration status.
If a readiness or transport failure occurs while stimulus may be active, the
driver makes one bounded pass through the same sensor-power-down then
self-test-disable order before restoring the profile. A cleanup-write failure
does not loop. Any partial test write invalidates prior configuration provenance
until full profile reapply and readback succeeds. Cancellation remains
bus-silent and therefore reports unknown provenance instead of performing this
I2C cleanup.

Before masking routes or writing temporary settings, self-test observes the
main bank, WHO_AM_I and hardware FIFO Bypass in three separate callbacks.
An unexpected bank, identity or active FIFO invalidates cached provenance and
fails without writing or consuming data. A transport failure, cancellation or
deadline during this preflight preserves the untouched verified profile; no
restoration write is needed.

The public hard callback ceiling is `16 * (samples + 1) + 130`: each of four
phases reserves three readiness checks plus one burst for its discard and
averaged samples, normal fixed test work uses 20 callbacks, one additional
callback is reserved for a failed terminal write followed by cleanup, three
callbacks cover the read-only preflight, and exact
profile restoration reserves 98, including fixed bank-A policy, bounded counter
resolution/enable stages, up to four reference-discard callbacks, possible
held-output release after an ambiguous output read and final route activation. Eight initial route-mask
callbacks precede temporary settings; the same mask proof is reused for restore.
The restored profile is the actual pre-test verified profile, including its
routes, rather than an unapplied staged draft. Maintenance can lose pending
event evidence and reports that limitation explicitly.

## Calibration Is Software Bias Estimation, Not A Chip Procedure

Neither the datasheet nor AN5130 defines this library's bias-calibration
operation. `startCalibration()` is application-level estimation with explicit
fixture assumptions:

- Gyroscope bias uses stationary averaging in dps.
- Accelerometer bias uses a caller-supplied expected gravity vector and rejects
  an invalid or unstable fixture.
- Sample count is bounded, every sample has bounded ready checks, and cadence
  is gated by the configured ODR period from fresh post-callback time, with a
  one-millisecond integer-clock quantization tick.
- Results are reported; they are not silently written into hardware offsets or
  applied to future samples.

ST design tip DT0105 describes generic one- and three-point accelerometer
calibration math, but it is not an LSM6DS3TR-C register procedure and does not
override the production API contract.

## DRDY And Event Effects During Measurement

Calibration preserves the selected routes. Both calibration and ordinary
samples can acknowledge latched DRDY signals by reading output bytes.
An attempted high-byte read sets `hardwareStateMayHaveChanged` and adds
`EVENT_DATA_READY` to `events.mayHaveAcknowledgedMask`. Success adds the bit
to `events.acknowledgedMask`. These masks describe the read's effect without
establishing whether an interrupt was pending.
Self-test masks and verifies routes before changing sensor/test settings and
restores them through the shared configure owner. It does not read source
registers to manufacture a clean event history. Cancellation remains bus-silent.

## Filter and bias context

Calibration is admitted only for a DC-preserving selected channel. Accelerometer
slope, high-pass and reference output and gyroscope HPF reject bias calibration
before any I2C. An unaffected accelerometer can still be calibrated beside gyro
HPF. Results carry immutable filter/ODR/mode and configuration generation; no
bias is auto-applied or automatically reused across a filter change.

Self-test may start from verified `FILTER_UNQUALIFIED` gyro HPF settings: the
vendor temporary unfiltered recipe is still used and the actual pre-test verified
profile is restored, including HPF and its unqualified status. Reference-mode
restoration consumes its first output again; a stored physical reference vector
is not preserved through self-test/reset. Primary and restoration outcomes remain
separate. Filter transient and physical bias performance evidence is **NOT RUN**.
