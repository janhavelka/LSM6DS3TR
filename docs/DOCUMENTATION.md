# Documentation Map

## Using the driver

- [README](../README.md) covers installation, the owner loop, examples and validation.
- [Public headers](../include/LSM6DS3TR) define the supported API and its limits.
- [Native ESP-IDF integration](IDF_PORT.md) covers the component and the application-owned bus.
- The [chip reference](chip-reference/00_reference_index.md) links the datasheet
  and AN5130 to register behavior, timing, conversions and source ambiguities.
  Check the [support matrix](chip-reference/13_library_support_matrix.md) before
  using a silicon feature in an application.
- The [changelog](https://github.com/janhavelka/LSM6DS3TR/blob/main/CHANGELOG.md)
  distinguishes released APIs from development changes.

## Verification and qualification

From a repository checkout, run `python tools/build_docs.py` to generate
`docs/doxygen/html/index.html`. The generated tree is ignored. Update source
comments and the applicable guides when changing supported behavior.

[Hardware validation](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/HIL_VALIDATION.md)
covers the targeted CLI campaign, owner soak, separate feature campaigns
and retained fixture evidence. Deployment qualification (R1) remains open
for the intended firmware and backend. The FIFO, counter, interrupt and
filter features (R2) have software support. Their physical qualification
remains open, and [gyro HPF settling](chip-reference/12_source_ambiguities.md#gyroscope-hpf-has-no-qualified-settling-bound)
has no vendor-backed qualification rule.

## Repository sources and history

- The [archived audit triage](https://github.com/janhavelka/LSM6DS3TR/blob/a8c430515898baaf264db1740f913e4babaf369a/docs/AUDIT_TRIAGE.md)
  preserves the original findings, reproductions and links to the dated reports.
- The official [datasheet](https://www.st.com/resource/en/datasheet/lsm6ds3tr-c.pdf)
  and [AN5130](https://www.st.com/resource/en/application_note/dm00472670-lsm6ds3trc-alwayson-3d-accelerometer-and-3d-gyroscope-stmicroelectronics.pdf)
  PDFs, their mechanically extracted text, and local hashes are retained in the
  repository for offline source audit. They are deliberately excluded from the
  library package.
- The PDFs under `docs/design_tips/` are retained as optional application-math
  background for calibration, tilt, dead reckoning, and noise analysis. They
  do not define this chip's register map or the production library contract.

Vendor sources define silicon facts but do not automatically define the library
API. When they conflict with a maintained contract, update the owning chip
reference topic, ambiguity ledger, code/tests if affected, and changelog in the
same change.
