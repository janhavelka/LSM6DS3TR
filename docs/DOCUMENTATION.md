# Documentation Map

This directory contains maintained guidance, authoritative vendor sources,
curated chip notes, and locally generated API pages. They do not all have the
same authority.

## Maintained Contracts And Guidance

- [Project README](../README.md): supported behavior, ownership contract,
  installation, examples, and validation.
- [Public API headers](../include/LSM6DS3TR): Doxygen contracts for supported
  types and operations.
- [ESP-IDF port guide](IDF_PORT.md): native component and application-owned
  transport boundary.
- [HIL validation guide](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/HIL_VALIDATION.md): repeatable targeted and
  owner-soak procedures plus retained validation evidence.
- <a href="chip-reference/00_reference_index.md">Maintained chip reference</a>:
  source-audited,
  AI-facing translation of LSM6DS3TR-C registers, modes, conversions, timing,
  procedures, vendor ambiguities, and library support boundaries.
Changes to supported behavior must update the applicable public Doxygen,
README, guide, and <a href="../CHANGELOG.md">changelog</a> in the same change.

## Generated Reference

- `docs/doxygen/`: ignored local output produced by
  `python tools/build_docs.py`. Do not edit or commit it.

## Repository-Only Audit Material

- [Finding-by-finding triage](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/AUDIT_TRIAGE.md)
  separates open work, corrected claims and historical fixes. It includes a
  reproduction of the reference-filter wait reporting issue.
- [December functional audit](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/functional-audit-2026-12-25.md)
  records the scope and limits of the December 25 native review.
- [Optional feature implementation prompts](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/prompts/README.md):
  ordered instructions for audit R2 FIFO, fourth-dataset, interrupt and filter
  work, with source evidence, regression criteria and CI closeout. All four
  software scopes are implemented. Physical qualification remains open.
- [Retained branch review](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/RETAINED_BRANCH_AUDIT.md):
  historical audit/port dispositions, current capability limits, remaining
  physical qualification, and the retain/retire workflow.
- [Code audit resolution report](https://github.com/janhavelka/LSM6DS3TR/blob/main/docs/CODE_AUDIT.md):
  finding-by-finding verification, implementation decisions, deviations from
  the original proposals, and closure evidence. It is retained in the source
  repository but excluded from published library packages.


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
