# Restoring and validating the benchmark archive

The original complete MATLAB result file is named `DUBIK_full_auto.zip`.

SHA-256 of the original, unmodified ZIP:

```text
2dac68da809b85d14303a5ea242244fd3d765f349e821c0143d5f7acb15fd4ef
```

## Identify the distribution format

Download all parts from the same repository revision. Keep their original names and check that none are missing.

- **Raw byte chunks** (for example, a binary-split ZIP): concatenate in the original numerical order, without extracting each part separately. Example for Bash, only if the filenames match this pattern: `cat DUBIK_full_auto.zip.001 DUBIK_full_auto.zip.002 > DUBIK_full_auto.zip`. Include every part, not just the two shown. On Windows, 7-Zip can handle common split archive formats. Verify the result against the SHA-256 above if the original ZIP bytes have been restored.
- **Multi-volume compressed archive**: use the original compression tool, open the first volume and extract all files with all volumes in the same folder. Do not assume a byte-concatenation is valid for this format.
- **Independent ZIP archives**: extract every archive into a common staging directory, preserving filenames and paths; compare any duplicate filenames before overwriting. Rebuild one ZIP with the original benchmark files at its root (no extra wrapper directory). Its SHA-256 may differ from the original because compression metadata changed.

The uploaded part names have to be checked in the actual repository. The examples do not assert the archive format.

## Integrity checks

The original ZIP contained 1,860 members. CSV groups:

| Prefix | Number of CSV files | Total rows |
| --- | ---: | ---: |
| instant_r | 500 | 240,000 |
| cases_r | 500 | 15,000 |
| timing_r | 500 | 268,800 |
| adversarial_r | 50 | 200 |
| trajectory_summary_r | 150 | 1,500 |
| trajectory_steps_r | 150 | 90,000 |
| manifest_r | 5 | 500 |

Also retain `settings.json`, `run_dubik_benchmark.m`, `matlab_products.csv` and the remaining metadata files. Do not mix smoke tests or pilot data into the full benchmark.

Check the complete file using Python:

```bash
python -m zipfile -t DUBIK_full_auto.zip
python -c "import hashlib; print(hashlib.sha256(open('DUBIK_full_auto.zip','rb').read()).hexdigest())"
```

The original offline analysis checks ZIP integrity, expected CSV row counts, uniqueness of scenario/method keys, solver exit flags and certificate results. Run it after reconstruction.

A matching checksum authenticates byte-level identity to the supplied original archive. A repacked archive cannot be authenticated by this checksum alone; compare its extracted contents against the original and validate the expected groups and records.
