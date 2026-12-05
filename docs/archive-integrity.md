# Restoring and validating the benchmark archive

The full result set is distributed in **14 consecutive RAR volumes** in the repository root: `DUBIK_full_auto.part001.rar` through `DUBIK_full_auto.part014.rar`.

## Restore the archive

1. Clone the repository, or download its source ZIP and extract it.
2. Keep all 14 RAR files together, retaining their original names.
3. Open **DUBIK_full_auto.part001.rar** using a current WinRAR or 7-Zip installation. Extract the contents; the extractor reads subsequent volumes automatically. Do not concatenate the RAR files.
4. If the extracted payload is the original `DUBIK_full_auto.zip`, check its SHA-256 below. If the payload is the benchmark directory itself, preserve all its files and rebuild a ZIP with the CSV files at its root before running the Python analysis. A rebuilt ZIP is not expected to have the same byte-level hash.
5. Run the analysis from the repository root:

```bash
python -m pip install -r requirements.txt
python analysis/analyze.py /path/to/DUBIK_full_auto.zip
```

On a system with the 7-Zip command-line executable, a test and extraction can be performed with:

```bash
7z t DUBIK_full_auto.part001.rar
7z x DUBIK_full_auto.part001.rar -orestored
```

The repository tree lists every volume. Successful extraction and verification of the reconstructed dataset are separate checks; the listing alone does not certify the contents.

## Volume manifest

Total listed size: 28,595,612 bytes. The Git blob IDs below identify the files at the checked repository revision; they are not SHA-256 checksums of the raw bytes.

| Volume | Bytes | Git blob ID |
| --- | ---: | --- |
| [DUBIK_full_auto.part001.rar](../DUBIK_full_auto.part001.rar) | 2097152 | `a18cc966fcfe59619415248f872f27bf14f0308e` |
| [DUBIK_full_auto.part002.rar](../DUBIK_full_auto.part002.rar) | 2097152 | `5f769844be450cea4d81cad434bfd13df2d9740a` |
| [DUBIK_full_auto.part003.rar](../DUBIK_full_auto.part003.rar) | 2097152 | `e2949f0830648f32a6c932b5709dd2cd0e866732` |
| [DUBIK_full_auto.part004.rar](../DUBIK_full_auto.part004.rar) | 2097152 | `7369b2308590026f97922fe36f3007274e36f1d6` |
| [DUBIK_full_auto.part005.rar](../DUBIK_full_auto.part005.rar) | 2097152 | `f73706e667e1c5355b326ed004f1254c40a5931c` |
| [DUBIK_full_auto.part006.rar](../DUBIK_full_auto.part006.rar) | 2097152 | `c90dd95fb6450c682b4f45bf6fdeaf3738476393` |
| [DUBIK_full_auto.part007.rar](../DUBIK_full_auto.part007.rar) | 2097152 | `ae820d53b55416ec947e15dbb2192a5f5db7353c` |
| [DUBIK_full_auto.part008.rar](../DUBIK_full_auto.part008.rar) | 2097152 | `f59f0f3c6f793fd94db3146d8d3889e102904438` |
| [DUBIK_full_auto.part009.rar](../DUBIK_full_auto.part009.rar) | 2097152 | `e71d8f530c3423e990df632ac08720c1456f71bf` |
| [DUBIK_full_auto.part010.rar](../DUBIK_full_auto.part010.rar) | 2097152 | `49b73fdee4a757ef67b87f9727101ad81e9a668f` |
| [DUBIK_full_auto.part011.rar](../DUBIK_full_auto.part011.rar) | 2097152 | `189c1c944dea7ce755d552fcea7bd0c99b9a03a5` |
| [DUBIK_full_auto.part012.rar](../DUBIK_full_auto.part012.rar) | 2097152 | `e0b5e96cf35f0464a7fbd189d348df728c0e1dcd` |
| [DUBIK_full_auto.part013.rar](../DUBIK_full_auto.part013.rar) | 2097152 | `88e6b0c71659a7442a4771ce310009323c34e4fa` |
| [DUBIK_full_auto.part014.rar](../DUBIK_full_auto.part014.rar) | 1332636 | `0da00ff1434e198e86749bafebb38cb90ef2ff0e` |

## Original archive and source checksums

Original unmodified ZIP SHA-256:

```text
2dac68da809b85d14303a5ea242244fd3d765f349e821c0143d5f7acb15fd4ef
```

Original MATLAB source SHA-256:

```text
901863872a675b4f358c0364ae439fdd9a4730912e59b36834301c98145477d6
```

Check the restored ZIP with:

```bash
python -m zipfile -t DUBIK_full_auto.zip
python -c "import hashlib; print(hashlib.sha256(open('DUBIK_full_auto.zip','rb').read()).hexdigest())"
```

## Expected records

The original ZIP contains 1,860 members.

| CSV group | Files | Records |
| --- | ---: | ---: |
| instant_r | 500 | 240,000 |
| cases_r | 500 | 15,000 |
| timing_r | 500 | 268,800 |
| adversarial_r | 50 | 200 |
| trajectory_summary_r | 150 | 1,500 |
| trajectory_steps_r | 150 | 90,000 |
| manifest_r | 5 | 500 |

Retain settings.json, run_dubik_benchmark.m, matlab_products.csv and other metadata. Do not mix smoke or pilot data with the full run. The analysis script checks record counts, duplicate keys, solver exit flags and certificate checks, and reproduces aggregate results and plots.

A matching original archive SHA-256 establishes byte-level identity to the benchmark ZIP; a repacked archive requires validation of its extracted contents.
