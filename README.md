# DUBIK

### Certified directional inverse kinematics via adaptive uncertainty partitioning and incremental constraint generation

![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-0076A8)
![Domain](https://img.shields.io/badge/Domain-Robot%20kinematics-167078)
![Benchmark](https://img.shields.io/badge/Benchmark-240%2C000%20comparisons-334155)
![Scope](https://img.shields.io/badge/Scope-Kinematic%20simulation-64748B)

Research artifact for **Directional Uncertainty-Bounded Inverse Kinematics (DUBIK)**, an algorithm for computing joint-velocity commands with certified componentwise translational progress under bounded joint-angle uncertainty.

**Author:** Vitor Amadeu Souza · University Center of Volta Redonda (UniFOA), Brazil · [ORCID](https://orcid.org/0009-0002-1857-6799)

[Method](#method) · [Benchmark](#benchmark) · [Results](#results) · [Reproduction](#reproduction) · [Limitations](#scope-and-limitations) · [Citation](#citation)

> Manuscript status: prepared for submission to *Mechanism and Machine Theory*. This repository is a research artifact, not evidence of journal acceptance or peer review.

## Method

Given a nominal joint configuration $q$, an uncertain configuration $q+e$, with $|e_j|\leq\delta_j$, and a desired translational velocity expressed in a fixed task basis, DUBIK seeks a **single** joint-velocity command $u$ that satisfies directional velocity constraints throughout the continuous uncertainty box. It maximizes certified progress while penalizing joint-rate magnitude.

Let $D$ be the fixed orthogonal task-coordinate matrix, $w=Dv_d$ the nonzero desired velocity components, and $S=\operatorname{diag}(\operatorname{sign}(w))$. For each signed task component, the robust requirement is

$$
0\leq g_i\leq [S D J_v(q+e)u]_i\leq |w_i|+\tau,
\qquad g_i\leq |w_i|,
$$

where $J_v$ is the translational Jacobian, $g$ represents guaranteed componentwise progress and $\tau$ is the overshoot tolerance. The constraint is required for every admissible perturbation, with $|u_j|\leq\bar u$. The maximized objective is $\mathbf{1}^Tg-\lambda\lVert u\rVert_1$. The certificate is coordinate-dependent and does not ensure strictly positive progress.

![DUBIK algorithm workflow](figures/workflow.svg)

The implementation combines:

1. Analytic Jacobian derivatives from a product-of-rotations representation, including a bounded second-order term and cubic Taylor remainder.
2. A sufficient robust linear program using componentwise uncertainty bounds.
3. Selective bisection of the uncertainty box, sharing the same command across all leaves.
4. Incremental generation of support-function constraints, with verification against the full surrogate and fallback to the full epigraph formulation when required.
5. Retention of the best certified incumbent to avoid unnecessary loss of guaranteed progress.

The global, full-partition and selective-partition formulations are internal ablations of the proposed approach, not previously published versions of DUBIK.

## Benchmark

The completed numerical benchmark uses five serial manipulators and evaluates generalization across robot models, singularity regimes, task directions and uncertainty radii.

![Actual kinematic projections of the five benchmark manipulators](figures/manipulators.svg)

The projected chains correspond to manifest indices 1 and 50 (low and intermediate minimum singular values) for each robot. The geometry is derived from the original MATLAB vector output; each panel is independently scaled.

| Manipulator | Active revolute joints |
| --- | ---: |
| Universal Robots UR5e | 6 |
| Franka Emika Panda | 7 |
| Kinova Gen3 | 7 |
| KUKA LBR iiwa 14 | 7 |
| ABB IRB 120 | 6 |

| Experimental dimension | Count |
| --- | ---: |
| Robot configurations | 500 (100 per robot) |
| Instantaneous scenarios | 15,000 |
| Instantaneous methods | 16 |
| Method–scenario comparisons | 240,000 |
| Timing records | 268,800 |
| Uncertain scenarios per method | 12,000 |
| Reference perturbations across scenarios | 1,275,288 |
| Adversarial scenarios / evaluations | 200 / 100,080 |
| Kinematic trajectory runs | 1,500 (10 methods) |
| Trajectory control steps | 90,000 |

The full benchmark uses seed `731029`, six task directions per configuration, joint-angle uncertainty radii of 0, 0.010, 0.025, 0.050 and 0.075 rad, a joint-rate cap of 0.8 rad/s, directional overshoot tolerance of 0.003 m/s and numerical violation threshold of $10^{-7}$ m/s. Trajectories use 60 steps at 0.1 s with ideal velocity actuation and exact Cartesian position feedback under fixed encoder bias.

The external comparison set includes pseudoinverse, DLS, adaptive DLS, SDLS and J-PARSE; the latter two are translational adaptations, not exact reproductions of all features in their original implementations. Additional LP, affine, vertex and certified formulations isolate the effects of the robust model and algorithmic components.

## Results

### Certified progress and computational cost

![Certified progress and median solve time](figures/certified_comparison.svg)

Across the 12,000 nonzero-uncertainty scenarios per method:

| Certified method | Mean certified progress | Median time | Observed violating scenarios |
| --- | ---: | ---: | ---: |
| Box certificate | 55.10% | 3.64 ms | 0 |
| Uniform certificate | 64.42% | 3.97 ms | 0 |
| Global certificate | 74.67% | 3.94 ms | 0 |
| Full partition | 78.29% | 47.74 ms | 0 |
| Selective partition | 78.24% | 27.52 ms | 0 |
| DUBIK | **78.24%** | **25.09 ms** | **0** |

DUBIK improves mean certified progress by 3.57 percentage points relative to the global certificate and reduces median runtime by 47.45% relative to full partitioning. The difference in mean certified progress relative to full partitioning is 0.054 percentage points. Incremental generation preserves selective-partition progress within numerical tolerance; its median runtime is 8.84% lower. Classical nominal methods are substantially faster, but do not enforce the same robust directional constraints.

The complete six-method aggregate behind the first chart is provided in [certified-summary.csv](docs/certified-summary.csv).

### Sensitivity to joint uncertainty

![Certified progress and runtime versus uncertainty radius](figures/uncertainty.svg)

As the uncertainty radius increases, guaranteed progress decreases and the adaptive optimization generally becomes more expensive. DUBIK passed the numerical certificate checks in all 15,000 instantaneous scenarios; no directional violations above the stated threshold were observed for its 12,000 uncertain scenarios or the 200 adversarial cases.

### Sampled directional violation magnitude

For each uncertain scenario, the magnitude is the maximum nonnegative directional violation over the common sampled perturbations, expressed in mm/s. The conditional mean is computed only over scenarios with violations above the numerical threshold of 10^-7 m/s. A dash indicates no such scenarios.

| Method | Violating scenarios / 12,000 | Conditional mean (mm/s) | Maximum (mm/s) |
| --- | ---: | ---: | ---: |
| Pseudoinverse | 8,386 | 7.610 | 110.443 |
| DLS | 8,340 | 7.242 | 109.282 |
| Adaptive DLS | 8,498 | 6.691 | 43.880 |
| SDLS | 8,522 | 7.332 | 52.861 |
| J-PARSE | 8,622 | 7.126 | 67.639 |
| Nominal LP | 10,512 | 8.926 | 170.554 |
| Vertex LP | 5 | 0.038 | 0.079 |
| DUBIK | 0 | — | 0.000 |

Vertex LP has few and small observed violations; the sampled evaluation does not establish continuous feasibility. DUBIK's theoretical certificate is conditional on the model and exact arithmetic. See [complete magnitude aggregates](analysis/violation_magnitude.csv), including the unconditional mean and affine/certified ablations.

### Tracking accuracy versus directional compliance

![Tracking error and violating steps in trajectory experiments](figures/trajectory_tradeoff.svg)

| Method | Mean trajectory RMSE | Violating steps / 9,000 |
| --- | ---: | ---: |
| DLS | 6.82 mm | 840 |
| SDLS | 6.82 mm | 886 |
| J-PARSE | 6.84 mm | 1,060 |
| Global certificate | 12.68 mm | 0 |
| Full partition | 11.58 mm | 0 |
| Selective partition | 11.57 mm | 0 |
| Vertex LP | 21.89 mm | 0 |
| DUBIK | **11.57 mm** | **0** |

These results demonstrate a trade-off, not universal superiority: DUBIK sacrifices some nominal tracking accuracy to enforce the directional constraints under the specified uncertainty model. Vertex LP maximizes pure directional progress without explicit joint-rate regularization, so its higher trajectory RMSE cannot be attributed exclusively to the vertex-based uncertainty approximation.

### Statistical evaluation

Paired comparisons use the 500 robot configurations as the units of analysis, with robot-stratified bootstrap intervals (10,000 resamples), Wilcoxon signed-rank tests and Holm adjustment.

| DUBIK minus reference | Mean difference | 95% bootstrap interval |
| --- | ---: | ---: |
| Progress vs. global | +3.57 pp | [+3.44, +3.70] pp |
| Progress vs. full partition | −0.054 pp | [−0.059, −0.050] pp |
| Time vs. full partition | −15.06 ms | [−15.59, −14.56] ms |
| Time vs. selective partition | −6.95 ms | [−7.21, −6.70] ms |

All four Holm-adjusted p-values are below $10^{-60}$ within this benchmark. These intervals quantify the tested configurations; they do not establish population-level generalization to all possible manipulators.

## Reproduction

### Environment

- MATLAB R2026b Update 2 (original numerical run: GLNXA64).
- Robotics System Toolbox, including the robot models supported by `loadrobot`.
- Optimization Toolbox (`linprog`).
- For offline aggregation and plotting: Python 3 with NumPy, pandas, SciPy and Matplotlib.

### Run the experiment

Clone the repository and locate the original entry point, `run_dubik_benchmark.m`. Preserve its filename. In MATLAB, change the current folder to the directory containing that file and run:

```matlab
[archive, complete] = run_dubik_benchmark();
```

The automatic driver executes the smoke test first and starts the full benchmark only after the compatibility gate passes. It writes checkpoints, settings and the source snapshot to `DUBIK_auto_workspace_csvfix/` next to the entry point. Keep this workspace intact to resume an interrupted run. A successful full run creates `DUBIK_full_auto.zip` and prints `AUTOMATIC BENCHMARK COMPLETE`.

For an isolated smoke test or a single robot:

```matlab
run_dubik_benchmark('smoke', 0, 'both', 0);
run_dubik_benchmark('full', 1, 'instant', 0);
```

Robot IDs follow the order in the benchmark table. A single-robot run is not the complete research artifact. Runtime depends on platform, MATLAB release and available resources.

### Partitioned results and integrity

The complete benchmark is distributed as 14 RAR volumes, from [part001](DUBIK_full_auto.part001.rar) to [part014](DUBIK_full_auto.part014.rar), in the repository root. Download all volumes, place them in one directory and extract starting with part001 using WinRAR or 7-Zip. Do not concatenate the volumes.

See [archive restoration and validation](docs/archive-integrity.md) for the complete volume manifest, original SHA-256, extraction instructions and expected record counts.

### Offline analysis

Install dependencies and run the published [analysis script](analysis/analyze.py) on the restored benchmark ZIP:

```bash
python -m pip install -r requirements.txt
python analysis/analyze.py /path/to/DUBIK_full_auto.zip
```

The script consumes the complete ZIP with CSV files at its root, regenerates aggregate statistics and vector figures, and checks record counts, duplicate keys, solver flags and certificates. No MATLAB rerun is required for this step.

Published aggregate files: [instantaneous comparisons](analysis/instant_summary.csv), [trajectory results](analysis/trajectory_summary.csv) and [paired statistical tests](analysis/paired.csv).

The SHA-256 of the original benchmark source is `901863872a675b4f358c0364ae439fdd9a4730912e59b36834301c98145477d6`. The source snapshot in the original ZIP is identical to the published MATLAB benchmark file.

### Artifact organization

```text
README.md
CITATION.cff
run_dubik_benchmark.m
gerar_manipuladores.m
DUBIK_full_auto.part001.rar
...
DUBIK_full_auto.part014.rar
requirements.txt
analysis/
  analyze.py
  instant_summary.csv
  trajectory_summary.csv
  violation_magnitude.csv
  paired.csv
  input_archive.sha256
  source.sha256
figures/
docs/
```

The documentation graphs use aggregates from the completed benchmark, not illustrative or synthetic outcomes.

## Scope and limitations

- The guarantee is for instantaneous **translational** differential inverse kinematics under bounded joint-angle uncertainty and known rigid geometry in exact arithmetic.
- It does not establish orientation control, collision avoidance, actuator dynamics, hardware safety or global trajectory convergence.
- Floating-point checks and adversarial sampling support the numerical evaluation but are not a formal floating-point proof.
- The trajectory experiments use a kinematic model, not physical robot experiments.
- The sampled relaxation provides a numerical upper bound on achievable progress; it is not an exact solution of the continuous robust problem.
- Timings are environment-specific and should not be interpreted as a certified real-time deadline.

## Selected references

The following links cover the methodological foundations and related work; they are not claims of performance equivalence.

1. WAMPLER, C. W. Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods. *IEEE Transactions on Systems, Man, and Cybernetics*, 1986. [DOI](https://doi.org/10.1109/TSMC.1986.289285).
2. NAKAMURA, Y.; HANAFUSA, H. Inverse kinematic solutions with singularity robustness for robot manipulator control. *Journal of Dynamic Systems, Measurement, and Control*, 1986. [DOI](https://doi.org/10.1115/1.3143764).
3. BUSS, S. R.; KIM, J.-S. Selectively damped least squares for inverse kinematics. *Journal of Graphics Tools*, 2005. [DOI](https://doi.org/10.1080/2151237X.2005.10129202).
4. HAVILAND, J.; CORKE, P. Manipulator differential kinematics: Part I — Kinematics, velocity, and applications. *IEEE Robotics & Automation Magazine*. [DOI](https://doi.org/10.1109/MRA.2023.3270228).
5. HAVILAND, J.; CORKE, P. Manipulator differential kinematics: Part II — Acceleration and advanced applications. *IEEE Robotics & Automation Magazine*. [DOI](https://doi.org/10.1109/MRA.2023.3270221).
6. SINHA, A.; CHAKRABORTY, N. Computing robust inverse kinematics under uncertainty. 2019. [arXiv:1910.10852](https://arxiv.org/abs/1910.10852).
7. PICKARD, J.; PADOIS, V.; HLADÍK, M.; DANEY, D. Efficient set-based approaches for the reliable computation of robot capabilities. 2021. [arXiv:2104.00279](https://arxiv.org/abs/2104.00279).
8. ZHANG, D.; LIANG, C.; GAO, X.; WU, K.; PAN, Z. Provably feasible semi-infinite program under collision constraints via subdivision. *IEEE Transactions on Robotics*, 2024. [DOI](https://doi.org/10.1109/TRO.2024.3391649).
9. GUPTASARMA, S.; STRONG, M.; ZHEN, H.; KENNEDY III, M. J-PARSE: Jacobian-based projection algorithm for resolving singularities effectively in inverse kinematic control of serial manipulators. [arXiv:2505.00306](https://arxiv.org/abs/2505.00306).

## Citation

Please cite the research artifact using its repository URL and the exact commit or release used in your work. Until a journal DOI is assigned, use the following provisional citation:

```bibtex
@misc{souza2026dubik,
  author = {Souza, Vitor Amadeu},
  title  = {DUBIK: Certified Directional Inverse Kinematics via Adaptive
            Uncertainty Partitioning and Incremental Constraint Generation},
  year   = {2026},
  url    = {https://github.com/vitor-souza-ime/dubik},
  note   = {Research software and numerical benchmark}
}
```

See [CITATION.cff](CITATION.cff) for machine-readable citation metadata. Report reproducibility questions through the repository issue tracker. No funding or competing interests were declared by the author. A software license, if present, governs reuse; public visibility alone does not grant a reuse license.
