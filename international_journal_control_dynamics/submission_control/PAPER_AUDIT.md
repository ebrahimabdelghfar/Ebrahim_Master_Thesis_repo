# Audit of the controller-integration manuscript

Companion to `main.tex`. It records what the manuscript rests on, what is missing, and what
to do before submitting. Every number below was re-derived from `graphs/` artefacts on
2026-09-25; the derivation script's outputs are summarised in section C.

## A. The implemented systems

**Controller manager (`adaptive_controller_manager/`).** It is a single ROS 2 node and the
only writer of `/drive`. It runs a six-state FSM at 50 Hz: `BOOTSTRAP_PP`, `RUNNING_PP`,
`SWITCHING_TO_MPC`, `RUNNING_MPC`, `SWITCHING_TO_PP` and `EMERGENCY_HALT`.
- Controllers: it supervises pure pursuit and the MPC. It never blends their steering and
  has no adaptive law of its own.
- Arming gates, all required before the handover to MPC: odometry freshness, v > 1.5 m/s,
  |e_y| < 1.0 m, |e_psi| < 0.34 rad, curvature within 3 m ahead ≤ 0.25 1/m, and a negative
  mean trend of e_y.
- Handover: the outgoing speed is frozen and blended linearly over 1 s, steering passes
  through at once, and every speed decrease is limited to 8.26 m/s².
- Tire sets from the identifier (`sysid/update_params`): the manager checks them against a
  per-coefficient box, stores them under a version counter and acks at once (ack 1).
- Forwarding (`mpc/update_params`): newer versions go to the MPC asynchronously. The MPC's
  ack (ack 2) is what starts the PP-to-MPC handover.
- Tests: none in `colcon test`. A manual simulator integration script exists, and it
  injects a tire set that today's box would reject.

**MPC (`mpc_path_tracking/`).**
- Model: dynamic single-track with a per-axle Magic Formula, RK4 with stiffness-sized
  substeps, and finite-difference LTV linearisation about the steady-state cornering
  equilibrium.
- Horizon: N = 20 with adaptive dt of 0.05–0.07 s.
- Solver: acados OCP-QP with partial-condensing HPIPM, one QP per 50 ms period.
- Compensation: a latency roll-forward, a speed command led by the drivetrain lag, and an
  online RLS estimate of that lag.
- Grip handling, added between 2026-08-31 and 2026-09-18:
  - grip ceiling from the identified D
  - binding-axle ceiling with braking load transfer
  - critical-speed cap replacing the old rejection rule
  - relative shape derating
  - fast-μ ratio with an anchor per coefficient set
  - σ-tightening
  - asymmetric rate limit on the ceiling
  - isotropic-μ cold start
  - friction ellipse in the speed-profile passes
- Tests: 57 gtests pass. `colcon test` reports 62 because it also counts the lint tests.

**Added in this session.**
- Three ablation switches in the MPC, all defaulting to today's behaviour:
  `limits.grip_budget`, `limits.axle_ceiling` and `limits.shape_utilization`.
- An `overrides_file` launch argument for `mpc_path_tracking.launch.py`, forwarded by
  `adaptive_stack.launch.py` as `mpc_overrides_file`.
- A `mpc_overrides:` scenario key in `benchmark_runner/run_benchmark.py`. The overrides are
  written to `raw/mpc_overrides.yaml`.
- Seven `abl-*` scenarios in `benchmark_runner/scenarios.yaml`.
- `benchmark_runner/grip_budget_log.py`, which reconstructs the grip budget from each run's
  `adaptive_stack.log`, with a test.
- In `compare_scenarios.py`: rows for MPC-phase steering-rate and speed-command-rate, a
  re-cut count, the `grip_budget_timeseries_by_scenario` figure and its CSV, and
  `grip_budget_recuts_by_scenario.csv`.

## B. Literature and state-of-the-art matrix

Table 1 of the manuscript is the condensed form. The fuller matrix:

| Class | Works (bib key) | Strength | Limitation | Relevance |
|---|---|---|---|---|
| Geometric tracking | coulter1992implementation, snider2009automatic, paden2016survey | model-free, cheap | ignores tire dynamics at speed | bootstrap/fallback |
| Kinematic vs dynamic MPC | kong2015kinematic | kinematic suffices at moderate a_y | fails near limit | justifies dynamic model |
| LTV/NMPC steering | falcone2007predictive | LTV real-time, near NMPC performance | fixed tire | base formulation |
| Envelope MPC | beal2013model, brown2017safe | yaw/sideslip envelope as constraints | needs known μ | alternative to reference-only budget |
| FF-FB limit steering | kapania2015design | accurate at limit | model-dependent | context |
| Racing MPC | liniger2015, amz2020, forzaeth2024, heilmeier2020 | full stacks, real-time | model fixed or learned offline | architecture context |
| MPC theory | mayne2000constrained | stability framework | needs terminal ingredients | no guarantee claimed |
| Tube / robust MPC | mayne2005robust, wischnewski2023tube | bounded-error guarantees | conservative | contrast |
| Adaptive MPC | lorenzen2019robust, adetola2011robust | online update with feasibility | parametric, costly | contrast |
| Learning MPC | hewing2020learning, kabzan2019lbmpc, hewing2020cautious, rosolia2020learning | learns error | data/compute | alternative route |
| Friction-adaptive NMPC | berntorp2020trajectory, vaskov2024friction, llampc2025 | friction inside prediction | NMPC cost | closest objective |
| Friction-aware planning | christ2021timeoptimal, lipp2014minimum | planning-level friction | offline | speed-profile passes |
| Tire / friction models | pacejka2012book, fiala1954, svendenius2004brush, khaleghian2017survey, acosta2017friction | physical basis, observability | peak needs excitation | model and fast-μ |
| On-track identification | ontrack2025 | tire model from driving | integration unspecified | identifier's base |
| Supervisory switching | morse1996supervisory, hespanha2003hysteresis, liberzon2003switching | switched stability | fixed family | manager design |
| Gain scheduling / bumpless | rugh2000research, hanus1987conditioning, astrom1995adaptive | continuity at switch | linear | handover law |
| Switching in path tracking | awad2022model, jung2025model | smooth switching | switching is between models, or between geometric trackers | nearest prior found for C1 |
| Reference governors | garone2017reference | constraints via reference | constraint model needed | closest analogue of budget |
| Control allocation | johansen2013control | effort distribution | n/a (single channels) | ellipse analogy |
| Real-time / tools | acados2022, hpipm2020, diehl2005realtime, macenski2022robot, carla2017, simfidelity2026 | tooling, RTI, middleware | sim fidelity | implementation |

## C. Research gap and defensible contributions

**Gap.** The literature offers three things that do not meet:
- controllers that assume a tire model;
- controllers that adapt the model inside the optimisation;
- identifiers that produce a model for a consumer they do not specify.

Three questions sit between them. Which controller drives before an admissible model
exists? How is admissibility decided and acknowledged across process boundaries? How does
an identified grip change reach the constraints of a fixed QP?

**Contribution-evidence table.**

| Claim | Implementation | Evidence | Strength |
|---|---|---|---|
| C1: handover conditioned on MPC acceptance of an identified set; six arming gates; speed-blend handover | `manager_node.cpp:220-262, 520-660, 742-813` | Table 6: one clean handover per run, 0 fall-backs; steering jump 8.3e-4 / 8.6e-3 rad | Observed once per arm. The novelty claim rests on a non-exhaustive search that found no direct match. |
| C2: grip budget mapping identified quantities to reference limits | `grip_limits.hpp`, `mpc_node.cpp:140-460`, `reference_trajectory_handler.cpp:24-148` | Fig. 7 and Table 8 (ours): ρ_ref ≤ 0.93 (0.98 in the repeat) while D̂ overstated μ by 22–31 %. Comparison arm: ρ_ref 0.96 at departure. Table 9 / Fig. 8: departures without the budget (ρ_ref 1.18) and without σ-tightening (ρ_ref 1.006); no departure without χ (ρ_ref 1.08), fast μ, shape or ellipse. | Mechanism shown; term necessity shown for one run per arm only. Shape factor never acted, so its ablation is uninformative. |
| C3: decaying-surface evaluation plus seven-arm ablation | `benchmark_runner/*`, `grip_budget_log.py`, 7 `abl-*` scenarios | Tables 6–9, Figs 4–8 | Single run per arm; the full budget ran twice. |

**Established, adopted or engineering, and therefore not claimed.**
- Single-track model, Magic Formula, load transfer and friction ellipse.
- LTV-MPC with one QP per sample.
- acados/HPIPM.
- Pure pursuit.
- The residual identifier (ontrack2025, extended).
- Equilibrium linearisation, RK4 substeps, latency roll-forward and τ RLS. These are
  engineering choices or improvements.

**Overlap and novelty risks.**
1. The two decaying-μ CARLA runs are the same runs the identification manuscript
   (`../submission/`) reports.
   - Identification paper: identification metrics.
   - This paper: control metrics and the new grip-budget reconstruction.
   - Editors may still see this as data reuse; see G1.
2. An 8-gram overlap scan of the prose against `../submission/main.tex` found only standard
   declaration boilerplate and figure paths. Two shared spans (the clock sentence and the
   raceline caption) were rewritten.
3. The identifier's description (Section 7.1) is written from scratch and cites
   ontrack2025, s4d, pinn, DE and brush. It does not cite the companion manuscript, as
   decided.
4. The words "novel", "first" and "state of the art" appear only in the section heading and
   in the bounded search statement.

## D. The paper

`main.tex` → `main.pdf`, 33 pages. `./build.sh` output: 0 errors, 0 overfull boxes, 0
undefined references or citations, clean `.blg`, blinding check clean. The abstract is 235
words.

## E. Missing data, placeholders and assumptions

**Placeholders.**
- P1 (resolved 2026-09-25): Table 9 is filled from the seven `abl-*` runs.
  - `tools/paper_numbers.py` derives every cell (`pre_departure` block per arm);
    `tools/ablation_rho.py` renders Fig. 8 (`Figures/ablation_rho_ref.pdf`).
  - `graphs/cmp_mpc_ablation_decay_mu/` holds the `compare_scenarios.py` output for the
    ablation (not used directly by the paper).
  - Statistics stop at the first MPC sample with |e_y| > 1 m. The run-out (≈110 s of MPC
    driving on the frozen surface after lap 3, during shutdown) is included, so the
    no-sigma departure at 502.0 s (7.4 s after its third lap) counts.
  - Lap times are wall-clock and differed 8–14 s/lap between the two full-budget runs at
    equal speed, so the table reports mean v_x instead.

**Missing data, where no claim is made.**
- Repeated runs or seeds for confidence intervals.
- Step-friction schedules (`step40_*` exist in `friction_schedule.py`).
- Total controller cycle latency: linearisation and Newton solves are untimed.
- A measured I_z.
- Any hardware run.

**Assumptions stated in the text.**
- The commanded-friction clock and `t_run_s` start within a few seconds of each other.
  Both are wall clock; the offset is unmeasured and is at most the controller benchmark's
  start-up delay.
- Plant μ = 0.70 × commanded μ.
- D̂ = a_P/g, valid because the identified D is equal on both axles in every set.

**Derivation.** `tools/paper_numbers.py` prints every Results number, computed from `graphs/control/*-decay-mu/raw/controller.csv`, `lap_times.csv`,
`handover_transient.csv`, `adaptive_stack.log` and
`graphs/identification/*-decay-mu/raw/mu_commanded.csv`. Copy it into the repo if you want
the derivation kept.

## F. Citation and reference audit

- 55 keys are cited and 55 entries are in `references.bib`. None is missing and none is
  uncited (`ljung1999sysid` was removed).
- 30 new entries were verified against Crossref (`api.crossref.org/works/<doi>`): authors,
  title, venue, volume, issue, pages and year.
- The two CMU technical reports (Coulter 1992, Snider 2009) have no DOI and were verified on
  the CMU RI server; they carry URLs.
- Carried over unchanged from the verified identification bibliography: acados2022,
  hpipm2020, pacejka2012book, rajamani2012, kabzan2019lbmpc, hewing2020cautious,
  liniger2015, llampc2025, heilmeier2020, forzaeth2024, amz2020, astrom1995adaptive,
  carla2017, ontrack2025, fiala1954, svendenius2004brush, acosta2017friction, tumracetraj,
  physxvehicle, khaleghian2017survey, storn1997de, gu2022s4d, raissi2019pinn and
  simfidelity2026.
- Entries without a DOI (books, arXiv, software, tech reports): astrom1995adaptive,
  carla2017 (PMLR URL), coulter1992implementation, fiala1954, gu2022s4d (arXiv),
  llampc2025 (arXiv), pacejka2012book, physxvehicle, simfidelity2026 (arXiv),
  snider2009automatic and tumracetraj.
  - [REFERENCE TO VERIFY] pacejka2012book: look up and add the publisher DOI of the 3rd
    edition, if one exists.
  - [REFERENCE TO VERIFY] gu2022s4d: check whether the NeurIPS 2022 proceedings volume and
    pages can replace the arXiv note.
  - llampc2025 and simfidelity2026 are preprints. Check for a peer-reviewed version before
    submission.
- Checked that each citation supports the claim it is attached to:
  - kong2015kinematic → kinematic model adequacy
  - falcone2007predictive → LTV vs NMPC
  - beal2013model and brown2017safe → envelopes
  - berntorp2020trajectory and vaskov2024friction → friction-adaptive NMPC
  - garone2017reference → reference governors
  - lipp2014minimum → speed profile over a fixed path
  - hanus1987conditioning → bumpless transfer
  - hespanha2003hysteresis and liberzon2003switching → dwell and hysteresis
  - awad2022model → switching between models inside one MPC; jung2025model → pure
    pursuit/Stanley blending (worded accordingly)
- Style: sn-nature numbered, `\cite{}`, `Figure~\ref`, `Table~\ref`, `Eq.~\eqref`. This
  matches the template's required citation style.

## G. Recommended revisions before submission

1. **Related-manuscript disclosure: done.** `cover_letter.md` names the identification
   manuscript and states what the two share and how they differ. The manuscript stays
   uncited, as chosen.
2. **Ablation (P1): done.** Table 9, Fig. 8 and the Discussion now report it. Repeating
   the no-sigma, no-axle and no-grip-budget arms matters most, since those carry the
   term-necessity claims.
3. **Repeat each arm at least three times** and report mean ± spread. CARLA and HPIPM are
   not bitwise deterministic.
4. **Fix two supervisor defects the paper now documents**, or keep them as limitations.
   The code was left unchanged, because the text reports the runs as they were made.
   - The float32-vs-double box comparison rejects a coefficient exactly on its bound.
   - `G6` tests signed e_y.
   - (`mpc_forward_retry_period_s` is also unused.)
5. **Fonts.** The matplotlib figures embed Type 3 DejaVu fonts. Some Springer production
   checks prefer Type 1/TrueType. Re-export with `pdf.fonttype: 42` if production
   complains.
6. **Title page.** Two `CONFIRM BEFORE SUBMITTING` markers remain:
   - the second author's affiliation, plus street and postcode;
   - the contribution statement, which was proposed, not recorded.
7. **Stale files.** Delete the identification-only files in this directory (see README)
   before building the upload package. `make_zip.sh` still packages the identification
   submission's file list; update it.
8. **AI-use disclosure: decided against** by the authors (2026-09-25). Springer Nature
   asks for LLM use beyond copy editing to be documented in the Methods; the authors carry
   that policy risk.
9. **Optional.** Measure the full MPC cycle time (linearisation plus Newton plus QP) and
   report it beside the QP time.
