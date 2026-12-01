# Confidence-gated dual-expert active suspension control with unreliable road preview

This repository contains the MATLAB experiments, Simulink training models, policy weights, road and fault seeds, per-road measurements, and figures and tables for the study. The 48 XP roads were used to compare controller designs. The 24 EV roads were used for an independent evaluation of the selected design. Each road has a composite intermittent-fault run and a whole-packet loss run.

Use the [figure and table index](docs/figure_table_index.md) to find the data and experimental code for each of the 18 figures and 34 tables. The [data guide](docs/data_guide.md) describes the units, signal fields, expert pairs, and statistical comparisons.

## Run a simulation

Set the MATLAB current folder to the repository root. This example runs 32 control steps on road XPC01 using the first expert pair. Each step is 10 ms. Omit the step count to run the entire record.

```matlab
addpath('src/matlab')
result = run_event("XPC01","PACKET",1,32);
disp(result.arms)
disp(result.force(1:4,:))
```

Use `"COMPOSITE"` for composite faults or pass `"ablation"` as the fifth argument for an ablation run. For individual faults, choose a `Case` from the corresponding `conditions.csv`. Parameter sweeps use `SourceCase`.

```matlab
ablation = run_event("EVC02","PACKET",2,40,"ablation");
pointLoss = run_benchmark("point_loss",1,1,12);
speed = run_scan("speed",1,"PACKET",1,12);
```

## Data and figures

| Topic | Files |
|---|---|
| Roads, faults, and closed-loop responses | [Seeds](data/roads/event_seeds.csv) · [Time histories](data/signals) · [XP results](data/events/XP) · [EV results](data/events/EV) |
| Controller comparisons and sensitivity | [Benchmarks and individual faults](data/benchmarks) · [Ablations](data/ablations) · [Parameter sweeps](data/scans) |
| Training and computational costs | [Expert weights](models) · [Training records](data/training) · [Execution time and memory](data/resources) |
| Figures and tables | [Paper figures](figures/paper) · [Editable Origin projects](figures/projects) · [Tables](tables) |

## Training and software

Closed-loop simulations use MATLAB and Optimization Toolbox. The supplied MEX files run on Windows x64. Acceleration spectra use Signal Processing Toolbox.

Training requires Simulink, Reinforcement Learning Toolbox, Deep Learning Toolbox, and Control System Toolbox. Run `addpath('src/training','src/matlab')` before calling `train_feedback(seed,outputDir)` for three-stage non-preview SAC training or `train_preview(pair,outputDir)` for preview expert adaptation. Use a new output directory. Closed-loop experiments load the supplied trained weights directly.

The [MATLAB source directory](src/matlab) includes the C vehicle integrator and the MATLAB constraint solver. Rebuilding the integrator requires a C MEX compiler. Rebuilding the constraint solver requires MATLAB Coder and Model Predictive Control Toolbox.
