# Data guide

## Reading one road record

The directory `data/signals/XP/XPC01/packet/` contains the whole-packet loss run for the first class C road in the XP set. The matching row in the [seed table](../data/roads/event_seeds.csv) gives the road and fault seeds and the order of the two interruptions. Time is in seconds, road height and displacement are in meters, and force is in newtons unless a field specifies other units.

| File or field | Contents |
|---|---|
| `input.mat` | `t` includes the endpoint. `zr` is the road height at the wheel. Each row of `rawP50` contains the 50 preview samples received at a control step. `transportValidity` records sample validity. `window` and `windowNames` identify the evaluation windows. |
| `main_pair1.mat` through `main_pair3.mat` | `arms` lists the controllers in column order. `request` is the force command entering the queue, `force` is the applied force, and `guard` indicates activation of the contact guard. Records are aligned to control intervals. |
| `interval` | Dimensions are control interval × physical quantity × controller. The first nine columns are described below. |
| `gates.mat` and `ablation_pair*.mat` | Gate histories and ablation runs. Use `arms` in each run to identify the columns. Use `main_pair*` for the main comparisons and `ablation_pair*` for ablations. |

The nine interval quantities, in order, are the integral of squared body acceleration, time out of tire contact, peak absolute body acceleration, peak absolute suspension travel, minimum unclipped normal load, longest continuous time out of contact within the interval, time out of contact at the start of the interval, time out of contact at the end of the interval, and the number of transitions from contact to loss of contact. To calculate acceleration RMS over a window, sum the first column across its intervals, divide by the window duration, and take the square root.

## Controllers and expert pairs

The three sets of actors are paired by index. The non-preview actors have seeds 2401–2403, the ideal-preview references have seeds 2601–2603, and the noise-adapted preview actors have seeds 2901–2903. The three adapted actors use episodes 25, 30, and 30, respectively. The ideal-preview reference includes the deterministic mean branches of its source actors. The full controller uses the feedback and preview weights from the same pair. The [actor lineage table](../data/training/expert_lineage.csv) lists source seeds, selected episodes, and roles.

| Identifier | Controller or configuration |
|---|---|
| Passive, LQR, NonPreview | Passive suspension, linear quadratic regulator, and non-preview SAC, respectively |
| IdealPreview, UngatedPreview, Proposed | Ideal-preview reference, ungated expert using raw perturbed preview, and full controller, respectively |
| GuardNP, GuardEqual, GuardOpen | Matched receiver processing and protection, with preview weights fixed at 0, 0.5, and 1, respectively |
| RawEqual, RawScalar, RawGate | Configurations that use raw perturbed preview |
| Proposed with T, R, or V suffixes | The letters specify the retained confidence factors. T measures temporal consistency, R measures historical preview error against the observed road, and V measures sample validity. |

## Statistical comparisons

- `COMPOSITE/ALL` covers the full 60 s composite run. For each interruption, `PACKET/NET` begins at packet loss and ends 2 s after reception resumes. Each road has one 150 ms and one 300 ms interruption. `LOSS` and `POST` separate the loss and recovery phases.
- Each paired percentage reduction uses the comparator RMS for the same road, expert pair, and event window as its denominator. Events and experts are averaged with equal weight within each road, then roads are averaged with equal weight. Main comparisons use 20,000 whole-road bootstrap resamples within road classes B, C, and D, with seed 482251. The two main windows and six comparators (LQR, NonPreview, UngatedPreview, and three fixed weights) give 12 comparisons with simultaneous Bonferroni intervals. The ablation tables report the family size for those comparisons.
- Figure 6d uses pointwise 95% t intervals across 24 road means per noise level. The 4,400 points in Figure 8b are time-correlated control steps. Figure 9 distinguishes simultaneous intervals for the main windows from pointwise intervals for individual fault phases.
- Welch estimates use the [signed acceleration records](../data/spectra/acceleration), sampled at 100 Hz. After removing the first 5 s and the mean, the analysis uses a 1,024-sample periodic Hann window, 512-sample overlap, and a 4,096-point Fourier transform. In the 0.5–2 Hz band, the power advantage over LQR is −5.17 dB on XP and −5.21 dB on EV (Table S11). The [XP exception records](../data/events/XP/exceptions.csv) identify individual roads.
- The [benchmarks](../data/benchmarks) include per-expert results for individual faults. [Within-packet interpolation](../data/benchmarks/point_loss/interpolation) and [random packet age](../data/benchmarks/delay/random_packet_age) include per-expert, per-road, and summary tables. Use `"interpolation"` or `"random_age"` as the fifth argument of `run_benchmark`. Random ages range from 0 to 100 ms and use the seeds for the zero fixed-delay condition.
- The [nine parameter sweeps](../data/scans) include road and fault settings, per-expert event measurements, per-road results, and equally weighted road summaries. To generate a time history, select the level and road in the appropriate `conditions.csv` and call `run_scan`. The main and ablation time histories are in [signals](../data/signals).

## Time and memory measurements

`online_start` and `online_tick` use a road-specific normalization scale for historical preview error. The experiments use 0.3 times the standard deviation of the road-height record for that protocol, subject to a lower bound. The controller receives road height at the current wheel position. Offline window RMSE is an evaluation metric.

Timing starts at packet receipt and ends when the force request enters the queue. Vehicle state reconstruction is outside the timed interval. Measurements use a single MATLAB computational thread after warm-up and omit the final sample, which has no following control interval.

Add `src/analysis` to the MATLAB path. Call `measure_latency("XPC01","PACKET",1,20)` for elapsed time per control step in milliseconds. Use `measure_memory("Proposed",1,1)` to measure the process working set. Start a fresh single-computational-thread MATLAB process for each memory measurement.
