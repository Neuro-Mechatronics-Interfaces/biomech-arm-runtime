# 128-channel HDsEMG sleeve: integration and validation plan

This is a proposed research integration, not an implemented decoder or a validation result. The runtime currently accepts model actuator excitation and exposes simulated state, scratch pose evaluation, landmark fitting, and inverse-analysis references. Use [myoHand](primary_model.md) as the initial 39-channel hand model and [native_api.md](native_api.md) for the export contract.

## Experimental boundary

A 128-channel forearm montage measures spatial mixtures of electrical activity. Its channel index identifies an electrode/reference measurement, whereas the model's channel index identifies a muscle actuator. Neither a one-to-one mapping nor a fixed 128-to-39 truncation is meaningful. The neutral hand package contains no electrode geometry, tissue conductivity, motor-unit action-potential generator, trained EMG decoder, or manipulation object. Rendered muscle paths are anatomical visualization data, not a surface-potential forward model.

The planned integration keeps acquisition and learning upstream of JNI. The solid runtime box below exists; dashed components and their validation require external implementation. Independent kinematics and object/load evidence are needed to assess results.

## Integration diagram

<!-- graphviz:docs/diagrams/hdsemg_integration.dot -->
![Proposed sleeve processing and held-out validation around the existing myoHand runtime](diagrams/hdsemg_integration.svg)
<!-- /graphviz:docs/diagrams/hdsemg_integration.dot -->

## Acquisition and synchronization contract

Record a session manifest and synchronized streams before training. Proposed fields below are experiment metadata, not new C ABI fields:

| Record | Required information |
| --- | --- |
| Participant/session | Anonymous participant ID, hand side, anthropometric measurements, session/day, calibration ID, don/doff and sleeve reapplication events |
| Montage | All 128 channel IDs in acquisition order, electrode locations in a forearm frame, grid dimensions/spacing, orientation, anatomical landmarks, reference/ground, mono/bipolar derivation, channel permutations and bad-channel masks |
| Raw signal | ADC units and conversion to volts, gain, sampling rate, hardware anti-alias/filter configuration, clipping, packet sequence, missing samples and device timestamps |
| Clock mapping | Device sample counter to monotonic host-time offset and drift, synchronization events, transport jitter, suspend/reconnect segments and uncertainty |
| Features | Filter/scaler versions and training provenance, window start/end/assigned time, hop, quality mask, causal versus acausal operation and measured processing delay |
| Independent reference | Camera/glove/mocap calibration, coordinate transforms, joint-angle conventions, uncertainty/occlusion masks, object pose, manipulation events, force/tactile data where available |
| Runtime/decoder | ABI/build and MuJoCo version, full package hash, model identity, channel fingerprint/order, decoder and preprocessing hashes, initial state, scene/load configuration, submitted and applied sequences |

Select raw sampling and hardware filtering for the sleeve's measured bandwidth; the runtime's 100 Hz control cadence is not a raw EMG acquisition rate. As an initial experimental choice, compare causal amplitude features from 50, 100, and 200 ms windows with a 10 ms hop. Those are candidate settings to evaluate against the device bandwidth, motion speed, noise, and latency budget, not established optimums. Characterize motion artifact, mains interference, clipping, contact loss, and channel cross-talk before choosing filters or spatial derivations. Fit all normalization and artifact thresholds on training/calibration data only.

Map acquisition timestamps into the runtime's monotonic clock and measure offset/drift with shared synchronization events. Log capture/window end, feature-ready, submit, apply, and state-produced times separately. Label a feature by an explicit window convention; tune any EMG-to-motion lag on training/validation trials and freeze it before test evaluation. Report the total causal delay, including window accumulation, filters, wireless transport, inference, and runtime cadence. Do not shift test labels to maximize agreement.

Keep raw EMG, quality flags, measured kinematics, object/load data, and runtime outputs in a common session recording. `.bactr` stores activation records and identity metadata; the current Android writer records submitted vectors and does not implement its `recordApplied` option. It cannot reconstruct the complete experiment by itself. Log polled state once per new `frameIndex`, with `appliedSequence`, and retain acquisition data independently of a slow UI poller.

## Unsupervised structure and prediction are separate evaluations

Let `x(t)` be the 128-dimensional voltage sample, `f(k)` the causal window features, `z(k)` a learned latent representation, `u(k)` the model's 39-dimensional excitation, and `q(k)` the generalized hand position. These are different quantities with different units. An NMF of nonnegative channel envelopes, for example, factors **electrode-space** activity; it does not establish a muscle-space synergy matrix. Spatial proximity, cross-talk, arm pose, and electrode displacement can all structure the recording.

For structure discovery, compare standardized features with PCA, nonnegative envelope factorization, and a clustering baseline. Select dimension/cluster count using training and validation data. Assess held-out reconstruction, assignment stability across initializations and resampling, occupancy, transitions, and robustness to dropped or shifted electrodes. Use independently recorded pose, force, and manipulation phase only to interpret and evaluate frozen clusters. Check whether clusters track participant/session, sleeve position, signal amplitude, or artifact rather than task structure. Cluster IDs require alignment across fits before comparing labels; a visually separated embedding alone is insufficient evidence of physiological classes.

For prediction, compare three routes on identical held-out trials:

| Route | Implementation boundary | What it establishes |
| --- | --- | --- |
| Direct pose baseline | Features/history to selected joint coordinates or landmarks; `evaluatePose(qpos)` for model geometry | Whether EMG predicts measured hand state without excitation inference |
| Latent representation baseline | Training-only latent features plus the same pose regressor | Whether discovered structure improves label efficiency, generalization, or robustness |
| Excitation-driven model | Calibrated features/history to 39 excitations; `submitActivationFrame`, step/poll | Whether forward dynamics improves prediction over the direct baseline |

Also include a constant/rest pose and a last-observation predictor when a prior measured pose is available. Give each method the same causal information and report its calibration requirements. For direct pose, retain unpredicted coordinates from a documented calibrated reference; do not silently set them all to zero. Scratch evaluation converts qpos to landmarks without applying it to the live simulation. If using live kinematic corrections through fit candidates, evaluate the resulting EMG-plus-kinematics method separately from EMG-only decoding.

A muscle-excitation decoder needs bounded, finite outputs in manifest order and an explicit treatment of weakly observed/deep and intrinsic hand muscles. A forearm sleeve does not directly observe all hand intrinsics, and a full arm adds proximal muscles outside the montage. Compare priors, actuator cost weights, additional sensors, and uncertainty rather than declaring every model muscle measured. Channel validity at the ABI is model-channel validity; derive it from electrode quality and decoder confidence. Continuously sending all-invalid frames currently refreshes the frame-level freshness timer while holding old channel values, so loss handling needs its own expiry/reset policy.

`inverseActivation` and `solveCmcTrajectory` can supply model-derived reference targets for training comparisons. Static optimization selects a regularized bounded solution to a redundant force-allocation problem; pose alone does not identify simultaneous antagonist co-contraction. The returned static activation is not automatically the excitation needed for dynamic forward replay. CMC includes scratch replay and explicit lookahead/latency diagnostics, but is acausal and must remain an offline reference. Preserve output timestamps and infeasible/saturated-frame flags; do not use reference residuals as independent ground truth. Existing scratch inverse routines reset applied loads, so establish a load-aware reference before labeling object-contact trials.

## Recording protocol and evaluation

Start with rest, individual digit flexion/extension, thumb opposition, wrist deviation/flexion, forearm rotation, and graded holds with measured force. Include both supported and unsupported forearm postures. Progress to pinch, grasp/lift/hold/release, in-hand rotation, and object transfer across objects with different geometry, friction, mass, and required force. Record transitions and unsuccessful attempts, not just selected steady-state windows. Repeat trials across days and sleeve reapplications, with position changes and fatigue represented in the protocol.

Acquire independent hand kinematics throughout; synchronized calibrated glove or multi-view tracking should expose uncertainty and occlusion rather than assign invented angles. Record object pose and instrumented forces/tactile contact for a subset. Similar poses under different loads are a useful test of whether an excitation model captures information beyond pose. Fit model geometry/joint conventions on calibration trials, then freeze them for held-out evaluation. Report subject-specific scaling and registration residuals.

Split by whole trial before creating overlapping windows. Group by participant, day, sleeve application, and object as appropriate; fit scalers, factorization, clustering, lag, and hyperparameters inside the training/validation split. Report within-session, held-out-session/reapplication, held-out-object/task, and held-out-participant results separately. Prevent adjacent windows or acausal CMC segments from crossing split boundaries. Distinguish inference without new calibration from performance after target-session calibration.

| Question | Reported evidence |
| --- | --- |
| Is pose predicted? | Per-joint MAE/RMSE in degrees and range-normalized error; world/palm-frame fingertip error in mm; coverage and error by motion, load, participant and confidence |
| Does dynamics help? | Same-split direct versus excitation-driven error, temporal lag, drift, reset frequency, saturation, joint-limit occupancy, warning/divergence rate; ablate priors and contact assumptions |
| Is object manipulation represented? | Independent object-pose/contact/force error where measured, phase-specific hand error, slip/drop and task completion; no force claim from pose alone |
| Is structure stable and useful? | Held-out reconstruction/stability, association with measured state versus nuisance variables, downstream error/label-efficiency gain over the matched baseline |
| Can Android sustain it? | p50/p95/p99/max capture-to-state latency and jitter, packet/submit drops, state overruns, deadline misses, memory/allocation, power/thermal behavior, and recovery after disconnect |

Choose numerical acceptance thresholds from sensor accuracy and task tolerances before the final evaluation. Publish per-participant results and participant-level uncertainty intervals; overlapping windows are not independent replicates. Report failures and excluded coverage along with average errors. No acceptance thresholds or human validation results have been established in this repository.

## Implementation and test gates

The following work remains beyond the current Windows regression suite described in [primary_model.md](primary_model.md):

1. **Contract hardening:** test explicit finite-value rejection, full-ring versus consumed-frame outcomes, repeated polls, source-clock drift, all-invalid-channel expiry, reset/reconnect sequencing, and single-producer/single-poller enforcement. Fix/document Android submitted-versus-applied recording and its submit-path disk I/O. Expose qacc/sensordata through JNI if an experiment needs them. Correct the legacy Python ctypes config layout before using it as an offline current-ABI client.
2. **Hand-model regression:** retain the passing standalone per-muscle physical checks as automated hand/arm regressions, then add hand-specific static inverse and weighted-force checks, recorded hand-trajectory forward replay, and fit/evaluate scratch-isolation checks. Test range signs, thumb frames, fingertip ordering, body-local transforms, unavailable wrist sites, activation lag, and sensitivity to geometry/load assumptions. Existing elbow inverse regressions do not establish these hand behaviors.
3. **Acquisition adapter:** implement a versioned sleeve/channel-map reader, synchronized loss-aware recording, causal feature extraction, training-only normalization, and a bounded decoder adapter. Retain raw recordings for repeatable offline replay before using BLE/USB in real time.
4. **Object/load validation:** package a hand manipulation scene or select the full arm scene, verify collision geometry and friction, record initial object state, calibrate external forces, and extend/test inverse analysis to reproduce the intended scene loads. Generalized-force masks must account for unactuated object DOFs; static all-DOF solves can be infeasible for a free object.
5. **Android parity:** rebuild the matching AAR and run instrumented load, pulse, replay, geometry, fit, CMC, and pose-evaluation cases on arm64 hardware. Update the sample's `myoArm` dimension expectation from the live manifest for scene-enabled packages. Compare trajectories with stated tolerances across desktop/ARM instead of assuming bitwise floating-point parity.
6. **Held-out study:** run the baselines and splits above, measure calibration effort and uncertainty, and decide whether a runtime-assisted decoder improves pose/load prediction and practical latency enough to justify its added assumptions.

The first useful deliverable is a reproducible offline dataset/adapter benchmark using synchronized EMG and measured hand motion. A trained 128-to-39 decoder and full dexterous object simulation are later deliverables, contingent on those results. This plan requires no new C ABI for raw EMG; the existing boundary can carry model controls or evaluate predicted poses.

## External reference data

These sources motivate test design; none is evidence that this runtime has been validated with a sleeve. Their electrode layouts and tasks differ from the proposed montage, so transfer requires an explicit mapping and a separate evaluation.

- [A database of high-density surface electromyogram signals comprising 65 isometric hand gestures](https://www.nature.com/articles/s41597-021-00843-9) provides a directly relevant 128-channel forearm example: 20 participants and synchronized hand-joint forces. Its isometric tasks support acquisition/representation checks; they do not substitute for dexterous object-motion validation.
- [SEEDS: simultaneous high-density EMG and finger joint angles](https://www.nature.com/articles/s41597-019-0200-9) records 126 flexor-array channels plus eight extensor electrodes with joint angles. It provides a kinematic-regression reference with a different montage.
- [Hyser, PhysioNet version 2.0.0](https://physionet.org/content/hd-semg/2.0.0/) contains 256-channel recordings from 20 participants across two sessions, gesture tasks and finger-force tasks. It supports session/force baselines; selecting 128 channels is an experimental subsampling choice, not a matched sleeve validation.

References checked 2026-11-12. Cite the dataset authors and original publications when using recordings; preserve dataset versions and preprocessing provenance.
