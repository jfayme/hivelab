# Proposal: what this project promised

Source: "AIchemy Pump Priming Call 2026: Proposal" for HiveLab, sent to the AIchemy Hub (deadline 2026-12-04). The full PDF, with the costing, is kept out of git at `refs/proposal/AIchemy Pump Priming Hive lab.pdf` (sha256 `1d689d90b73505f9ee6210c633b02fc6618975ba437f661c2f23584d5f8bd37d`).

This file restates the scope without costs, so that agents and collaborators can plan against it. It records what was promised, not what has been decided since: plans live in `docs/plans/`, decisions in `docs/adr/`. Where this file and the PDF disagree, the PDF wins.

**Title.** HiveLab: low-cost agentic automation for exploratory chemistry, from one workstation to cooperative swarms.

## 1. The problem

- An "AI scientist" in chemistry needs live experiments. Chemical space is too large to screen exhaustively, and models trained only on computed data often transfer poorly to real reactions.
- Experimental data are the ground truth. They recalibrate classical ML models (keeping them in their domain) and test the hypotheses of agentic explorers.
- Most autonomous labs are expensive, monolithic and built around people. They handle single-objective, well-codified tasks.
- Exploratory platforms, including the group's mobile-robot workflow (Dai et al., Nature 635, 890 (2024), doi:10.1038/s41586-024-08173-7), rely on fixed instruments and hand-coded decision rules.
- Recent LLM-driven systems either propose hypotheses without testing them, follow known protocols on costly commercial equipment, or leave the decisions to the chemist.
- Discovery often comes from the unexpected. A platform must be able to change course after a procedural exception or a surprising result, through repeated hypothesis-test cycles.

## 2. The long-term vision (beyond this grant)

- **Hardware:** a modular platform built from low-cost, off-the-shelf parts, unified by open Python APIs so that agents can drive it.
  - Synthesis: dispensing, stirring, heating.
  - Low-fidelity inline sensing: Raman, UV, multi-angle vision. Telemetry: O₂, moisture, temperature, light.
  - High-fidelity off-line analysis: HPLC, NMR.
- **Perception and control:** Vision-Language-Action (VLA) control and multi-view perception locate reconfigurable labware, check each manipulation and adapt to physical variation, instead of relying on fixed, pre-calibrated coordinates.
- **Agent harness:** a central Overseer agent coordinates subagents for:
  - Planning: literature mining, hypothesis generation, protocol design;
  - Guarded Execution: hardware control, safety, inventory;
  - Curation: analysis, data stewardship.
- **Grounding the LLM:**
  - Classical ML models (deterministic predictions, uncertainty maps) anchor the planning.
  - Confidence-gated "System 1" models gate procedural decisions. The proposal names "Jev" and "Gemini Decision 1" as examples.
  - Subagents follow human-written skill files that encode how chemists work (for example reaction planning, analytical interpretation). They call pre-tested, human-validated core scripts for basic actions.
  - The LLM picks skills and scripts and writes machine-executable protocols. Automated curation standardises the outcomes, which update the ML models and inform new hypotheses.
- **The loop:** a closed Think-Test-Learn cycle, aimed at strategic exploration rather than brute-force data collection.
- **Swarms:** low cost lets several robots work on one goal, testing different hypotheses in parallel.

## 3. What this 3-month project delivers

A prototype that validates only the core of the vision, ahead of a follow-on grant:

- (a) the modular design around the Seeed Studio reBot Arm B601-RS;
- (b) VLA feasibility for reconfigurable manipulation and recovery from small perturbations;
- (c) an agentic harness that selects validated skill files and core scripts for a model chemistry.

## 4. Work packages

### WP1 (weeks 1-4): hardware, fluidics and deterministic core scripts (robotics PDRA + PI)

- (a) Assemble the workstation on an optical breadboard from existing hardware:
  - reBot Arm B601-RS;
  - RealSense D405 depth camera and two 1080p wide-angle cameras;
  - 250 µL and 5 mL Runze syringe pumps with 12-port valves;
  - Paradox® reactor block and IKA RCT Digital hotplate;
  - 60-position 2mag stirrer;
  - pre-built Arduino telemetry.
- (b) Make a custom gripper, tool dock, needle dispensing head and wash station in-house (workshop, 3D printing).
- (c) Write unified Python drivers for all devices.
- (d) Set up low-level kinematic and dynamic control: gravity compensation, workspace and collision bounds, fail-closed limits. Build a Pinocchio/MeshCat kinematic digital twin from Seeed Studio's open-source repositories.
- (e) Pre-validate deterministic, fixed-coordinate core scripts, for example vial transfer, dosing and tool swapping.

### WP2 (weeks 4-8): dynamic localisation and VLA benchmarking (robotics PDRA + PI)

- (a) Upgrade the WP1 scripts with AprilTag 6-DoF localisation and wrist-camera visual servoing, so the deck layout can change (OpenCV hand-eye calibration, pupil-apriltags, Pinocchio).
- (b) Generate training demonstrations from automated AprilTag/IK trajectories across randomised deck poses.
  - Include runs that start from perturbed states (noise injection), so that the data contain recovery behaviour.
  - Fine-tune SmolVLA in LeRobot (full or LoRA).
  - Benchmark it on one or two bounded tasks, such as vial pick-and-place or liquid transfer, within the WP1 safety limits.
  - Larger VLAs (for example π0.5) may be fine-tuned on the Barkla HPC.

Both WP2 objectives build on existing open-source Seeed Studio repositories.

### WP3 (weeks 9-12): proof-of-principle harness and skill files (PI)

- (a) Write skill files for common chemistry tasks, for example reaction set-up, visual checks and analytical sample preparation.
- (b) Build a lightweight Overseer harness that selects skill files and calls pre-validated core scripts, with confidence-gated System 1 triage that pauses for human review.

## 5. The workstation (Figure 1a)

| # | Item | Role in the figure |
|---|---|---|
| 1 | reBot B601-RS arm | 6+1 DOF, open source |
| 2 | Wrist RGB-D camera | Labelled Intel RealSense D435 (see section 10) |
| 3 | Overhead webcam | Top-down view, AprilTag localisation |
| 4 | Side webcam | 90° view of the reactor block, tool dock and wash station |
| 5 | Syringe pump 1 | Runze, 12-port valve: reagents |
| 6 | Syringe pump 2 | Runze, 12-port valve: solvents |
| 7 | Reagent bottles | Feed pump 1 |
| 8 | Solvent and wash bottles | Feed pump 2 |
| 9 | 60-position stirrer | 2mag MIXdrive 60: stock solutions |
| 10 | Reactor block on hotplate | Paradox block on an IKA RCT digital |
| 11 | Vial rack | Empty 2 mL reaction vials |
| 12 | Tool dock | Needle dispensing head |
| 13 | Needle wash station | Rinse well, drains to a waste drum |
| 14 | Telemetry box | O₂, humidity, temperature, light |
| 15 | AprilTags | 6-DoF poses of labware |
| 16 | Optical breadboard | 900 × 600 mm |

## 6. The demonstration task (Figure 1b)

- **Goal:** find design rules for discrete assemblies, that is, which combinations give assemblies rather than polymers.
- **Space:** 10 diamines × 10 aldehydes × 3 metals (300 combinations). The data are unpublished, in-house, and so unseen by LLMs.
- **Budget:** 5 rounds of 6 reactions: 30 reactions, 10% of the space, in 1 week.
- **One round:**
  1. The Overseer forms hypotheses and plans the round, using skill files (the chemist's know-how: set-up, checks, preparation) and tools (web, cheminformatics).
  2. It writes a scientific protocol as machine-executable code (add, heat, stir, sample). A validator script rejects incomplete or mis-formatted protocols.
  3. An execution agent turns the protocol steps into an ordered list of pre-validated core scripts (transfer, dosing, wash). A validator script rejects unsafe plans.
  4. A System 1 gate decides go, retry or pause. It is confidence-gated and asks the chemist when unsure.
  5. Embodied control runs the actions: the SmolVLA policy, AprilTag 6-DoF poses, and fail-closed safety limits with a digital twin.
  6. Samples go to ESI-MS (Waters) and NMR (Bruker benchtop). A decision-maker judges whether an assembly formed, with a confidence from NMR and MS.
  7. The results log (outcomes and decisions) feeds the next round.

## 7. Resources (costs omitted)

- **In kind:** all WP1 hardware, workshop and 3D printing, PI time (40% FTE for the 12 weeks), Barkla HPC GPU access, LLM API costs.
- **Requested:**
  - A robotics PDRA for 2 months (weeks 1-8), to set up hardware integration, Python drivers, robot-arm control and computer-vision localisation, with the PI.
  - Consumables: 3D-printing materials, fittings, labware.
- **PI role:** hands-on for all 12 weeks. Co-develops the platform with the PDRA (WP1-WP2), leads the harness and skill files (WP3), and supervises. The proposal states that the PI has experience in chemistry automation, coding and ML, but limited hands-on experience with robot arms.
- **Industrial partner:** none.

## 8. Risks and mitigations, as stated

| Risk | Mitigation |
|---|---|
| VLA manipulation proves unreliable | The chemistry deliverables do not depend on the VLA. Routine operation uses AprilTag localisation, wrist servoing and pre-validated core scripts; the VLA stays a feasibility benchmark. |
| Guardrails or System 1 triage fail | Layered safeguards: fail-closed kinematic limits; wash, volume and thermal bounds in the core scripts; conservative System 1 confidence gates that pause for human review; a safety sign-off before each run. |

## 9. Commitments to the funder

- Share open-source designs and code with the Hub community.
- Use the prototype to support a follow-on grant and engagement with industrial partners.
- Lower the cost of entry to autonomous experimentation, so that any synthetic chemist can run AI-guided experiments from natural-language goals.

## 10. Where the proposal is ambiguous

- **Wrist camera.** WP1(a) says RealSense D405; Figure 1 says D435. Still open (`docs/plans/foundation.md`, question 4).
- **Pump sizes.** WP1(a) lists a 250 µL and a 5 mL pump; Figure 1 assigns one pump to reagents and one to solvents, but does not say which size is which.
