# HiveLab

Can a low-cost, vision-guided workstation built around the Seeed reBot B601-RS arm carry out chemist-validated synthesis steps (vial transfer, liquid dosing, heating, sampling) reliably and safely enough for an AI agent to run closed-loop exploratory chemistry, starting with metal-templated imine assemblies?

This repo holds the AIchemy pump-priming prototype (12 weeks): the modular workstation and its drivers (WP1), AprilTag localisation and a SmolVLA feasibility benchmark (WP2), and a minimal agentic harness that selects skill files and pre-validated core scripts (WP3).

Set up: `conda env create -f environment.yml`, `conda activate hivelab`, `pre-commit install`, `no-mistakes init`.

Safety: the arm is driven only through `hivelab.safety`. Read the safety rules in AGENTS.md before running anything marked `hardware`.
