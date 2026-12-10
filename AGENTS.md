# my-project
One sentence: the scientific question this code answers.

## Commands
- Environment: `conda env create -f environment.yml`, then `conda activate my-project`
- Fast tests: `pytest -q -m "not slow and not hardware"`
- Lint and format: `ruff check . --fix` and `ruff format .`

## Layout
- src/my_project/: the package. notebooks/: exploration only, never imported.
- tests/known_answers/: reference values supplied by the human, each with its source.
- docs/plans/: one plan per feature (handoff-plan skill). docs/adr/: key decisions and why.
- data/: not in git; data/README.md says where the data came from.
- refs/: local papers and third-party code, not in git. Read when relevant; never import from it; reused code goes into src/ with its licence and source.

## Scientific rules for this project
- tests/known_answers/ is the source of truth: agents may add tests around it, never change expected values.
- Every function that computes a quantity gets a known-answer or invariant test.
- Units in names and docstrings; physical constants with their source.
- Fail loudly: no silent fallbacks; report counts of dropped or filled values.
- Fix random seeds; save a provenance file next to every result.

## Workflow
- Who does what: agent-roles skill. Plans: handoff-plan skill. Science review: sci-review skill on sci- branches.
