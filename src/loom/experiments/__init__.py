"""Experiment toolset: everything needed to run a study on the Loom core.

The core (``src/loom`` outside this package) is deterministic given its
inputs and never imports this package (``tests/test_layers.py``). Randomness,
demand, intruders, measures, outputs, checkpoints and the runner live here.
Concrete studies live in ``experiments/<study>/`` at the repository root.

Modules:

- ``seeds``: one primary seed per run, one derived stream per purpose;
- ``processes``: saturated demand and the intruder process;
- ``network``: fixed-itinerary dispatch, transfer and empty returns;
- ``network_measures``: throughput windows, blocking, delays and collision
  rates of a network run (P10);
- ``measures``: the study's measures, observed at each decision boundary;
- ``sinks``: scalar logger and table store;
- ``checkpoint``: periodic checkpoints and resumption;
- ``callbacks``: hooks and stopping criteria;
- ``runner``: one run from a configuration and its overrides; the grid.
"""
