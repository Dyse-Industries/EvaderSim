# Notebooks

Hand runs of the models. Kernel is the repository `.venv`. They do not start the sim.

| Notebook | Exercises |
| :--- | :--- |
| [`car-dynamics.ipynb`](car-dynamics.ipynb) | `evader_py.process` |
| [`measurement-model.ipynb`](measurement-model.ipynb) | `evader_py.measurement` |
| [`beacon-detector.ipynb`](beacon-detector.ipynb) | Blob centroids and the beacon pose on captured frames |
| [`bag-estimator.ipynb`](bag-estimator.ipynb) | A companion bag or a `frames.jsonl` extract through the filter, then NEES, NIS, and a replay page |

How a bag becomes that last notebook's inputs is [`documentation/analysis/README.md`](../../documentation/analysis/README.md). `notebooks/data/` holds frames the beacon notebook reads.
