# ArtusAPI internal tests

The `test_*.py` files use **mocks only** (no serial, no hand). They are meant for local or CI use.

Two folders are different. They need a connected hand, are run by hand, and are not picked up by the
commands below:

- [`timing_benchmark/`](timing_benchmark/): measures the control frequency achieved. See its
  [README](timing_benchmark/README.md).
- [`dex_demo/`](dex_demo/): cycles an ARTUS Dex through the poses in `data/hand_poses/`. **The hand
  moves.** Run with `python3 tests/dex_demo/dex_demo.py`; Ctrl+C puts the hand to sleep and exits.

## Run from repository root

```bash
cd /path/to/Sarcomere_Dynamics_Resources
python3 -m unittest discover -s tests -t . -p "test_*.py" -v
```

With pytest (optional):

```bash
pip install pytest
python3 -m pytest tests -v
```
