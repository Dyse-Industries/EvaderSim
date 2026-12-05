# Tests

Checks that cite a written model and compare against its figures. Not flight trials.

```bash
.venv/bin/python -m pytest evader-py/tests
```

| File | Checks |
| :--- | :--- |
| `test_sizing.py` | Sizing formulas vs rounded figures in [`camera-localization-sizing.md`](../../documentation/perception/camera-localization-sizing.md) |
