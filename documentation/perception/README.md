# Perception

Beacon geometry and how far a camera fix can be trusted. The detector that runs is [`beacon_detector`](../../ros/src/evader_perception/README.md). The solver is `evader_py.estimation.beacon`.

| Page | Read it for |
| :--- | :--- |
| [`beacon-detector-design.md`](beacon-detector-design.md) | Nominal detect + P3P solve |
| [`../estimation/stabilizer-design.md`](../estimation/stabilizer-design.md) | Nadir derotation for association / bore images |
| [`camera-localization-sizing.md`](camera-localization-sizing.md) | Image-point error to position error. Its LED coordinates are an older layout, not the car's. |
| [`placement-noise.ipynb`](placement-noise.ipynb) | Placement noise for that sizing |
| [`led-layout-optimization.ipynb`](led-layout-optimization.ipynb) | Layout study. Not what the car flies today. |

`research/` holds cited sources. The running 4-LED layout is `SIM_LED_LAYOUT_BODY` in `evader_py.estimation.example_coefficients`.

Back to [`../system.md`](../system.md).
