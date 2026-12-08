"""Write the developer Foxglove layout (evadersim.json) for the companion's topics.

Generated with the Foxglove Python SDK's layout API rather than edited by hand, because the
app's exported JSON is not meant for manual editing. Regenerate after changing this file:

    pip install foxglove-sdk==0.32.1
    python3 make_layout.py > evadersim.json

Then in the Foxglove app: Layouts, Import from file, evadersim.json. Connect to
ws://localhost:8765 (sim on the Mac) or ws://<pi address>:8765 (field).
"""

from __future__ import annotations

import sys

from foxglove.layouts import (
    BaseRendererGridLayerSettings,
    BaseRendererPoseTopicSettings,
    BaseRendererUrdfLayerSettings,
    ImageConfig,
    ImageModeConfig,
    ImagePanel,
    Layout,
    LogConfig,
    LogPanel,
    PlotConfig,
    PlotPanel,
    PlotSeries,
    SplitContainer,
    SplitItem,
    ThreeDeeCameraState,
    ThreeDeeConfig,
    ThreeDeePanel,
)


def three_d() -> ThreeDeePanel:
    """Both vehicles in the map: the rover URDF on TF, the estimate, the quad and its setpoint."""
    return ThreeDeePanel(
        title="Map",
        config=ThreeDeeConfig(
            # Ride with the rover, heading-aligned, from just above and behind where the quad
            # should be (20 m overhead per sim.yaml goal_server.follow), so the quad is in view.
            fixed_frame="map",
            follow_tf="ugv/base_link",
            follow_mode="follow-heading",
            camera_state=ThreeDeeCameraState(perspective=True, distance=22.0, phi=6.0),
            layers={
                "grid": BaseRendererGridLayerSettings(
                    layer_id="foxglove.Grid", label="Grid", frame_id="map", size=60, divisions=60
                ),
                "rover": BaseRendererUrdfLayerSettings(
                    layer_id="foxglove.Urdf",
                    label="Rover",
                    source_type="topic",
                    topic="/ugv/robot_description",
                    frame_prefix="ugv/",
                ),
            },
            topics={
                "/ugv/odom": BaseRendererPoseTopicSettings(
                    visible=True, type="arrow", show_covariance=True, color="#ff8000"
                ),
                "/uav/mavros/local_position/pose": BaseRendererPoseTopicSettings(
                    visible=True, type="axis"
                ),
                "/uav/mavros/setpoint_position/local": BaseRendererPoseTopicSettings(
                    visible=True, type="arrow", color="#00c8ff"
                ),
            },
        ),
    )


def debug_image() -> ImagePanel:
    """The bore debug image: detections, the estimate's LEDs, and the update's residuals."""
    return ImagePanel(
        title="Bore debug image",
        config=ImageConfig(image_mode=ImageModeConfig(image_topic="/uav/bore_ir/debug_image")),
    )


def plot(title: str, values: list[tuple[str, str]]) -> PlotPanel:
    """A time plot of message fields (Foxglove message path syntax)."""
    return PlotPanel(
        title=title,
        config=PlotConfig(
            paths=[
                PlotSeries(value=path, label=label, enabled=True, timestamp_method="receiveTime")
                for path, label in values
            ],
            show_legend=True,
        ),
    )


def layout() -> Layout:
    """3D map and debug image on top; residual and position plots and the log below."""
    return Layout(
        content=SplitContainer(
            direction="column",
            items=[
                SplitItem(
                    proportion=0.65,
                    content=SplitContainer(
                        direction="row",
                        items=[
                            SplitItem(proportion=0.5, content=three_d()),
                            SplitItem(proportion=0.5, content=debug_image()),
                        ],
                    ),
                ),
                SplitItem(
                    proportion=0.35,
                    content=SplitContainer(
                        direction="row",
                        items=[
                            SplitItem(
                                proportion=0.35,
                                content=plot(
                                    "Reprojection residual (px)",
                                    [
                                        (
                                            "/ugv/ugv_estimator/reprojection.rms_residual_px",
                                            "estimator update",
                                        ),
                                        (
                                            "/uav/beacon/observation.reprojection_rms_px",
                                            "detector PnP",
                                        ),
                                    ],
                                ),
                            ),
                            SplitItem(
                                proportion=0.35,
                                content=plot(
                                    "Position (m)",
                                    [
                                        ("/ugv/odom.pose.pose.position.x", "rover x"),
                                        ("/ugv/odom.pose.pose.position.y", "rover y"),
                                        (
                                            "/uav/mavros/local_position/pose.pose.position.x",
                                            "quad x",
                                        ),
                                        (
                                            "/uav/mavros/local_position/pose.pose.position.y",
                                            "quad y",
                                        ),
                                    ],
                                ),
                            ),
                            SplitItem(proportion=0.3, content=LogPanel(config=LogConfig())),
                        ],
                    ),
                ),
            ],
        )
    )


if __name__ == "__main__":
    sys.stdout.write(layout().to_json() + "\n")
