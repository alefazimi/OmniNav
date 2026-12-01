#!/usr/bin/env python3
"""Generate the OmniNav Rerun viewer layout (.rbl)."""
import argparse

import rerun.blueprint as rrb


def obstacle(cam: str) -> rrb.Spatial2DView:
    """Show one camera's masked, distance-colored obstacle view."""
    return rrb.Spatial2DView(name=f"obstacle {cam}", origin=f"/obstacle_view/{cam}")


def projection_map() -> rrb.Spatial2DView:
    """Per-camera projected obstacle scan points + robot outline -- the
    camera-to-world projection, before mapping."""
    return rrb.Spatial2DView(
        name="projection (scan points)",
        origin="/",
        contents=["+ /perception/scan_pts/**", "+ /map/robot_marker"],
    )


def occupancy_map() -> rrb.Spatial2DView:
    """Show occupancy, camera coverage, robot footprint and active barriers in world coordinates."""
    return rrb.Spatial2DView(
        name="occupancy + FOV + CBF",
        origin="/",
        contents=[
            "+ /map/snapshot_pts",
            "+ /map/robot_marker",
            "+ /perception/fov/**",
            "+ /cbf/world/**",
        ],
    )


def cbf_velocity_view() -> rrb.Spatial2DView:
    """Plot constraints and desired/safe body velocities in m/s: forward right, body-left up."""
    return rrb.Spatial2DView(
        name="CBF velocity space (body, m/s)",
        origin="/cbf/vel",
        visual_bounds=rrb.VisualBounds2D(x_range=[-0.8, 0.8], y_range=[-0.8, 0.8]),
    )


def control_plot() -> rrb.TimeSeriesView:
    """The control/ signals (h_min, intervention, u_des vs u_safe, mode)."""
    return rrb.TimeSeriesView(name="control", origin="/control")


def build() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Vertical(
            # top row: forward-facing cameras, left -> front -> right
            rrb.Horizontal(
                obstacle("left"), obstacle("front"), obstacle("right"),
                name="forward cameras",
            ),
            # middle row: the "how the CBF works" pair -- occupancy map with
            # the world-frame CBF overlay, beside the velocity-space panel.
            rrb.Horizontal(
                occupancy_map(), cbf_velocity_view(),
                column_shares=[1, 1],
                name="CBF: world + velocity space",
            ),
            # bottom row: projection scan map, rear cam, control plot
            rrb.Horizontal(
                projection_map(), obstacle("back"), control_plot(),
                column_shares=[2, 1, 2],
                name="scan + rear + control",
            ),
            row_shares=[1, 2, 1],  # the CBF pair gets the height
        ),
        collapse_panels=False,
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="tools/omninav.rbl", help="output .rbl path")
    ap.add_argument("--app-id", default="omninav",
                    help="must match the recording's application id")
    args = ap.parse_args()
    build().save(args.app_id, args.out)
    print(f"wrote {args.out}  (app_id={args.app_id})")


if __name__ == "__main__":
    main()
