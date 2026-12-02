"""Persist complete action-node trajectories without opening GUI windows."""

import json
import re
from datetime import datetime
from pathlib import Path
from uuid import uuid4

import numpy as np


def save_task_trajectory(task_log, target_position, scene, output_dir):
    """Save a unique per-run snapshot, PNG overview and offline interactive HTML.

    Positions and target use map coordinates (AirSim position * [1, -1, -1]).
    Repeated positions are retained, including in-place rotation steps.
    """
    positions = np.asarray(task_log["position"], dtype=float)
    target = np.asarray(target_position, dtype=float)
    if positions.ndim != 2 or positions.shape[1] != 3 or not len(positions):
        raise ValueError("Trajectory must contain at least one XYZ position")
    if target.shape != (3,) or not np.isfinite(positions).all() or not np.isfinite(target).all():
        raise ValueError("Trajectory and target must contain finite XYZ coordinates")

    mission = re.sub(r"[^A-Za-z0-9_-]", "_", str(task_log["mission_id"]))
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder = Path(output_dir) / "trajectories" / f"task_{mission}_{stamp}_{uuid4().hex[:8]}"
    folder.mkdir(parents=True, exist_ok=False)
    snapshot = dict(task_log)
    snapshot.update(
        target_position_map=target.tolist(),
        scene_bounds=scene,
        coordinate_system="map = AirSim position * [1, -1, -1]; units: metres",
        sampling="Initial position and every completed action; not continuous telemetry",
    )
    json_path = folder / "trajectory.json"
    json_path.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2), encoding="utf-8")
    artifacts = {"data": str(json_path.resolve()), "errors": []}

    # Keep the data and other format even if one renderer fails.
    for name, renderer in (("png", _save_overview), ("html", _save_interactive)):
        path = folder / f"trajectory.{name}"
        try:
            renderer(positions, target, task_log, path)
            artifacts[name] = str(path.resolve())
        except Exception as exc:
            artifacts["errors"].append(f"{name}: {exc}")
    (folder / "artifacts.json").write_text(
        json.dumps(artifacts, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return artifacts


def _title(log):
    status = "SUCCESS" if log.get("if_success") else "FAILURE"
    mode = "PROFILE" if log.get("profile_mode") else "EXPERIMENT"
    return (
        f"Task {log['mission_id']} | Scene {log.get('scene_id', '?')} | {mode} | {status}\n"
        f"Actions: {log.get('steps', len(log['position']) - 1)} | "
        f"End: {log.get('termination_reason', 'unknown')}"
    )


def _save_overview(points, target, log, path):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator

    fig = Figure(figsize=(15, 9), constrained_layout=True)
    FigureCanvasAgg(fig)
    try:
        grid = fig.add_gridspec(2, 2)
        spatial = fig.add_subplot(grid[:, 0], projection="3d")
        top = fig.add_subplot(grid[0, 1])
        height = fig.add_subplot(grid[1, 1])
        steps = np.arange(len(points))
        fig.suptitle(_title(log), fontsize=14)
        for ax, dims in ((spatial, 3), (top, 2)):
            xyz = [points[:, i] for i in range(dims)]
            ax.plot(*xyz, color="#2563eb", linewidth=1.6, alpha=0.75)
            ax.scatter(*xyz, c=steps, cmap="viridis", s=22)
            for point, label, marker, color in (
                (points[0], "Start", "o", "#16a34a"),
                (points[-1], "End", "X", "#dc2626"),
                (target, "Target", "*", "#f59e0b"),
            ):
                ax.scatter(*point[:dims], label=label, marker=marker, color=color, s=110)
            ax.set_xlabel("Map X (m)")
            ax.set_ylabel("Map Y (m)")
            ax.legend(loc="best")
        spatial.set_zlabel("Map Z (m)")
        spatial.set_title("3D action-node trajectory")
        extent = np.ptp(np.vstack([points, target]), axis=0)
        spatial.set_box_aspect(np.maximum(extent, max(float(extent.max()), 1.0) * 0.4))
        for axis in (spatial.xaxis, spatial.yaxis, spatial.zaxis):
            axis.set_major_locator(MaxNLocator(nbins=4))
        top.set_title("Top view / movement arrows / node numbers")
        top.set_aspect("equal", adjustable="datalim")
        top.grid(alpha=0.25)
        if len(points) > 1:
            delta = np.diff(points, axis=0)
            top.quiver(points[:-1, 0], points[:-1, 1], delta[:, 0], delta[:, 1],
                       angles="xy", scale_units="xy", scale=1, width=0.004, alpha=0.5)
        labels_by_xy = {}
        for i, point in enumerate(points):
            labels_by_xy.setdefault(tuple(point[:2]), []).append(str(i))
        for xy, labels in labels_by_xy.items():
            top.annotate(",".join(labels), xy, xytext=(4, 4), textcoords="offset points", fontsize=7)
        height.plot(steps, points[:, 2], "o-", markersize=3, color="#2563eb", label="Drone Z")
        height.axhline(target[2], color="#f59e0b", linestyle="--", label="Target Z")
        height.set(xlabel="Completed actions (0 = start)", ylabel="Map Z (m)", title="Height at every action node")
        height.grid(alpha=0.25)
        height.legend()
        fig.savefig(path, dpi=160)
    finally:
        fig.clear()


def _save_interactive(points, target, log, path):
    import plotly.graph_objects as go

    actions = log.get("action_history", [])
    orientations = log.get("orientation", [])
    details = []
    for i in range(len(points)):
        action = "Start" if i == 0 else str(actions[i - 1]) if i <= len(actions) else "Unknown"
        yaw = str(orientations[i][2]) if i < len(orientations) else "Unknown"
        details.append([i, action, yaw])
    fig = go.Figure(go.Scatter3d(
        x=points[:, 0], y=points[:, 1], z=points[:, 2], mode="lines+markers",
        name="Complete trajectory", line=dict(color="#2563eb", width=5),
        marker=dict(size=4, color=list(range(len(points))), colorscale="Viridis",
                    colorbar=dict(title="Action node")),
        customdata=details,
        hovertemplate="Node %{customdata[0]}<br>Action: %{customdata[1]}<br>Yaw: %{customdata[2]} deg"
                      "<br>X: %{x:.2f}<br>Y: %{y:.2f}<br>Z: %{z:.2f}<extra></extra>",
    ))
    for point, name, color in ((points[0], "Start", "green"),
                               (points[-1], "End", "red"), (target, "Target", "orange")):
        fig.add_trace(go.Scatter3d(x=[point[0]], y=[point[1]], z=[point[2]],
                                  mode="markers", name=name, marker=dict(size=8, color=color)))
    fig.update_layout(title=dict(text=_title(log).replace("\n", "<br>")),
                      scene=dict(xaxis_title="Map X (m)", yaxis_title="Map Y (m)",
                                 zaxis_title="Map Z (m)", aspectmode="data"),
                      margin=dict(l=20, r=20, b=20, t=100))
    fig.write_html(str(path), include_plotlyjs=True, full_html=True, auto_open=False)
