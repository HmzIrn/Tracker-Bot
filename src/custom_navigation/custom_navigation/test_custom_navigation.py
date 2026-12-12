"""Unit and closed-loop tests for custom_navigation and SDF map generation."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from custom_navigation.astar import AStarPlanner
from custom_navigation.bspline_smoother import PathSmootherCore
from custom_navigation.controllers import SmartPathControllerCore
from custom_navigation.grid_map import GridMap
from custom_navigation.pruner import WaypointPruner, has_line_of_sight


REPO_ROOT = Path(__file__).resolve().parents[3]
SIM_WORLD_PGM = REPO_ROOT / "maps" / "sim_world.pgm"


def _load_pgm(pgm_path: Path) -> np.ndarray:
    raw = pgm_path.read_bytes()
    header_end = 0
    lines = []
    idx = 0
    while len(lines) < 3:
        nl = raw.index(b"\n", idx)
        line = raw[idx:nl].decode("ascii").strip()
        if not line.startswith("#"):
            lines.append(line)
        idx = nl + 1
    header_end = idx
    w, h = [int(v) for v in lines[1].split()]
    img = np.frombuffer(raw[header_end : header_end + w * h], dtype=np.uint8).reshape((h, w))
    # Flip vertically to match nav2_map_server OccupancyGrid row 0 = origin_y
    flipped = np.flipud(img)
    occ = np.where(flipped == 0, 100, np.where(flipped == 205, -1, 0)).astype(np.int16)
    return occ


def test_sdf_map_matches_pillars_and_free_center():
    assert SIM_WORLD_PGM.exists(), f"Missing generated map {SIM_WORLD_PGM}"
    occ = _load_pgm(SIM_WORLD_PGM)
    gm = GridMap(occ, resolution=0.05, origin_x=-8.5, origin_y=-8.5, inflation_radius_m=0.30)

    # Robot spawn (0, 0) must be free
    r0, c0 = gm.world_to_grid(0.0, 0.0)
    assert gm.is_free(r0, c0)

    # Pillar NW at (-3.5, 3.5) and crate SE at (4.5, -4.0) must be occupied
    rp, cp = gm.world_to_grid(-3.5, 3.5)
    rc, cc = gm.world_to_grid(4.5, -4.0)
    assert not gm.is_free(rp, cp)
    assert not gm.is_free(rc, cc)


def test_astar_and_pruner_route_around_pillar():
    occ = np.zeros((100, 100), dtype=np.int16)
    # Place obstacle wall from y=-1..1 at x=0 (cols 48..52, rows 30..70)
    occ[30:70, 48:52] = 100
    gm = GridMap(occ, resolution=0.05, origin_x=-2.5, origin_y=-2.5, inflation_radius_m=0.20)

    planner = AStarPlanner()
    raw = planner.plan_world(gm, (-1.0, 0.0), (1.0, 0.0))
    assert raw is not None
    assert len(raw) > 10
    pruned = WaypointPruner.prune_world(gm, raw)
    assert 3 <= len(pruned) < len(raw)

    # Verify every segment of pruned path has clear line of sight
    for i in range(len(pruned) - 1):
        r0, c0 = gm.world_to_grid(*pruned[i])
        r1, c1 = gm.world_to_grid(*pruned[i + 1])
        assert has_line_of_sight(gm, r0, c0, r1, c1)


def test_smoother_stays_collision_free_on_sim_world():
    occ = _load_pgm(SIM_WORLD_PGM)
    gm = GridMap(occ, resolution=0.05, origin_x=-8.5, origin_y=-8.5, inflation_radius_m=0.28)
    planner = AStarPlanner()
    raw = planner.plan_world(gm, (0.0, 0.0), (-5.5, 5.5))
    assert raw is not None
    pruned = WaypointPruner.prune_world(gm, raw)
    smoothed = PathSmootherCore(num_points=140).smooth(pruned, grid_map=gm)
    assert len(smoothed) == 140
    for px, py, _ in smoothed:
        r, c = gm.world_to_grid(px, py)
        assert gm.is_free(r, c), f"Smoothed point ({px:.2f},{py:.2f}) hit inflated obstacle"


def _simulate_unicycle(mode: str, start: tuple, goal: tuple) -> float:
    occ = np.zeros((120, 120), dtype=np.int16)
    occ[48:72, 56:64] = 100  # small obstacle near center
    gm = GridMap(occ, resolution=0.05, origin_x=-3.0, origin_y=-3.0, inflation_radius_m=0.22)
    raw = AStarPlanner().plan_world(gm, (start[0], start[1]), goal)
    assert raw is not None
    pruned = WaypointPruner.prune_world(gm, raw)
    smoothed = PathSmootherCore(num_points=100).smooth(pruned, grid_map=gm)

    ctrl = SmartPathControllerCore(controller_mode=mode, goal_tolerance=0.15)
    ctrl.set_path(smoothed)
    x, y, yaw = start
    dt = 0.05
    status = "following"
    for _ in range(500):
        v, w, status = ctrl.compute_velocity(x, y, yaw, dt=dt)
        if status == "reached":
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
    assert status == "reached", f"{mode} did not reach goal (ended at {x:.2f},{y:.2f})"
    return math.hypot(goal[0] - x, goal[1] - y)


def test_closed_loop_controllers_reach_goal():
    err_hybrid = _simulate_unicycle("hybrid", (-1.5, -0.4, math.pi), (1.5, 0.5))
    err_mpc = _simulate_unicycle("mpc", (-1.5, -0.4, 0.0), (1.5, 0.5))
    assert err_hybrid <= 0.16
    assert err_mpc <= 0.16


def test_standoff_goal_stops_safely_in_front_of_human():
    occ = np.zeros((100, 100), dtype=np.int16)
    gm = GridMap(occ, resolution=0.05, origin_x=-2.5, origin_y=-2.5, inflation_radius_m=0.20)
    from custom_navigation.planner_node import compute_standoff_goal

    tx, ty = compute_standoff_goal(gm, (2.0, 0.0), (0.0, 0.0), standoff_m=0.75)
    assert math.isclose(tx, 0.75, abs_tol=0.08)
    assert math.isclose(ty, 0.0, abs_tol=0.08)


def test_map_validator_accepts_sim_world_and_rejects_broken_maps(tmp_path):
    from custom_navigation.map_validator import validate_map_yaml

    sim_yaml = REPO_ROOT / "maps" / "sim_world.yaml"
    res = validate_map_yaml(sim_yaml)
    assert res.ok, res.error
    assert math.isclose(res.resolution, 0.05)

    missing = validate_map_yaml(tmp_path / "does_not_exist.yaml")
    assert not missing.ok

    bad_img_yaml = tmp_path / "bad.yaml"
    bad_img_yaml.write_text("image: missing.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n", encoding="utf-8")
    res_bad = validate_map_yaml(bad_img_yaml)
    assert not res_bad.ok
    assert "missing.pgm" in res_bad.error


def test_localization_gate_state_machine():
    from custom_navigation.localization_gate import LocalizationGateCore, ReadinessSnapshot

    gate = LocalizationGateCore(nav_mode="localize", amcl_freshness_sec=3.0)

    state, ready, err, seed = gate.evaluate(ReadinessSnapshot(map_valid=False, map_error="bad yaml"))
    assert state == "failed" and not ready and not seed

    state, ready, err, seed = gate.evaluate(
        ReadinessSnapshot(map_valid=True, has_map=True, has_scan=True, has_odom=True, has_odom_tf=True)
    )
    assert state == "awaiting_initial_pose" and not ready and seed

    gate.initial_pose_sent = True
    state, ready, err, seed = gate.evaluate(
        ReadinessSnapshot(
            map_valid=True,
            has_map=True,
            has_scan=True,
            has_odom=True,
            has_odom_tf=True,
            has_map_odom_tf=True,
            amcl_age_sec=0.4,
        )
    )
    assert state == "localized" and ready and not seed and err == ""

    # Stale AMCL before initial localization -> awaiting_initial_pose
    gate_pre = LocalizationGateCore(nav_mode="localize", amcl_freshness_sec=3.0)
    gate_pre.initial_pose_sent = True
    state, ready, err, seed = gate_pre.evaluate(
        ReadinessSnapshot(
            map_valid=True,
            has_map=True,
            has_scan=True,
            has_odom=True,
            has_odom_tf=True,
            has_map_odom_tf=True,
            amcl_age_sec=5.5,
        )
    )
    assert state == "awaiting_initial_pose" and not ready and not seed and "stale" in err

    # Stationary after localization (e.g. waiting for Pi 3 UART) must stay localized without re-seeding
    state, ready, err, seed = gate.evaluate(
        ReadinessSnapshot(
            map_valid=True,
            has_map=True,
            has_scan=True,
            has_odom=True,
            has_odom_tf=True,
            has_map_odom_tf=True,
            amcl_age_sec=5.5,
        )
    )
    assert state == "localized" and ready and not seed and err == ""


def test_frontier_explorer_finds_reachable_clusters_and_respects_blacklist():
    from custom_navigation.frontier_explorer import find_frontier_candidates

    # 80x80 grid: center 30..50 is free (0), outer ring is unknown (-1)
    occ = np.full((80, 80), -1, dtype=np.int16)
    occ[30:50, 30:50] = 0
    gm = GridMap(occ, resolution=0.05, origin_x=-2.0, origin_y=-2.0, inflation_radius_m=0.15)

    cands = find_frontier_candidates(occ, gm, robot_xy=(0.0, 0.0), min_cluster_size=5)
    assert len(cands) >= 1
    first = cands[0]

    # Blacklisting the first frontier removes it from candidates
    bl = {gm.world_to_grid(first.wx, first.wy)}
    cands_after = find_frontier_candidates(occ, gm, robot_xy=(0.0, 0.0), min_cluster_size=5, blacklist=bl)
    assert all(math.hypot(c.wx - first.wx, c.wy - first.wy) > 0.25 for c in cands_after)

    # Fully explored map (no -1) returns zero frontiers
    occ_done = np.zeros((80, 80), dtype=np.int16)
    assert find_frontier_candidates(occ_done, gm, robot_xy=(0.0, 0.0), min_cluster_size=5) == []


def test_orchestrator_mode_selection(tmp_path):
    from custom_navigation.auto_map_orchestrator import choose_initial_mode

    sim_yaml = str(REPO_ROOT / "maps" / "sim_world.yaml")
    missing_yaml = str(tmp_path / "nonexistent.yaml")

    assert choose_initial_mode("localize_existing", sim_yaml)[0] == "localize"
    assert choose_initial_mode("localize_existing", missing_yaml)[0] == "failed"
    assert choose_initial_mode("create_map", sim_yaml)[0] == "slam"
    assert choose_initial_mode("auto", sim_yaml, auto_explore_first_run=True)[0] == "localize"
    assert choose_initial_mode("auto", missing_yaml, auto_explore_first_run=True)[0] == "slam"
    assert choose_initial_mode("auto", missing_yaml, auto_explore_first_run=False)[0] == "failed"


def test_pil_uart_roundtrip_with_persistent_pi_listener(tmp_path):
    import os
    import shutil
    import subprocess
    import sys
    import termios
    import tty

    from custom_navigation.pil_uart_client import PilUartClient, occupancy_grid_to_map_files

    pi_src_dir = (
        REPO_ROOT / "pi_worker"
        if (REPO_ROOT / "pi_worker" / "main.py").is_file()
        else REPO_ROOT.parent / "pi"
    )
    assert (pi_src_dir / "main.py").is_file(), f"Missing {pi_src_dir / 'main.py'}"

    pi_work = tmp_path / "pi_work"
    pi_work.mkdir()
    for fname in ("main.py", "map_loader.py", "path_finder.py", "path_smoother.py"):
        shutil.copy2(pi_src_dir / fname, pi_work / fname)

    occ = _load_pgm(SIM_WORLD_PGM)
    yaml_bytes, pgm_bytes = occupancy_grid_to_map_files(
        occ.ravel().tolist(),
        width=occ.shape[1],
        height=occ.shape[0],
        resolution=0.05,
        origin_x=-8.5,
        origin_y=-8.5,
        occupied_thresh=50,
    )

    master_fd, slave_fd = os.openpty()
    # Configure raw PTY mode so binary UARTP1 framing bytes are not mangled by line discipline
    for fd in (master_fd, slave_fd):
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[3] &= ~(termios.ECHO)
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    slave_path = os.ttyname(slave_fd)

    # Wrap master_fd as a serial-like stream for PilUartClient
    class PtySerial:
        def __init__(self, fd: int) -> None:
            self.fd = fd
            self.is_open = True

        def write(self, data: bytes) -> int:
            return os.write(self.fd, data)

        def read(self, n: int) -> bytes:
            import select
            r, _, _ = select.select([self.fd], [], [], 30.0)
            if not r:
                return b""
            return os.read(self.fd, n)

        def flush(self) -> None:
            pass

        def reset_input_buffer(self) -> None:
            pass

        def reset_output_buffer(self) -> None:
            pass

        def close(self) -> None:
            if self.is_open:
                self.is_open = False
                os.close(self.fd)

    proc = subprocess.Popen(
        [sys.executable, "-u", str(pi_work / "main.py"), "--uart-listen", "--uart-port", slave_path],
        cwd=str(pi_work),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        # Wait for pi/main.py to open the serial port and finish reset_input_buffer()
        assert proc.stdout is not None
        ready_line = proc.stdout.readline()
        assert "Listening" in ready_line, f"Pi listener failed to start: {ready_line}"

        out_extract = tmp_path / "laptop_out"
        client = PilUartClient(
            port="pty",
            output_dir=str(out_extract),
            timeout_sec=30.0,
            chunk_delay=0.0,
            cache_map=True,
        )
        client._serial = PtySerial(master_fd)

        # Request 1: sends map files + command, Pi runs A* + spline + plot, returns output.tar.gz
        res1 = client.plan_over_uart(yaml_bytes, pgm_bytes, (6.2, 6.0), (0.5, 0.5))
        assert res1.map_sent is True
        assert len(res1.waypoints_xy) >= 2
        assert len(res1.trajectory_xyyaw) == 200
        assert (out_extract / "output" / "astar_path.png").is_file()
        assert (out_extract / "output" / "trajectory.csv").is_file()

        # Request 2 on the SAME persistent Pi listener: skips re-sending unchanged map
        res2 = client.plan_over_uart(yaml_bytes, pgm_bytes, (2.0, 1.5), (0.0, 0.0))
        assert res2.map_sent is False
        assert len(res2.waypoints_xy) >= 2
        assert len(res2.trajectory_xyyaw) == 200

        # Feed Pi's returned trajectory directly into laptop controller
        ctrl = SmartPathControllerCore(controller_mode="hybrid", goal_tolerance=0.16)
        ctrl.set_path(res2.trajectory_xyyaw)
        x, y, yaw = 2.0, 1.5, 0.0
        dt = 0.05
        status = "following"
        for _ in range(600):
            v, w, status = ctrl.compute_velocity(x, y, yaw, dt=dt)
            if status == "reached":
                break
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
        assert status == "reached"
        assert math.hypot(x - 0.0, y - 0.0) <= 0.25
        client.close()
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        try:
            os.close(slave_fd)
        except OSError:
            pass
