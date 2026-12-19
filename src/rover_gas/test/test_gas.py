"""Unit and smoke tests for  gas simulation (no Gazebo required).

Run with:
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest src/rover_gas/test/test_gas.py -v
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
import sys

import numpy as np
import pytest

_REPO_ROOT = Path(__file__).resolve().parents[3]
_PKG_SRC = _REPO_ROOT / "src" / "rover_gas"
_TOOLS_DIR = _REPO_ROOT / "tools"
for _p in (_PKG_SRC, _TOOLS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from rover_gas.alarms import AlarmEvaluator, load_gas_config
from rover_gas.field import GasField
from rover_gas.sensors import AO03Sensor, MCP9808Sensor, MQ4Sensor, MQ7Sensor, MQ136Sensor, SensorSuite
import score_gas

CONFIG_PATH = _REPO_ROOT / "config" / "gas.yaml"


@pytest.fixture(scope="module")
def gas_cfg():
    return load_gas_config(CONFIG_PATH)


def test_mq7_heater_cycle_latching(gas_cfg):
    """MQ-7 in cycled mode runs 60 s @ 5 V then 90 s @ 1.4 V; valid latches at end of 90 s."""
    scfg = dict(gas_cfg["sensors"]["mq7"])
    scfg["mq7_mode"] = "cycled"
    scfg["noise_v_std"] = 0.0
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}
    sensor = MQ7Sensor(scfg, defaults, seed=7, prewarmed=True, dropout_prob=0.0)

    valid_times = []
    high_v_seen = False
    low_v_seen = False

    for step_idx in range(1, 305):
        reading = sensor.step(1.0, co_ppm=150.0)
        if step_idx < 60:
            assert sensor.heater_voltage_v == pytest.approx(5.0)
            high_v_seen = True
            assert not reading.valid
            assert reading.reason == "heater_high_5v"
        elif 61 <= step_idx <= 149:
            assert sensor.heater_voltage_v == pytest.approx(1.4)
            low_v_seen = True
            assert not reading.valid
            assert reading.reason == "heater_low_1_4v_unlatched"
        if reading.valid:
            valid_times.append(step_idx)
            assert reading.reason == "latched"
            assert reading.est_value == pytest.approx(150.0, rel=0.05)

    assert high_v_seen and low_v_seen
    assert valid_times == [150, 300]


def test_mq7_constant_5v_default_and_cross_sensitivity(gas_cfg):
    """Default MQ-7 mode is constant_5v: continuous valid readings, slower settling, CH4//alcohol cross-sensitivity."""
    scfg = dict(gas_cfg["sensors"]["mq7"])
    assert scfg["mq7_mode"] == "constant_5v"
    scfg["noise_v_std"] = 0.0
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}
    sensor = MQ7Sensor(scfg, defaults, seed=11, prewarmed=True, dropout_prob=0.0)

    # Continuous valid readings at constant 5 V with no heater-cycle invalid flags
    for _ in range(40):
        r = sensor.step(0.5, co_ppm=100.0)
        assert sensor.heater_voltage_v == pytest.approx(5.0)
        assert r.valid
        assert r.reason == "ok_constant_5v"

    # Cross-sensitivity to CH4, , and alcohol in constant_5v mode (0 ppm CO)
    s_cross = MQ7Sensor(scfg, defaults, seed=12, prewarmed=True, dropout_prob=0.0)
    for _ in range(200):
        r_cross = s_cross.step(0.5, co_ppm=0.0, ch4_ppm=5000.0, h2_ppm=20.0, alcohol_ppm=10.0)
    expected_equiv = (
        float(scfg["constant_5v_ch4_cross_sensitivity"]) * 5000.0
        + float(scfg["constant_5v_h2_cross_sensitivity"]) * 20.0
        + float(scfg["constant_5v_alcohol_cross_sensitivity"]) * 10.0
   )
    assert r_cross.valid
    assert r_cross.est_value == pytest.approx(expected_equiv, rel=0.05)

    # Slower recovery settling in constant_5v than cycled recovery_t90_s
    assert float(scfg["constant_5v_recovery_t90_s"]) > float(scfg["recovery_t90_s"])


def test_mq4_t90_lag_recovery_and_h2_cross(gas_cfg):
    """MQ-4 reaches ~90% of step after T90=10 s, recovers slower (30 s), and responds to ."""
    scfg = dict(gas_cfg["sensors"]["mq4"])
    scfg["noise_v_std"] = 0.0
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}
    sensor = MQ4Sensor(scfg, defaults, seed=1, prewarmed=True, dropout_prob=0.0)

    # Step to 5000 ppm for 10.0 s at dt=0.25 s
    for _ in range(40):
        r = sensor.step(0.25, ch4_ppm=5000.0, h2_ppm=0.0)
    assert r.valid
    assert r.raw_unit == "V"
    assert sensor.state_ppm / 5000.0 == pytest.approx(0.90, abs=0.02)

    # Drop back to 0 ppm for 10.0 s: recovery T90 is 30 s, so should still be > 40% of peak
    peak = sensor.state_ppm
    for _ in range(40):
        sensor.step(0.25, ch4_ppm=0.0, h2_ppm=0.0)
    assert sensor.state_ppm > 0.40 * peak

    #  cross-sensitivity
    s_cross = MQ4Sensor(scfg, defaults, seed=2, prewarmed=True, dropout_prob=0.0)
    for _ in range(200):
        r_cross = s_cross.step(0.25, ch4_ppm=0.0, h2_ppm=1000.0)
    assert r_cross.est_value > 300.0


def test_mq136_slow_recovery_after_high_conc_and_co_cross(gas_cfg):
    """MQ-136 recovers slower after high H2S exposure and has CO cross-sensitivity."""
    scfg = dict(gas_cfg["sensors"]["mq136"])
    scfg["noise_v_std"] = 0.0
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}

    low_exp = MQ136Sensor(scfg, defaults, seed=1, prewarmed=True, dropout_prob=0.0)
    high_exp = MQ136Sensor(scfg, defaults, seed=1, prewarmed=True, dropout_prob=0.0)

    # Stabilize low at 10 ppm, high at 40 ppm (above high_conc_ppm=20)
    for _ in range(200):
        low_exp.step(0.25, h2s_ppm=10.0)
        high_exp.step(0.25, h2s_ppm=40.0)
    low_peak = low_exp.state_ppm
    high_peak = high_exp.state_ppm
    assert high_exp.slow_recovery_active

    # Recover for 20 s: high exposure retains a larger fraction of its peak
    for _ in range(80):
        low_exp.step(0.25, h2s_ppm=0.0)
        high_exp.step(0.25, h2s_ppm=0.0)
    assert (high_exp.state_ppm / high_peak) > (low_exp.state_ppm / low_peak) + 0.15

    # CO cross-sensitivity
    cross = MQ136Sensor(scfg, defaults, seed=3, prewarmed=True, dropout_prob=0.0)
    for _ in range(200):
        r = cross.step(0.25, h2s_ppm=0.0, co_ppm=500.0)
    assert r.est_value > 8.0


def test_ao03_o2_electrochemical_units_and_lag(gas_cfg):
    """AO-03 outputs mA and follows T90=15 s first-order lag."""
    scfg = dict(gas_cfg["sensors"]["ao03"])
    scfg["noise_ma_std"] = 0.0
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}
    sensor = AO03Sensor(scfg, defaults, seed=4, prewarmed=True, dropout_prob=0.0, initial_o2_pct=20.9)

    for _ in range(60):  # 15.0 s at 0.25 s
        r = sensor.step(0.25, o2_pct=15.9)
    assert r.valid
    assert r.raw_unit == "mA"
    # Dropped 90% of the 5.0 %vol step -> ~16.4 %vol
    assert r.est_value == pytest.approx(20.9 - 0.9 * 5.0, abs=0.1)


def test_mcp9808_quantisation_and_conversion_period(gas_cfg):
    """MCP9808 outputs exact 0.0625 degC multiples, updates every 250 ms, with ~0.25 degC noise."""
    scfg = dict(gas_cfg["sensors"]["mcp9808"])
    defaults = {"dropout_prob": 0.0, "prewarmed": True, "supply_v": 5.0}
    sensor = MCP9808Sensor(scfg, defaults, seed=42, prewarmed=True, dropout_prob=0.0, initial_temp_c=25.0)

    # Sub-250 ms steps must hold constant between conversions
    r0 = sensor.step(0.25, temp_c=25.0)
    held = [sensor.step(0.05, temp_c=35.0).raw_value for _ in range(4)]  # 200 ms elapsed
    assert all(v == r0.raw_value for v in held)

    # Check 12-bit quantisation and noise stddev over 400 conversions at constant temp
    samples = []
    for _ in range(400):
        r = sensor.step(0.25, temp_c=25.0)
        assert r.raw_unit == "degC"
        q_steps = r.raw_value / 0.0625
        assert abs(q_steps - round(q_steps)) < 1e-9
        samples.append(r.raw_value)
    std = float(np.std(samples[40:]))  # skip brief initial transient
    assert 0.18 < std < 0.33


def test_ch4_height_dependence_and_ventilation_decay(gas_cfg):
    """CH4 is buoyant (strong near ceiling, weak at 0.2 m) and field decays with ventilation tau."""
    field = GasField(gas_cfg, world_id="mine_combined", seed=123)
    assert len(field.ch4_pockets) >= 1
    p = field.ch4_pockets[0]

    low_z = field.sample(p.x_m, p.y_m, z_m=0.2, t_s=0.0)
    mid_z = field.sample(p.x_m, p.y_m, z_m=1.1, t_s=0.0)
    high_z = field.sample(p.x_m, p.y_m, z_m=2.0, t_s=0.0)

    assert high_z.ch4_ppm > mid_z.ch4_ppm > low_z.ch4_ppm
    assert high_z.ch4_ppm > 4.0 * low_z.ch4_ppm

    # Working face has high CO, low O2, elevated temp compared to ventilated entrance
    fx, fy = field.working_face_xy
    vx, vy = field.ventilated_end_xy
    face_t0 = field.sample(fx, fy, 0.2, t_s=0.0)
    vent_t0 = field.sample(vx, vy, 0.2, t_s=0.0)
    assert face_t0.co_ppm > vent_t0.co_ppm + 100.0
    assert face_t0.o2_pct < vent_t0.o2_pct - 2.0
    assert face_t0.temp_c > vent_t0.temp_c + 3.0

    # Time-varying ventilation decay
    face_later = field.sample(fx, fy, 0.2, t_s=600.0)
    assert face_later.co_ppm < face_t0.co_ppm
    assert face_later.o2_pct > face_t0.o2_pct


def test_seed_determinism(gas_cfg):
    """Same seed produces bit-identical field and sensor trajectories; different seed differs."""
    f1 = GasField(gas_cfg, world_id="zigzag", seed=99)
    f2 = GasField(gas_cfg, world_id="zigzag", seed=99)
    f3 = GasField(gas_cfg, world_id="zigzag", seed=100)
    assert f1.ch4_pockets == f2.ch4_pockets
    assert f1.h2s_pockets == f2.h2s_pockets
    assert f1.ch4_pockets != f3.ch4_pockets

    s1 = SensorSuite(gas_cfg, seed=99, prewarmed=True)
    s2 = SensorSuite(gas_cfg, seed=99, prewarmed=True)
    for i in range(40):
        samp = f1.sample(5.0 + 0.3 * i, 0.1, 1.0, t_s=i * 0.25)
        r1 = s1.step(0.25, samp)
        r2 = s2.step(0.25, samp)
        for k in r1:
            assert r1[k].valid == r2[k].valid
            if math.isnan(r1[k].raw_value):
                assert math.isnan(r2[k].raw_value)
            else:
                assert r1[k].raw_value == r2[k].raw_value


def test_alarm_profiles_niosh_osha_and_dgms_cmr(gas_cfg):
    """Both NIOSH_OSHA and DGMS_CMR profiles enforce configured screening-flag thresholds."""
    niosh = AlarmEvaluator(gas_cfg, profile="NIOSH_OSHA")
    assert niosh.evaluate(ch4_ppm=4000, co_ppm=20, h2s_ppm=5, o2_pct=20.9).max_level == 0
    assert niosh.evaluate(co_ppm=35.0, o2_pct=20.9).per_gas["co"].level == 1
    assert niosh.evaluate(co_ppm=50.0, o2_pct=20.9).per_gas["co"].level == 2
    assert niosh.evaluate(co_ppm=200.0, o2_pct=20.9).per_gas["co"].level == 3
    assert niosh.evaluate(h2s_ppm=10.0, o2_pct=20.9).per_gas["h2s"].level == 1
    assert niosh.evaluate(h2s_ppm=20.0, o2_pct=20.9).per_gas["h2s"].level == 2
    assert niosh.evaluate(ch4_ppm=5000.0, o2_pct=20.9).per_gas["ch4"].level == 1   # 0.5 %vol = 10 %LEL
    assert niosh.evaluate(ch4_ppm=12500.0, o2_pct=20.9).per_gas["ch4"].level == 2  # 1.25 %vol = 25 %LEL
    assert niosh.evaluate(o2_pct=19.4).per_gas["o2"].level == 2
    assert niosh.evaluate(o2_pct=23.6).per_gas["o2"].level == 2

    dgms = AlarmEvaluator(gas_cfg, profile="DGMS_CMR")
    assert dgms.evaluate(ch4_ppm=7500.0, o2_pct=20.9).per_gas["ch4"].level == 1
    assert dgms.evaluate(ch4_ppm=10000.0, o2_pct=20.9).per_gas["ch4"].level == 2
    assert dgms.evaluate(ch4_ppm=12500.0, o2_pct=20.9).per_gas["ch4"].level == 3
    assert dgms.evaluate(ch4_ppm=20000.0, o2_pct=20.9).per_gas["ch4"].level == 4
    assert dgms.evaluate(co_ppm=20.0, o2_pct=20.9).per_gas["co"].level == 1
    assert dgms.evaluate(co_ppm=50.0, o2_pct=20.9).per_gas["co"].level == 2
    assert dgms.evaluate(h2s_ppm=7.0, o2_pct=20.9).per_gas["h2s"].level == 1
    assert dgms.evaluate(h2s_ppm=10.0, o2_pct=20.9).per_gas["h2s"].level == 2
    assert dgms.evaluate(o2_pct=19.2).per_gas["o2"].level == 0
    assert dgms.evaluate(o2_pct=18.9).per_gas["o2"].level == 2

    # Invalid readings do not raise flags
    inv = niosh.evaluate(co_ppm=500.0, o2_pct=15.0, validity={"co": False, "o2": False})
    assert not inv.per_gas["co"].valid and inv.per_gas["co"].level == 0
    assert not inv.per_gas["o2"].valid and inv.per_gas["o2"].level == 0
    payload_str = inv.to_json().lower()
    assert "screening_flags" in payload_str
    assert "mg/m3" not in payload_str


def test_scoring_on_synthetic_data(gas_cfg, tmp_path):
    """tools/score_gas.py computes all metrics, emits caveat, and writes per-gas heatmap PNGs."""
    csv_paths = score_gas.generate_synthetic_logs(
        gas_cfg,
        tmp_path / "csv",
        seeds=[0, 1],
        world_id="mine_combined",
        profile="NIOSH_OSHA",
        duration_s=180.0,
        dt_s=0.5,
        prewarmed=True,
   )
    assert len(csv_paths) == 2

    metrics, heatmap_pts, temp_uptime, profile_name = score_gas.score_logs(csv_paths, gas_cfg, profile="NIOSH_OSHA")
    assert profile_name == "NIOSH_OSHA"
    assert 0.90 <= temp_uptime <= 1.0
    by_species = {m.species: m for m in metrics}
    assert set(by_species.keys()) == {"ch4", "co", "h2s", "o2"}
    # O2 near working face should trigger true alarms and be detected with high recall
    assert by_species["o2"].tp > 0
    assert by_species["o2"].recall is not None and by_species["o2"].recall > 0.5
    assert by_species["o2"].mean_latency_s is not None
    # MQ-7 default constant_5v mode gives continuous readings (high uptime, only dropout)
    assert by_species["co"].uptime_frac > 0.90

    md = score_gas.format_markdown_table(metrics, temp_uptime, profile_name, len(csv_paths))
    assert score_gas.CAVEAT_LINE in md
    assert "| Sensor | Precision | Recall | F1 |" in md

    pngs = score_gas.render_heatmaps(heatmap_pts, tmp_path / "heatmaps", profile_name)
    assert len(pngs) == 4
    for p in pngs:
        assert p.exists() and p.stat().st_size > 1000


def test_gas_sim_node_smoke_with_fake_tf(tmp_path):
    """Smoke test GasSimNode with fake TF: verifies map->base_link grid placement and CSV logging."""
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from rover_gas.gas_sim_node import GasSimNode

    def _make_tf(tx: float, ty: float, tz: float) -> TransformStamped:
        tf = TransformStamped()
        tf.transform.translation.x = tx
        tf.transform.translation.y = ty
        tf.transform.translation.z = tz
        tf.transform.rotation.w = 1.0
        return tf

    # Deliberately offset map->base_link (1.0, 2.0) from GT pose (24.0, 0.0) to prove maps use TF, not GT
    fake_tfs = {
        ("base_link", "gas_cluster_link"): _make_tf(0.10, 0.0, 0.20),
        ("base_link", "temp_link"): _make_tf(-0.15, 0.0, 0.15),
        ("map", "base_link"): _make_tf(1.0, 2.0, 0.0),
    }

    csv_out = tmp_path / "node_smoke.csv"
    rclpy.init()
    node = None
    try:
        node = GasSimNode(
            config_path=str(CONFIG_PATH),
            tf_lookup_fn=lambda target, src: fake_tfs.get((target, src)),
       )
        # Override parameters for fast smoke test
        node.sensors = SensorSuite(node.cfg, seed=0, prewarmed=True, dropout_prob=0.0)
        node._csv_fh.close()
        node._csv_path = csv_out
        node._csv_fh = csv_out.open("w", newline="", encoding="utf-8")
        node._csv_writer = csv.DictWriter(node._csv_fh, fieldnames=score_gas.CSV_COLUMNS)
        node._csv_writer.writeheader()

        gt = PoseStamped()
        gt.header.frame_id = "map"
        gt.pose.position.x = 24.0
        gt.pose.position.y = 0.0
        gt.pose.position.z = 0.0
        gt.pose.orientation.w = 1.0
        node._on_gt_pose(gt)

        payload = None
        for i in range(10):
            payload = node.step_once(100.0 + i * 0.25)
        node.publish_maps()

        assert payload is not None
        assert payload["sim_only"] is True
        assert payload["terminology"] == "screening_flags"

        # Verify grid cell at estimated TF (1.0, 2.0) was updated, while GT cell (24.0, 0.0) stayed unknown (-1)
        o2_grid = node._grids["o2"]
        gx_est = int(math.floor((1.0 - o2_grid.origin_x_m) / o2_grid.resolution_m))
        gy_est = int(math.floor((2.0 - o2_grid.origin_y_m) / o2_grid.resolution_m))
        gx_gt = int(math.floor((24.0 - o2_grid.origin_x_m) / o2_grid.resolution_m))
        gy_gt = int(math.floor((0.0 - o2_grid.origin_y_m) / o2_grid.resolution_m))
        assert int(o2_grid.data[gy_est, gx_est]) >= 0
        assert int(o2_grid.data[gy_gt, gx_gt]) == -1

        node._csv_fh.flush()
        with csv_out.open("r", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        assert len(rows) == 10
        assert float(rows[0]["z_gas_true"]) == pytest.approx(0.20)
        assert float(rows[0]["z_temp_true"]) == pytest.approx(0.15)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
