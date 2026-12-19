"""Analytic, deterministic post-blast gas and temperature field (no Gazebo/ROS dependency).

Units:
  - CH4, CO, H2S, : ppm (parts per million by volume)
  - O2: %vol
  - Temperature: degC
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Sequence

import numpy as np


@dataclass(frozen=True)
class GasPocket:
    """Single Gaussian gas pocket on the tunnel floor."""

    species: str
    x_m: float
    y_m: float
    peak_ppm: float
    sigma_m: float


@dataclass(frozen=True)
class FieldSample:
    """True analytic field values at a 3D point and time."""

    ch4_ppm: float
    co_ppm: float
    h2s_ppm: float
    o2_pct: float
    temp_c: float
    h2_ppm: float = 0.0

    @property
    def ch4_pct_vol(self) -> float:
        """Return CH4 concentration in %vol (10,000 ppm = 1.0 %vol)."""
        return self.ch4_ppm / 10000.0


class GasField:
    """Analytic post-blast ('freshly opened shaft') gas field.

    Deterministic for a given (config, world_id, seed, free_floor_positions).
    Models:
      - Working-face source: high CO, low O2, elevated temperature, trace ,
        decaying exponentially with distance from the working face.
      - Seeded CH4 and H2S Gaussian pockets placed on free floor positions.
      - CH4 buoyancy: concentration scales strongly with height z toward ceiling.
      - Time-varying exponential ventilation decay toward ambient.
    """

    def __init__(
        self,
        config: Mapping[str, Any],
        world_id: str = "default",
        seed: int = 0,
        free_floor_positions: Sequence[tuple[float, float]] | None = None,
   ) -> None:
        self.world_id = world_id
        self.seed = int(seed)
        field_cfg = config["field"]
        self._ambient = field_cfg["ambient"]
        self._face_cfg = field_cfg["working_face"]
        self._pockets_cfg = field_cfg["pockets"]
        self._vent_tau_s = float(field_cfg["ventilation_tau_s"])

        worlds_cfg = field_cfg["worlds"]
        wcfg = worlds_cfg.get(world_id, worlds_cfg["default"])
        self.working_face_xy = (float(wcfg["working_face_xy"][0]), float(wcfg["working_face_xy"][1]))
        self.ventilated_end_xy = (float(wcfg["ventilated_end_xy"][0]), float(wcfg["ventilated_end_xy"][1]))
        self.ceiling_height_m = float(wcfg["ceiling_height_m"])
        self._bounds = [float(v) for v in wcfg["free_floor_bounds_xy"]]

        self.ch4_pockets: list[GasPocket] = []
        self.h2s_pockets: list[GasPocket] = []
        self._generate_pockets(free_floor_positions)

    def _generate_pockets(
        self,
        free_floor_positions: Sequence[tuple[float, float]] | None,
   ) -> None:
        rng = np.random.default_rng(self.seed)
        self.ch4_pockets = self._sample_species_pockets("ch4", self._pockets_cfg["ch4"], rng, free_floor_positions)
        self.h2s_pockets = self._sample_species_pockets("h2s", self._pockets_cfg["h2s"], rng, free_floor_positions)

    def _sample_species_pockets(
        self,
        species: str,
        pcfg: Mapping[str, Any],
        rng: np.random.Generator,
        free_floor_positions: Sequence[tuple[float, float]] | None,
   ) -> list[GasPocket]:
        count = int(pcfg["count"])
        pockets: list[GasPocket] = []
        if count <= 0:
            return pockets

        if free_floor_positions:
            n_avail = len(free_floor_positions)
            replace = count > n_avail
            indices = rng.choice(n_avail, size=count, replace=replace)
            coords = [free_floor_positions[int(i)] for i in indices]
        else:
            x_min, x_max, y_min, y_max = self._bounds
            xs = rng.uniform(x_min, x_max, size=count)
            ys = rng.uniform(y_min, y_max, size=count)
            coords = list(zip(xs.tolist(), ys.tolist()))

        for x_m, y_m in coords:
            peak = float(rng.uniform(float(pcfg["peak_ppm_min"]), float(pcfg["peak_ppm_max"])))
            sigma = float(rng.uniform(float(pcfg["sigma_m_min"]), float(pcfg["sigma_m_max"])))
            pockets.append(GasPocket(species=species, x_m=float(x_m), y_m=float(y_m), peak_ppm=peak, sigma_m=sigma))
        return pockets

    def ch4_buoyancy_factor(self, z_m: float) -> float:
        """Height-dependent buoyancy scaling for CH4 (weak near floor, strong near ceiling)."""
        ch4_cfg = self._pockets_cfg["ch4"]
        z_min_factor = float(ch4_cfg["buoyancy_z_min_factor"])
        exponent = float(ch4_cfg["buoyancy_exponent"])
        z_norm = min(max(float(z_m) / max(self.ceiling_height_m, 1e-6), 0.0), 1.0)
        return z_min_factor + (1.0 - z_min_factor) * (z_norm**exponent)

    def ventilation_decay(self, t_s: float) -> float:
        """Exponential ventilation decay factor in (0, 1]."""
        t_clamped = max(0.0, float(t_s))
        if self._vent_tau_s <= 0.0:
            return 1.0
        return math.exp(-t_clamped / self._vent_tau_s)

    def sample(self, x_m: float, y_m: float, z_m: float, t_s: float = 0.0) -> FieldSample:
        """Evaluate all field quantities at (x_m, y_m, z_m) and time t_s (seconds)."""
        x = float(x_m)
        y = float(y_m)
        z = float(z_m)
        decay = self.ventilation_decay(t_s)

        d_face = math.hypot(x - self.working_face_xy[0], y - self.working_face_xy[1])

        co_ppm = float(self._ambient["co_ppm"]) + decay * float(self._face_cfg["co_peak_ppm"]) * math.exp(
            -d_face / float(self._face_cfg["co_decay_length_m"])
       )
        h2_ppm = float(self._ambient["h2_ppm"]) + decay * float(self._face_cfg["h2_peak_ppm"]) * math.exp(
            -d_face / float(self._face_cfg["h2_decay_length_m"])
       )
        o2_deficit = decay * float(self._face_cfg["o2_deficit_peak_pct"]) * math.exp(
            -d_face / float(self._face_cfg["o2_decay_length_m"])
       )
        o2_pct = min(max(float(self._ambient["o2_pct"]) - o2_deficit, 0.0), 25.0)

        temp_c = float(self._ambient["temp_c"]) + decay * float(self._face_cfg["temp_rise_face_c"]) * math.exp(
            -d_face / float(self._face_cfg["temp_decay_length_m"])
       )

        buoy = self.ch4_buoyancy_factor(z)
        ch4_excess = 0.0
        for p in self.ch4_pockets:
            r2 = (x - p.x_m) ** 2 + (y - p.y_m) ** 2
            ch4_excess += p.peak_ppm * math.exp(-0.5 * r2 / (p.sigma_m**2))
        ch4_ppm = float(self._ambient["ch4_ppm"]) + decay * buoy * ch4_excess

        h2s_excess = 0.0
        for p in self.h2s_pockets:
            r2 = (x - p.x_m) ** 2 + (y - p.y_m) ** 2
            h2s_excess += p.peak_ppm * math.exp(-0.5 * r2 / (p.sigma_m**2))
        h2s_ppm = float(self._ambient["h2s_ppm"]) + decay * h2s_excess

        return FieldSample(
            ch4_ppm=ch4_ppm,
            co_ppm=co_ppm,
            h2s_ppm=h2s_ppm,
            o2_pct=o2_pct,
            temp_c=temp_c,
            h2_ppm=h2_ppm,
       )
