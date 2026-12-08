"""Read a TYDEX parameter section and keep all 17 ORVD fields, including units."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile


FIELDS = {
    "ovalldia": ("free_radius_meters", 1.2, "m"),
    "fkrr": ("effective_radius_coefficient", 0.98, "-"),
    "cz": ("vertical_stiffness_newtons_per_meter", 850000, "N/m"),
    "dz": ("vertical_damping_newton_seconds_per_meter", 4200, "Ns/m"),
    "crr": ("rolling_resistance_coefficient", 0.015, "-"),
    "nomwidth": ("nominal_width_meters", 0.25, "m"),
    "inflpres": ("inflation_pressure_kilopascals", 480, "kPa"),
    "cy": ("lateral_stiffness_newtons_per_meter", 160000, "N/m"),
    "F_z0": ("nominal_load_newtons", 41000, "N"),
    "mu_0": ("nominal_friction", 0.8, "-"),
    "C_sigx0": ("longitudinal_slip_stiffness_newtons", 200000, "N"),
    "C_sigy0": ("lateral_slip_stiffness_newtons", 180000, "N"),
    "sig_sly": ("sliding_slip", 0.4, "-"),
    "F_sly": ("sliding_force_newtons", 32000, "N"),
    "F_infy": ("asymptotic_force_newtons", 18000, "N"),
    "dC_sigy0": ("lateral_stiffness_load_slope", 6.2, "-"),
}

with tempfile.TemporaryDirectory(dir=sys.argv[2]) as directory:
    source, output = (Path(directory) / name for name in ("tyre.tdx", "parameters.json"))
    rows = [f"{key}  Test parameter  {unit}  {value}" for key, (_, value, unit) in FIELDS.items()]
    source.write_text("\n".join(["**HEADER", "**MODELPARAMETERS 16", "! Parameter rows",
                                 *rows, "**MODELEND", "**END", ""]), encoding="ascii")
    subprocess.run([sys.argv[1], source, "0.31", output], check=True)
    expected = {name: value for name, value, _ in FIELDS.values()}
    expected.update(free_radius_meters=0.6, relaxation_length_meters=0.31)
    actual = json.loads(output.read_text())
    if actual != expected:
        raise AssertionError(f"{actual} != {expected}")

    source.write_text(source.read_text().replace(
        "ovalldia  Test parameter  m ", "ovalldia  Test parameter  mm "))
    refusal = subprocess.run([sys.argv[1], source, "0.31", output], capture_output=True, text=True)
    assert refusal.returncode and "ovalldia requires unit 'm', got 'mm'" in refusal.stderr
