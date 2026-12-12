#!/usr/bin/env python3
"""Run a VTT obstacle-avoidance task or rebuild its offline replay."""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile

from vtt_metrics import read_observations, summarize

HERE = Path(__file__).resolve().parent
COMMAND = HERE / "@VTT_EA_COMMAND_FROM_APP@"
VEHICLE = HERE.parent / "vehicle_library/vtt/subsystem.json"
CONTROLLER = HERE.parent / "controller_library/vtt/ea_mpc.json"
TASK = HERE / "scenarios/04_continuous_obstacles.json"


def effective_parameters(controller_file, hinge_weight):
    parameters = json.loads(controller_file.read_text(encoding="utf-8"))
    if hinge_weight is not None:
        parameters["prediction"]["hinge_force_weight"] = hinge_weight
    return parameters


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def replay(directory):
    task = json.loads((directory / "task.json").read_text(encoding="utf-8"))
    controller = json.loads((directory / "ea_mpc.json").read_text(encoding="utf-8"))
    times, cars, hinges = read_observations(directory / "observations.csv")
    summary = summarize(times, cars, hinges, task)
    write_json(directory / "summary.json", summary)
    record = dict(times=times, cars=cars, hinges=hinges, task=task, geometry=summary["geometry"],
                  hinge_weight=controller["prediction"]["hinge_force_weight"])
    data = json.dumps(record, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    template = (HERE / "replay.html").read_text(encoding="utf-8")
    (directory / "replay.html").write_text(template.replace("__REPLAY_DATA__", data), encoding="utf-8")


def run(output, controller, hinge_weight, integration_config):
    if output.exists():
        raise FileExistsError(f"output directory already exists: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        work = Path(temporary)
        if hinge_weight is not None:
            parameters = effective_parameters(controller, hinge_weight)
            controller = work / "ea_mpc.json"
            write_json(controller, parameters)
        result = work / "result"
        command = [COMMAND, VEHICLE, controller, TASK, result]
        if integration_config is not None:
            command.extend(["--integration-config", integration_config])
        subprocess.run(command, check=True)
        replay(result)
        result.rename(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    simulate = commands.add_parser("run", help="run the 16 s continuous-obstacle task")
    simulate.add_argument("--output", type=Path, required=True, help="new result directory")
    simulate.add_argument("--controller", type=Path, default=CONTROLLER, help="complete EA MPC parameter file")
    simulate.add_argument("--hinge-weight", type=float, help="override prediction.hinge_force_weight")
    simulate.add_argument("--integration-config", type=Path, help="integration settings JSON (default: CVODE BDF5)")
    playback = commands.add_parser("replay", help="rebuild summary.json and replay.html from a saved run")
    playback.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "run":
            run(args.output, args.controller, args.hinge_weight, args.integration_config)
            directory = args.output
        else:
            directory = args.directory
            replay(directory)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")
    print(directory / "replay.html")


if __name__ == "__main__":
    main()
