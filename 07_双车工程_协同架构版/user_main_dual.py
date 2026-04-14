# -*- coding: utf-8 -*-
import gc


def _exec_file_into_runtime(file_name, runtime):
    try:
        execfile(file_name, runtime, runtime)
        return
    except (NameError, TypeError):
        pass

    with open(file_name, "r") as f:
        code = f.read()
    exec(code, runtime, runtime)
    del code


def _load_shared_runtime():
    runtime = {"__name__": "dual_runtime"}
    for file_name in (
        "params_shared.py",
        "drivers_shared.py",
        "motion_core.py",
        "perception_core.py",
        "single_vehicle_core.py",
        "team_protocol.py",
        "team_strategy.py",
        "hardware_runtime.py",
    ):
        _exec_file_into_runtime(file_name, runtime)
        gc.collect()
    return runtime


if __name__ == "__main__":
    _rt = _load_shared_runtime()
    _rt["run_main"]()
