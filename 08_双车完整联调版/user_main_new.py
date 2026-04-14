# -*- coding: utf-8 -*-
# Unified entrypoint: load modular files into one shared runtime namespace.
import gc


def _exec_file_into_runtime(file_name, runtime):
    # MicroPython path: avoid building a full source string in RAM.
    try:
        execfile(file_name, runtime, runtime)
        return
    except (NameError, TypeError):
        pass

    # Fallback for environments without execfile().
    with open(file_name, "r") as f:
        code = f.read()
    exec(code, runtime, runtime)
    del code


def _load_shared_runtime():
    runtime = {"__name__": "shared_runtime"}
    file_names = [
        "params_new.py",
        "role_config.py",
        "drivers_new.py",
        "algorithms_new.py",
        "team_flow.py",
        "menu_runtime.py",
        "team_protocol.py",
        "hardware_init_new.py",
    ]
    for file_name in file_names:
        _exec_file_into_runtime(file_name, runtime)
        gc.collect()
    return runtime


if __name__ == "__main__":
    _rt = _load_shared_runtime()
    _rt["run_main"]()
