# -*- coding: utf-8 -*-
# Keep entrypoint minimal for stable offline boot.
import gc

runtime = {"__name__": "shared_runtime"}
for file_name in ("params.py", "drivers.py", "algorithms.py", "hardware_init.py"):
    execfile(file_name, runtime, runtime)
    gc.collect()

runtime["run_main"]()
