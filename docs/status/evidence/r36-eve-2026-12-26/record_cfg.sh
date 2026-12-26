#!/bin/bash
# Stands in for Isaac's Python (ISAAC_PYTHON): keeps the configuration and URDF the spawner sends, starts nothing.
# ISAAC_CFG_RECORD names the JSON file to write.
IFS= read -r line
printf '%s\n' "$line" > "$ISAAC_CFG_RECORD.raw"
exec python3 -c '
import json, shutil, sys
path = sys.argv[1]; cfg = json.loads(open(path + ".raw").readline())
shutil.copyfile(cfg["urdf_file"], path + ".urdf"); cfg["urdf_file"] = path + ".urdf"
json.dump(cfg, open(path, "w"))' "$ISAAC_CFG_RECORD"
