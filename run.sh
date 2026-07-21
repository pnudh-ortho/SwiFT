#!/usr/bin/env bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate SwiFT
# Add --simulate to run without IXXAT hardware (synthetic CAN traffic).
python code/app.py "$@"
