#!/usr/bin/env python3
"""Generate the firmware and Python TLV constants from TLV_TypeDefs.json."""

import json
import sys
from pathlib import Path


def generate_c_header(json_data, output_path):
    types = json_data.get('types', {})

    header_content = """#pragma once

#include <stdint.h>

"""

    sorted_types = sorted(types.items(), key=lambda x: x[1])

    for name, value in sorted_types:
        header_content += f"constexpr uint8_t {name} = {value}U;\n"

    with open(output_path, 'w') as f:
        f.write(header_content)

    print(f"Generated: {output_path}")


def generate_python_module(json_data, output_path):
    types = json_data.get('types', {})

    python_content = """\"\"\"
TLV Type Definitions - Auto-generated from TLV_TypeDefs.json
This file is auto-generated - DO NOT EDIT MANUALLY
\"\"\"

"""

    python_content += "# ============================================================================\n"
    python_content += "# TLV Type Constants\n"
    python_content += "# ============================================================================\n\n"

    sorted_types = sorted(types.items(), key=lambda x: x[1])

    for name, value in sorted_types:
        python_content += f"{name} = {value}\n"

    python_content += "\n# Dictionary for programmatic access\n"
    python_content += "TLV_TYPES = {\n"
    for name, value in sorted_types:
        python_content += f"    '{name}': {value},\n"
    python_content += "}\n\n"
    python_content += "# Reverse map: integer type id → name string\n"
    python_content += "TLV_NAMES = {v: k for k, v in TLV_TYPES.items()}\n"

    with open(output_path, 'w') as f:
        f.write(python_content)

    print(f"Generated: {output_path}")


def main():
    script_dir = Path(__file__).resolve().parent
    repo_root = script_dir.parents[2]
    json_file = script_dir / "TLV_TypeDefs.json"
    header_file = repo_root / "firmware/arduino/src/messages/TLV_TypeDefs.h"
    python_file = repo_root / "nuevo_ui/backend/nuevo_bridge/TLV_TypeDefs.py"

    if not json_file.exists():
        print(f"Error: {json_file} not found", file=sys.stderr)
        sys.exit(1)

    with open(json_file, 'r') as f:
        data = json.load(f)

    generate_c_header(data, header_file)

    python_file.parent.mkdir(parents=True, exist_ok=True)
    generate_python_module(data, python_file)

    print("Successfully generated TLV type definition files")


if __name__ == "__main__":
    main()
