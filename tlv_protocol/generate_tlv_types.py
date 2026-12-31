#!/usr/bin/env python3
"""
Generate shared TLV type definitions from TLV_TypeDefs.json.

Outputs:
- firmware/arduino/src/messages/TLV_TypeDefs.h
- nuevo_ui/backend/nuevo_bridge/TLV_TypeDefs.py
"""

import json
import sys
from pathlib import Path

def generate_c_header(json_data, output_path):
    """Generate C++ header file from JSON data"""
    types = json_data.get('types', {})

    header_content = """#pragma once

#include <stdint.h>

"""
    
    # Sort by value for consistent output
    sorted_types = sorted(types.items(), key=lambda x: x[1])
    
    for name, value in sorted_types:
        header_content += f"constexpr uint8_t {name} = {value}U;\n"
    
    # Write to file
    with open(output_path, 'w') as f:
        f.write(header_content)
    
    print(f"Generated: {output_path}")

def generate_python_module(json_data, output_path):
    """Generate Python module from JSON data"""
    types = json_data.get('types', {})

    python_content = """\"\"\"
TLV Type Definitions - Auto-generated from TLV_TypeDefs.json
This file is auto-generated - DO NOT EDIT MANUALLY
\"\"\"

"""
    
    # ============================================================================
    # TLV Type Constants
    # ============================================================================
    python_content += "# ============================================================================\n"
    python_content += "# TLV Type Constants\n"
    python_content += "# ============================================================================\n\n"
    
    # Sort by value for consistent output
    sorted_types = sorted(types.items(), key=lambda x: x[1])
    
    # Generate constants
    for name, value in sorted_types:
        python_content += f"{name} = {value}\n"
    
    python_content += "\n# Dictionary for programmatic access\n"
    python_content += "TLV_TYPES = {\n"
    for name, value in sorted_types:
        python_content += f"    '{name}': {value},\n"
    python_content += "}\n\n"
    python_content += "# Reverse map: integer type id → name string\n"
    python_content += "TLV_NAMES = {v: k for k, v in TLV_TYPES.items()}\n"
    
    # Write to file
    with open(output_path, 'w') as f:
        f.write(python_content)
    
    print(f"Generated: {output_path}")

def main():
    script_dir = Path(__file__).parent
    json_file = script_dir / "TLV_TypeDefs.json"
    header_file = script_dir / ".." / "firmware" / "arduino" / "src" / "messages" / "TLV_TypeDefs.h"
    python_files = [script_dir / ".." / "nuevo_ui" / "backend" / "nuevo_bridge" / "TLV_TypeDefs.py"]

    # Read JSON file
    if not json_file.exists():
        print(f"Error: {json_file} not found", file=sys.stderr)
        sys.exit(1)

    with open(json_file, 'r') as f:
        data = json.load(f)

    # Generate C++ header
    generate_c_header(data, header_file)

    # Generate Python modules
    for python_file in python_files:
        python_file.parent.mkdir(parents=True, exist_ok=True)
        generate_python_module(data, python_file)

    print("Successfully generated TLV type definition files")

if __name__ == "__main__":
    main()
