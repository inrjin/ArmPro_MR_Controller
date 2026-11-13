#!/usr/bin/env python3
"""Compile the robot's pure C++ FK and export asymmetric model reference poses.

This never imports ROS, hardware drivers, or networking code. The robot checkout is
read-only; compilation occurs in a temporary directory. Geometry values match the
recorded backend YAML and are included in the result for review.
"""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


PROGRAM = r'''
#include <array>
#include <iomanip>
#include <iostream>
#include "armpi_kinematics/arm_kinematics.hpp"
int main() {
    constexpr double pi = 3.141592653589793238462643383279502884;
    armpi_kinematics::Params params;
    params.base_height_m = 0.064605;
    params.upper_arm_m = 0.10048;
    params.forearm_m = 0.094714;
    params.hand_m = 0.16331;
    params.j2_offset = -pi / 2;
    armpi_kinematics::ArmKinematics kinematics(params);
    if (!kinematics.valid()) return 1;
    const std::array<double, 5> samples[] = {
        {0,0,0,0,0}, {.3,.2,-.8,-.4,0}, {-.5,-.3,-1.1,.4,0},
        {.7,.4,-1.4,-.6,.2}, {0,30*pi/180,-78*pi/180,-100.8*pi/180,0},
        {.4,0,0,0,0}, {0,.4,0,0,0}, {0,0,-.7,0,0}, {0,0,0,-.5,0}
    };
    std::cout << std::setprecision(17) << "[";
    bool first = true;
    for (const auto& q : samples) {
        auto pose = kinematics.forward({q[0],q[1],q[2],q[3]});
        if (!first) std::cout << ",";
        first = false;
        std::cout << "{\"q\":[" << q[0] << "," << q[1] << "," << q[2] << "," << q[3] << "," << q[4]
                  << "],\"position\":[" << pose.x << "," << pose.y << "," << pose.z
                  << "],\"pitch\":" << pose.pitch << "}";
    }
    std::cout << "]\n";
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, required=True, help="Read-only ArmPro_Cpp_ROS2 checkout")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--compiler", default="clang++")
    args = parser.parse_args()
    repo = args.repo.resolve()
    package = repo / "ros2_ws/src/armpi_kinematics"
    source = package / "src/arm_kinematics.cpp"
    header = package / "include/armpi_kinematics/arm_kinematics.hpp"
    config = repo / "ros2_ws/src/armpi_bringup/config/armpi.yaml"
    compiler = shutil.which(args.compiler)
    if compiler is None or not all(path.is_file() for path in (source, header, config)):
        parser.error("A C++17 compiler and the robot's kinematics sources/config are required")
    with tempfile.TemporaryDirectory(prefix="armpi-model-fk-") as directory:
        temporary = Path(directory)
        program = temporary / "reference.cpp"
        program.write_text(PROGRAM)
        executable = temporary / "reference"
        subprocess.run([compiler, "-std=c++17", "-O2", "-I", str(package / "include"),
                        str(program), str(source), "-o", str(executable)], check=True)
        samples = json.loads(subprocess.check_output([str(executable)], text=True))
    commit = subprocess.check_output(["git", "-C", str(repo), "rev-parse", "HEAD"], text=True).strip()
    result = {
        "schema_version": 1,
        "source_commit": commit,
        "source_cpp_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "source_header_sha256": hashlib.sha256(header.read_bytes()).hexdigest(),
        "source_config_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
        "generator": "tools/validate_armpi_model_fk.py; actual C++17 armpi_kinematics::forward",
        "units": "ROS armpi_arm_base, metres/radians; no physical measurement",
        "geometry": {"base_height_m": .064605, "upper_arm_m": .10048,
                     "forearm_m": .094714, "hand_m": .16331, "j2_offset_rad": -1.5707963267948966},
        "samples": samples,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(f"Exported {len(samples)} C++ FK poses to {args.output}")


if __name__ == "__main__":
    main()
