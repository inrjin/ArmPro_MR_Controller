#!/usr/bin/env python3
"""Run the actual pure ArmPi NUnit fixtures with .NET 10, without Unity or NuGet downloads."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nunit", type=Path, help="Existing Unity nunit.framework.dll")
    parser.add_argument("--results", type=Path, help="Output directory (default: TestResults/armpi_core)")
    args = parser.parse_args()
    tool_dir = Path(__file__).resolve().parent
    repo = tool_dir.parents[1]
    if shutil.which("dotnet") is None:
        parser.error(".NET 10 SDK is required for this standalone runner.")
    nunit = args.nunit
    if nunit is None:
        package_cache = repo / "My project/Library/PackageCache"
        candidates = sorted(package_cache.glob(
            "com.unity.ext.nunit*/net40/unity-custom/nunit.framework.dll"))
        if not candidates:
            candidates = sorted(package_cache.glob("com.unity.ext.nunit*/**/nunit.framework.dll"))
        compiled_nunit = repo / "My project/Library/ScriptAssemblies/nunit.framework.dll"
        if not candidates and compiled_nunit.is_file():
            candidates = [compiled_nunit]
        if not candidates:
            parser.error("Unity's NUnit DLL is not cached; import the project or pass --nunit. No package is downloaded.")
        nunit = candidates[0]
    nunit = nunit.resolve()
    if not nunit.is_file():
        parser.error("NUnit assembly does not exist: " + str(nunit))
    results = (args.results or repo / "TestResults/armpi_core").resolve()
    results.mkdir(parents=True, exist_ok=True)
    result_xml = results / "results.xml"
    if result_xml.is_file():
        result_xml.unlink()  # A failed new build must not leave an old passing XML report.
    build_dir = Path(tempfile.mkdtemp(prefix="armpi-core-tests-"))
    env = os.environ.copy()
    env.update({
        "DOTNET_CLI_HOME": str(build_dir / "dotnet-home"),
        "NUGET_PACKAGES": str(build_dir / "nuget"),
        "DOTNET_NOLOGO": "1",
        "DOTNET_CLI_TELEMETRY_OPTOUT": "1",
        "DOTNET_SKIP_FIRST_TIME_EXPERIENCE": "1",
        "DOTNET_GENERATE_ASPNET_CERTIFICATE": "false",
    })
    build = ["dotnet", "build", str(tool_dir / "ArmPiCoreTests.csproj"), "-c", "Release", "--nologo",
             "--configfile", str(tool_dir / "NuGet.Config"), "-p:NUnitFrameworkPath=" + str(nunit),
             "-p:BaseIntermediateOutputPath=" + str(build_dir / "obj") + os.sep,
             "-p:MSBuildProjectExtensionsPath=" + str(build_dir / "obj") + os.sep,
             "-o", str(build_dir / "bin")]
    (results / "commands.txt").write_text(
        "Production sources and NUnit test fixtures compiled under .NET 10 / C# 9.\n" +
        "Not a Unity Editor, Quest, ROS, or hardware test.\n" +
        "NUnit: " + str(nunit) + "\nBuild: " + repr(build) + "\n", encoding="utf-8")
    source_dir = repo / "My project/Assets/PuppyPi/ArmPi"
    test_dir = repo / "My project/Assets/PuppyPi/Tests/EditMode"
    sources = [tool_dir / "Program.cs", tool_dir / "ArmPiCoreTests.csproj"]
    sources.extend(source_dir / name for name in ["ArmPiV3Messages.cs", "ArmPiV3Session.cs",
                   "ArmPiV3Transport.cs", "ArmPiKinematics.cs", "ArmPiTelemetrySchema.cs", "ArmPiGrabMapping.cs", "ArmPiJointControlMath.cs", "ArmPiGripperGrabMapping.cs", "ArmPiIkRecoveryGate.cs", "ArmPiTargetProjector.cs"])
    sources.extend(sorted(test_dir.glob("ArmPiV3*Tests.cs")))
    sources.extend(test_dir / name for name in ["ArmPiKinematicsTests.cs", "ArmPiTelemetryTests.cs", "ArmPiGrabMappingTests.cs", "ArmPiJointControlMathTests.cs", "ArmPiGripperGrabMappingTests.cs", "ArmPiIkRecoveryGateTests.cs", "ArmPiTargetProjectorTests.cs"])
    hashes = {str(path.relative_to(repo)): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in sources if path.is_file()}
    (results / "source_sha256.json").write_text(json.dumps(hashes, indent=2) + "\n", encoding="utf-8")
    compiled = subprocess.run(build, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (results / "build.log").write_text(compiled.stdout, encoding="utf-8")
    print(compiled.stdout, end="", flush=True)
    if compiled.returncode:
        return compiled.returncode
    command = ["dotnet", str(build_dir / "bin/ArmPiCoreTests.dll"), str(result_xml)]
    executed = subprocess.run(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (results / "run.log").write_text(executed.stdout, encoding="utf-8")
    print(executed.stdout, end="", flush=True)
    print("Results: " + str(results))
    return executed.returncode


if __name__ == "__main__":
    sys.exit(main())
