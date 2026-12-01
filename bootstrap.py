#!/usr/bin/env python3
"""OTIS development installer. Standard library only, Python 3.10+."""

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path


REPOSITORY = "https://github.com/clementzhang29/fastlio2-industrial.git"
APT_SOURCE = "https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb"
APT_SHA256 = "110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76"
SOURCES = {
    "Livox-SDK2": ("https://github.com/Livox-SDK/Livox-SDK2.git", "6a940156dd7151c3ab6a52442d86bc83613bd11b"),
    "livox_ros_driver2": ("https://github.com/Livox-SDK/livox_ros_driver2.git", "b6ff7d1c8b210a96b74e919823771e1e32249758"),
    "Sophus": ("https://github.com/strasdat/Sophus.git", "de0f8d3d92bf776271e16de56d1803940ebccab9"),
    "FASTLIO2_ROS2": ("https://github.com/liangheming/FASTLIO2_ROS2.git", "7baa59f7339ba88ce3b646fe35b23f61031c5d3f"),
}
APT_PACKAGES = (
    "build-essential", "cmake", "git", "libapr1-dev", "libeigen3-dev",
    "libfmt-dev", "libpcl-dev", "libyaml-cpp-dev", "python3-colcon-common-extensions",
    "ros-humble-ros-base", "ros-humble-pcl-conversions", "ros-humble-mavros-msgs",
    "ros-humble-ament-cmake-auto", "ros-humble-rosidl-default-generators", "ros-humble-message-filters",
)


def read_first(*paths):
    for name in paths:
        try:
            return Path(name).read_bytes().replace(b"\x00", b"").decode(errors="replace").strip()
        except OSError:
            continue
    return ""


def platform_info():
    release = {}
    for line in read_first("/etc/os-release").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            release[key] = value.strip('"')
    model = read_first("/proc/device-tree/model", "/sys/firmware/devicetree/base/model")
    l4t = read_first("/etc/nv_tegra_release").splitlines()[:1]
    system, machine = platform.system(), platform.machine()
    jetson = "jetson" in model.lower() or bool(l4t)
    supported = (
        system == "Linux"
        and release.get("ID") == "ubuntu"
        and release.get("VERSION_ID") == "22.04"
        and machine in {"aarch64", "x86_64"}
        and (not jetson or (machine == "aarch64" and bool(l4t) and l4t[0].startswith("# R36 ")))
    )
    return {
        "os": system, "architecture": machine, "distribution": release.get("ID"),
        "version": release.get("VERSION_ID"), "model": model or None, "l4t": l4t[0] if l4t else None,
        "jetson": jetson, "humble_build_supported": supported,
        "humble_installed": Path("/opt/ros/humble/setup.bash").is_file(),
    }


def run(*argv, cwd=None, env=None):
    print("+", " ".join(map(str, argv)), file=sys.stderr, flush=True)
    subprocess.run(argv, cwd=cwd, env=env, stdout=sys.stderr, check=True)


def output(*argv):
    return subprocess.check_output(argv, text=True).strip()


def project_checkout(destination, ref):
    if not destination.exists():
        run("git", "clone", REPOSITORY, destination)
    origin = output("git", "-C", destination, "remote", "get-url", "origin")
    if origin != REPOSITORY:
        raise ValueError(f"Unexpected repository at {destination}. Choose a new --workspace.")
    head = subprocess.run(
        ("git", "-C", destination, "rev-parse", "--verify", "HEAD"),
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    if head.returncode == 0 and output("git", "-C", destination, "status", "--porcelain"):
        raise ValueError(f"Uncommitted files in {destination}. Commit them or use --project.")
    run("git", "-C", destination, "fetch", "origin", ref)
    run("git", "-C", destination, "switch", "--detach", "FETCH_HEAD")
    return destination


def pinned_checkout(destination, url, revision):
    if not destination.exists():
        run("git", "init", destination)
        run("git", "-C", destination, "remote", "add", "origin", url)
    if output("git", "-C", destination, "remote", "get-url", "origin") != url:
        raise ValueError(f"Unexpected source repository at {destination}")
    head = subprocess.run(
        ("git", "-C", destination, "rev-parse", "--verify", "HEAD"),
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
    )
    if head.returncode != 0:
        run("git", "-C", destination, "fetch", "--depth=1", "origin", revision)
        run("git", "-C", destination, "switch", "--detach", revision)
    elif head.stdout.strip() != revision:
        raise ValueError(f"Source revision changed at {destination}. Choose a new workspace.")


def install_apt():
    sudo = () if os.getuid() == 0 else ("sudo",)
    names = ("dpkg-query", "-W", "-f=${db:Status-Status}", "ros2-apt-source")
    status = subprocess.run(names, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    if status.stdout != "installed" and not Path("/opt/ros/humble/setup.bash").is_file():
        with tempfile.TemporaryDirectory(prefix="otis-apt-") as directory:
            package = Path(directory) / "ros2-apt-source.deb"
            with urllib.request.urlopen(APT_SOURCE, timeout=60) as response:
                content = response.read(4 * 1024 * 1024)
            if hashlib.sha256(content).hexdigest() != APT_SHA256:
                raise ValueError("ROS apt-source package SHA-256 mismatch")
            package.write_bytes(content)
            run(*sudo, "dpkg", "-i", package)
    run(*sudo, "apt-get", "update")
    run(*sudo, "apt-get", "install", "-y", *APT_PACKAGES)


def apply_patches(tree, *patches):
    args = ("git", "-C", tree, "apply")
    already_applied = subprocess.run(
        (*args, "--reverse", "--check", *patches),
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    if already_applied.returncode:
        run(*args, "--check", *patches)
        run(*args, *patches)


def link_package(target, source):
    if target.is_symlink() and target.resolve() == source.resolve():
        return
    if target.exists() or target.is_symlink():
        raise ValueError(f"Package path already in use: {target}")
    target.symlink_to(source, target_is_directory=True)


def build_ros(workspace, project, jobs):
    if not Path("/opt/ros/humble/setup.bash").is_file():
        raise ValueError("ROS 2 Humble missing. Use --install-apt or install the dependencies in docs/deployment.md.")
    for command in ("git", "cmake", "colcon"):
        if not shutil.which(command):
            raise ValueError(f"{command} missing. Use --install-apt or install the documented dependencies.")
    source_root = workspace / "upstream"
    source_root.mkdir(exist_ok=True)
    for name, (url, revision) in SOURCES.items():
        pinned_checkout(source_root / name, url, revision)
    fastlio = source_root / "FASTLIO2_ROS2"
    driver = source_root / "livox_ros_driver2"
    apply_patches(fastlio, project / "patches/lio_node.patch", project / "patches/localizer_node.patch")
    apply_patches(driver, project / "patches/livox_stamp.patch")
    manifest = driver / "package.xml"
    expected = (driver / "package_ROS2.xml").read_bytes()
    if not manifest.exists():
        manifest.write_bytes(expected)
    elif manifest.read_bytes() != expected:
        raise ValueError(f"ROS 2 manifest mismatch at {manifest}")

    prefix = workspace / "dependencies"
    cmake_options = {
        "Livox-SDK2": (),
        "Sophus": ("-DBUILD_SOPHUS_TESTS=OFF", "-DBUILD_SOPHUS_EXAMPLES=OFF", "-DSOPHUS_USE_BASIC_LOGGING=ON"),
    }
    for name, options in cmake_options.items():
        cmake_build = workspace / f"build-{name}"
        run("cmake", "-S", source_root / name, "-B", cmake_build,
            "-DCMAKE_BUILD_TYPE=Release", f"-DCMAKE_INSTALL_PREFIX={prefix}", *options)
        run("cmake", "--build", cmake_build, "--parallel", str(jobs))
        run("cmake", "--install", cmake_build)

    ros_ws = workspace / "ros_ws"
    ros_src = ros_ws / "src"
    ros_src.mkdir(parents=True, exist_ok=True)
    packages = {
        "livox_ros_driver2": driver, "interface": fastlio / "interface",
        "fastlio2": fastlio / "fastlio2", "localizer": fastlio / "localizer",
        "otis_cabinet_bridge": project / "ros2/otis_cabinet_bridge",
    }
    for name, device_source in packages.items():
        link_package(ros_src / name, device_source)
    env = {key: value for key, value in os.environ.items() if key not in {
        "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH",
        "LD_LIBRARY_PATH", "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION",
    }}
    env["CMAKE_BUILD_PARALLEL_LEVEL"] = str(jobs)
    env["LD_LIBRARY_PATH"] = str(prefix / "lib")
    run("bash", "-c", 'source /opt/ros/humble/setup.bash && exec "$@"', "otis-colcon",
        "colcon", "build", "--merge-install", "--symlink-install", "--executor", "sequential",
        "--paths", *[str(ros_src / name) for name in packages],
        "--packages-up-to", "localizer", "fastlio2", "otis_cabinet_bridge",
        "--cmake-args", "-DROS_EDITION=ROS2", "-DHUMBLE_ROS=humble", "-DBUILD_TESTING=OFF",
        f"-DCMAKE_PREFIX_PATH={prefix}", f"-DCMAKE_INSTALL_RPATH={prefix / 'lib'}",
        cwd=ros_ws, env=env)
    run("bash", "-c", 'source "$1" && shift && for pkg; do ros2 pkg prefix "$pkg" || exit; done',
        "otis-verify", ros_ws / "install/setup.bash", *packages, cwd=ros_ws, env=env)
    return str(ros_ws / "install/setup.bash")


def test_project(project):
    run(sys.executable, project / "tools/check_localization.py", cwd=project)
    run(sys.executable, "-m", "unittest", "discover", "-s", "ros2/otis_cabinet_bridge/test", "-q", cwd=project)
    run(sys.executable, project / "tools/serve_webui.py", "--smoke", cwd=project)


def diagnose_ros(workspace):
    overlay = workspace / "ros_ws/install/setup.bash"
    if not overlay.is_file():
        raise ValueError(f"ROS overlay missing at {overlay}. Run setup --build-ros first.")
    expected = {
        "/livox/lidar": "livox_ros_driver2/msg/CustomMsg",
        "/livox/imu": "sensor_msgs/msg/Imu",
        "/fastlio2/lio_odom": "nav_msgs/msg/Odometry",
        "/mavros/odometry/out": "nav_msgs/msg/Odometry",
        "/mavros/local_position/pose": "geometry_msgs/msg/PoseStamped",
    }
    observed = []
    for topic, message_type in expected.items():
        diagnostic = subprocess.run(
            ("bash", "-c", 'source "$1" && exec ros2 topic info "$2"', "otis-diagnose", overlay, topic),
            capture_output=True, text=True, timeout=12,
        )
        types = re.findall(r"^Type:\s*(.+)$", diagnostic.stdout, flags=re.MULTILINE)
        counts = re.findall(r"^Publisher count:\s*(\d+)$", diagnostic.stdout, flags=re.MULTILINE)
        publishers = int(counts[0]) if counts else None
        if not types and not publishers:
            state = "unobserved"
        elif types != [message_type]:
            state = "type_mismatch"
        else:
            state = {0: "no_publisher", 1: "one_publisher"}.get(publishers, "review_publishers")
        observed.append({
            "topic": topic, "expected_type": message_type, "observed_types": types,
            "publishers": publishers, "state": state, "command_exit_code": diagnostic.returncode,
        })
    return observed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", default="setup", choices=("detect", "setup", "test", "diagnose", "webui"))
    parser.add_argument("--workspace", type=Path, default=Path.home() / "otis-development")
    parser.add_argument("--project", type=Path, help="Use an existing OTIS checkout for development")
    parser.add_argument("--ref", default="main", help="OTIS branch, tag or commit to fetch")
    parser.add_argument("--build-ros", action="store_true", help="Build ROS 2 and Livox driver packages locally")
    parser.add_argument("--install-apt", action="store_true", help="Explicitly authorize Ubuntu apt installation")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--port", type=int, default=8096)
    parser.add_argument("--json", action="store_true", help="Write a machine-readable result to stdout")
    args = parser.parse_args()
    if args.jobs < 1 or not 0 <= args.port <= 65535:
        parser.error("jobs must be positive and port must be in 0..65535")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_./-]*", args.ref):
        parser.error("ref must be a branch name, tag or commit")
    if args.install_apt and (args.action != "setup" or not args.build_ros):
        parser.error("--install-apt requires setup --build-ros")
    report = {"schema_version": 1, "action": args.action, "platform": platform_info(), "steps": []}
    step = "detect"
    try:
        if args.action == "detect":
            return 0
        if args.action == "diagnose":
            step = "diagnose"
            report["topics"] = diagnose_ros(args.workspace.expanduser().resolve())
            report["steps"].append(step)
            return 0
        if args.build_ros and (args.action != "setup" or not report["platform"]["humble_build_supported"]):
            raise ValueError("Build requires Ubuntu 22.04 amd64/arm64 or a Jetson running L4T R36 on Ubuntu 22.04.")
        if args.install_apt:
            step = "apt"
            install_apt()
            report["steps"].append(step)
        workspace = args.workspace.expanduser().resolve()
        workspace.mkdir(parents=True, exist_ok=True)
        step = "checkout"
        adjacent = Path(__file__).resolve().parent
        project = args.project.expanduser().resolve() if args.project else adjacent
        if not args.project and not (project / "tools/serve_webui.py").is_file():
            if not shutil.which("git"):
                raise ValueError("Git is required to fetch the project.")
            project = project_checkout(workspace / "fastlio2-industrial", args.ref)
        if not (project / "tools/serve_webui.py").is_file():
            raise ValueError(f"Invalid project checkout: {project}")
        report["project"] = str(project)
        report["steps"].append(step)
        if shutil.which("git") and (project / ".git").exists():
            report["revision"] = output("git", "-C", project, "rev-parse", "HEAD")
            report["dirty_checkout"] = bool(output("git", "-C", project, "status", "--porcelain"))
        if args.action == "webui":
            print(json.dumps({**report, "status": "serving"}, ensure_ascii=False), flush=True)
            run(sys.executable, project / "tools/serve_webui.py", "--port", str(args.port), cwd=project)
            return 0
        step = "test"
        test_project(project)
        report["steps"].append(step)
        if args.build_ros:
            step = "build_ros"
            report["ros_setup"] = build_ros(workspace, project, args.jobs)
            report["upstream_revisions"] = {name: revision for name, (_, revision) in SOURCES.items()}
            report["steps"].append(step)
        return 0
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        report["failure"] = {"step": step, "message": str(exc)}
        return 1
    except KeyboardInterrupt:
        report["status"] = "interrupted"
        return 130
    finally:
        report.setdefault("status", "failed" if "failure" in report else "passed")
        if args.json:
            print(json.dumps(report, ensure_ascii=False), flush=True)
        else:
            print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
