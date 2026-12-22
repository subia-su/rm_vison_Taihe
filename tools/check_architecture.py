#!/usr/bin/env python3
"""Validate package layering and declared runtime resource dependencies."""

from __future__ import annotations

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE_ROOT = ROOT / "src"
ALLOWED_DOMAIN_DEPENDENCIES = {
    "interfaces": set(),
    "models": set(),
    "perception": {"interfaces", "models"},
    "tracking": {"interfaces", "tracking"},
    "control": {"interfaces", "control", "transport"},
    "transport": {"transport"},
    "description": set(),
    "bringup": {
        "interfaces",
        "models",
        "perception",
        "tracking",
        "control",
        "transport",
        "description",
    },
}
DEPENDENCY_TAGS = {
    "depend",
    "build_depend",
    "build_export_depend",
    "exec_depend",
    "test_depend",
}
SHARE_LOOKUP = re.compile(
    r"""get_package_share_directory\(\s*["']([A-Za-z0-9_]+)["']"""
)


def package_name(package_file: Path) -> str:
    return ET.parse(package_file).getroot().findtext("name", "").strip()


def package_dependencies(package_file: Path) -> set[str]:
    root = ET.parse(package_file).getroot()
    dependencies = set()
    for child in root:
        if child.tag in DEPENDENCY_TAGS and child.text:
            dependencies.add(child.text.strip())
    return dependencies


def discover_packages() -> dict[str, dict[str, object]]:
    packages: dict[str, dict[str, object]] = {}
    for package_file in sorted(SOURCE_ROOT.glob("*/*/package.xml")):
        name = package_name(package_file)
        package_root = package_file.parent
        relative = package_root.relative_to(SOURCE_ROOT)
        if len(relative.parts) != 2:
            raise ValueError(
                f"package {name} must live under src/<domain>/<package>: "
                f"{package_root.relative_to(ROOT)}"
            )
        domain = relative.parts[0]
        if domain not in ALLOWED_DOMAIN_DEPENDENCIES:
            raise ValueError(f"package {name} uses unknown source domain {domain!r}")
        packages[name] = {
            "domain": domain,
            "root": package_root,
            "dependencies": package_dependencies(package_file),
        }
    return packages


def validate_domain_dependencies(packages: dict[str, dict[str, object]]) -> list[str]:
    errors = []
    for name, package in packages.items():
        domain = str(package["domain"])
        allowed = ALLOWED_DOMAIN_DEPENDENCIES[domain] | {domain}
        for dependency in sorted(package["dependencies"]):  # type: ignore[arg-type]
            target = packages.get(dependency)
            if target is None:
                continue
            target_domain = str(target["domain"])
            if target_domain not in allowed:
                errors.append(
                    f"{name} ({domain}) must not depend on {dependency} ({target_domain})"
                )
    return errors


def validate_resource_declarations(packages: dict[str, dict[str, object]]) -> list[str]:
    errors = []
    package_roots = sorted(
        ((Path(package["root"]), name) for name, package in packages.items()),
        key=lambda item: len(item[0].parts),
        reverse=True,
    )
    for path in SOURCE_ROOT.rglob("*"):
        if path.suffix not in {".cpp", ".hpp", ".c", ".py"} or not path.is_file():
            continue
        owner = next(
            ((root, name) for root, name in package_roots if root in path.parents),
            None,
        )
        if owner is None:
            continue
        root, owner_name = owner
        text = path.read_text(encoding="utf-8", errors="replace")
        for referenced_name in set(SHARE_LOOKUP.findall(text)):
            if referenced_name not in packages:
                continue
            if referenced_name == owner_name:
                continue
            declared = packages[owner_name]["dependencies"]  # type: ignore[index]
            if referenced_name not in declared:
                errors.append(
                    f"{path.relative_to(ROOT)} reads package resources from "
                    f"{referenced_name}, but {root.name}/package.xml does not declare it"
                )
    return errors


def validate_special_packages(packages: dict[str, dict[str, object]]) -> list[str]:
    errors = []
    core = packages.get("rm_auto_aim_core")
    if core is not None:
        forbidden = {"rclcpp", "rclcpp_components", "auto_aim_interfaces"}
        unexpected = sorted(forbidden & core["dependencies"])  # type: ignore[arg-type]
        if unexpected:
            errors.append(
                "rm_auto_aim_core must stay ROS-independent; unexpected dependencies: "
                + ", ".join(unexpected)
            )

    models = packages.get("rm_vision_models")
    if models is not None:
        model_root = Path(models["root"])
        source_files = [
            path
            for suffix in ("*.cpp", "*.hpp", "*.c", "*.py")
            for path in model_root.rglob(suffix)
        ]
        if source_files:
            errors.append("rm_vision_models is a resource-only package but contains source code")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    packages = discover_packages()
    errors = [
        *validate_domain_dependencies(packages),
        *validate_resource_declarations(packages),
        *validate_special_packages(packages),
    ]
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        return 1

    if args.verbose:
        for name, package in sorted(packages.items()):
            internal = sorted(
                dependency
                for dependency in package["dependencies"]  # type: ignore[union-attr]
                if dependency in packages
            )
            print(
                f"{package['domain']:12} {name:24} internal deps: "
                + (", ".join(internal) if internal else "-")
            )
    print(f"Architecture check passed for {len(packages)} packages")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
