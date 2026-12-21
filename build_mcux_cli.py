#!/usr/bin/env python3
r"""Build a complete MCUXpresso AI or AO project using command-line tools.

Windows setup
  1. Install Python 3.10 or newer.
  2. From MCUXpresso IDE 25.6.136 on a setup PC, find the Windows tools plug-in
     under ide\plugins\com.nxp.mcuxpresso.tools.win32_*. Copy its entire tools
     and buildtools folders into a directory named mcux-tools. Keep their
     internal structure. The tools tree contains the libcr_newlib_nohost.a
     library used by these AI and AO configurations.
  3. Share this script, mcux-tools, and the full firmware project. Include
     the SDK, project-level makefile.defs if present, and the generated Debug
     folder with makefile, sources.mk, subdir.mk fragments, and linker scripts.
     Use a writable project folder and parent folder for the build.

Run in Windows Command Prompt
  py -3 build_mcux_cli.py --project "D:\Firmware\AO\pmio_common_kernel"
  py -3 build_mcux_cli.py --project "D:\Firmware\AI\pmio_common_kernel"

Defaults
  --project defaults to the working directory.
  --tools-dir defaults to mcux-tools beside this script.
  --config defaults to Debug. It selects an existing generated configuration.

Outputs
  BuildCLI/<configuration>/<build-id>/ contains the AXF and generated map.
  The objects/ subfolder preserves the relative paths of the compiled .o files.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tempfile
from uuid import uuid4
import xml.etree.ElementTree as ET


BUILT_FILE_EXTENSIONS = {
    ".o", ".obj", ".d", ".su", ".axf", ".elf", ".map", ".bin", ".hex"
}
MAKE_FRAGMENT = re.compile(
    r"^-?include[ \t]+((?:[^\s/$]+/)*subdir\.mk|objects\.mk)[ \t]*$",
    re.MULTILINE,
)
ABSOLUTE_PATH = r"(?:[A-Za-z]:[\\/]|\\\\|/)"
PATH_REFERENCE = re.compile(
    rf'"(?P<quoted>{ABSOLUTE_PATH}[^"\r\n]+)"'
    rf'|(?P<flag>-(?:I|L|T)[ \t]*)(?P<bare>{ABSOLUTE_PATH}[^\s"]+)'
)


class BuildError(Exception):
    """Report a missing build input or an unusable output."""


@dataclass(frozen=True)
class BuildTools:
    root: Path
    make: Path
    gcc: Path
    size: Path

    def environment(self) -> dict[str, str]:
        # Make starts the compiler by name. Give it the selected bundle first.
        env = os.environ.copy()
        path = [str(self.gcc.parent), str(self.make.parent)]
        if env.get("PATH"):
            path.append(env["PATH"])
        env["PATH"] = os.pathsep.join(path)
        return env


def find_tools(root: Path) -> BuildTools:
    suffix = ".exe" if os.name == "nt" else ""
    bin_dir = root / "tools" / "bin"
    gcc = bin_dir / f"arm-none-eabi-gcc{suffix}"
    size = bin_dir / f"arm-none-eabi-size{suffix}"
    gxx = bin_dir / f"arm-none-eabi-c++{suffix}"
    for tool in (gcc, gxx, size):
        if not tool.is_file():
            raise BuildError(f"Missing {tool}. Copy the complete NXP tools folder.")

    make = root / "buildtools" / "bin" / f"make{suffix}"
    if not make.is_file():
        host_make = shutil.which(f"make{suffix}")
        if not host_make:
            raise BuildError(
                f"GNU Make was not found. Include {make} or install GNU Make on PATH."
            )
        make = Path(host_make).resolve()
    return BuildTools(root, make, gcc, size)


def complete_configurations(project: Path) -> dict[str, Path]:
    return {
        item.name: item
        for item in project.iterdir()
        if item.is_dir()
        and (item / "makefile").is_file()
        and (item / "sources.mk").is_file()
    }


def project_names(project: Path) -> tuple[str, ...]:
    # Generated paths normally contain the Eclipse project name or folder name.
    descriptor = project / ".project"
    eclipse_name = ""
    if descriptor.is_file():
        eclipse_name = (ET.parse(descriptor).findtext("name") or "").strip()
    return tuple(dict.fromkeys(name for name in (project.name, eclipse_name) if name))


def copy_build_inputs(
    project: Path,
    configurations: dict[str, Path],
    config: Path,
    stage: Path,
    tools: BuildTools,
) -> Path:
    # Use a sibling directory to retain the relative paths used by Make.
    skip_root = {".git", "BuildCLI", *configurations}

    def ignore_project_items(directory: str, names: list[str]) -> set[str]:
        folder = Path(directory)
        skipped = skip_root.copy() if folder == project else set()
        if folder == tools.root.parent:
            skipped.add(tools.root.name)
        if folder == tools.root:
            skipped.update(("tools", "buildtools"))
        return skipped.intersection(names)

    shutil.copytree(
        project, stage, dirs_exist_ok=True, ignore=ignore_project_items
    )

    def ignore_build_outputs(directory: str, names: list[str]) -> set[str]:
        return {
            name for name in names
            if Path(name).suffix.lower() in BUILT_FILE_EXTENSIONS
            and (Path(directory) / name).is_file()
        }

    stage_config = stage / config.name
    shutil.copytree(config, stage_config, ignore=ignore_build_outputs)
    return stage_config


def relocate_recipe_paths(
    stage: Path, config: Path, project: Path, original_root: str
) -> None:
    # Rewrite the copied recipes only. Keep external paths as written.
    aliases = "|".join(re.escape(name) for name in project_names(project))
    project_segment = re.compile(r"/(?:" + aliases + r")(?=/|$)", re.IGNORECASE)
    original_root = original_root.replace("\\", "/").rstrip("/")
    config_prefix = config.name.casefold() + "/"

    def replace_path(reference: re.Match[str]) -> str:
        path = (reference["quoted"] or reference["bare"]).replace("\\", "/")
        if original_root and path.casefold().startswith(original_root.casefold() + "/"):
            relative = path[len(original_root) + 1:]
        else:
            segments = list(project_segment.finditer(path))
            if not segments:
                return reference[0]
            relative = path[segments[-1].end():].lstrip("/")

        if ".." in PurePosixPath(relative).parts:
            return reference[0]
        if relative and not (
            relative.casefold().startswith(config_prefix)
            or (project / relative).exists()
        ):
            return reference[0]
        return f'{reference["flag"] or ""}"../{relative}"'

    recipes = [file for file in stage.glob("makefile.*") if file.is_file()]
    recipes.extend(
        file for file in config.rglob("*")
        if file.is_file() and (
            file.name == "makefile" or file.suffix.lower() in {".mk", ".ld", ".lds", ".rsp"}
        )
    )
    for recipe in recipes:
        text = recipe.read_bytes().decode("utf-8", errors="surrogateescape")
        updated = PATH_REFERENCE.sub(replace_path, text)
        if updated != text:
            recipe.write_bytes(updated.encode("utf-8", errors="surrogateescape"))


def link_target(config: Path) -> str:
    text = (config / "makefile").read_text(encoding="utf-8-sig")
    for fragment in MAKE_FRAGMENT.findall(text):
        if not (config / fragment).is_file():
            raise BuildError(f"Generated build file is missing: {config.name}/{fragment}")
    if re.search(r"^main-build[ \t]*:", text, re.MULTILINE):
        return "main-build"
    images = re.findall(r"^([^\s:$]+\.axf)[ \t]*:", text, re.MULTILINE)
    if len(images) == 1:
        return images[0]
    raise BuildError(f"Cannot find main-build or a single AXF target in {config.name}/makefile.")


def publish_artifacts(
    stage: Path, config: Path, project: Path, images: list[Path], objects: list[Path]
) -> Path:
    # Publish a complete result only after compilation and linking succeed.
    # Each run has its own directory, so an earlier result stays available.
    payload = Path(tempfile.mkdtemp(prefix=".artifacts-", dir=stage))
    for artifact in [*images, *config.glob("*.map")]:
        shutil.copy2(artifact, payload / artifact.name)
    for obj in objects:
        destination = payload / "objects" / obj.relative_to(config)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(obj, destination)

    output = project / "BuildCLI" / config.name
    output.mkdir(parents=True, exist_ok=True)
    build_id = datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid4().hex[:8]
    result = output / build_id
    payload.rename(result)
    return result


def build(args: argparse.Namespace) -> None:
    project = args.project.resolve()
    if not project.is_dir():
        raise BuildError(f"Project folder does not exist: {project}")
    configurations = complete_configurations(project)
    if not configurations:
        raise BuildError(
            f"No generated Make configuration in {project}. Share the full project "
            "with its matching Debug or Release folder, makefiles, and linker scripts."
        )
    config = configurations.get(args.config)
    if config is None:
        raise BuildError(
            f"Configuration {args.config!r} is unavailable. Choose from "
            + ", ".join(sorted(configurations))
        )

    tools = find_tools(args.tools_dir.resolve())
    env = tools.environment()
    gcc_version = subprocess.check_output(
        [str(tools.gcc), "-dumpfullversion"], env=env, text=True
    ).strip()
    make_version = subprocess.check_output([str(tools.make), "--version"], env=env, text=True)
    if not make_version.startswith("GNU Make"):
        raise BuildError(f"{tools.make} is not GNU Make.")
    print(f"Building {project.name} ({config.name}) with Arm GCC {gcc_version}", flush=True)

    # The configuration directory retains its original name, including Release.
    with tempfile.TemporaryDirectory(prefix=".mcux-cli-", dir=project.parent) as temporary:
        stage = Path(temporary)
        stage_config = copy_build_inputs(project, configurations, config, stage, tools)
        target = link_target(stage_config)
        relocate_recipe_paths(stage, stage_config, project, args.original_project_root)
        subprocess.run(
            [str(tools.make), "-f", "makefile", "--no-print-directory", "-rR",
             f"-j{args.jobs}", target],
            cwd=stage_config, env=env, check=True,
        )

        images = sorted(stage_config.glob("*.axf"))
        if len(images) != 1:
            raise BuildError(f"Expected one AXF in {config.name}, found {len(images)}.")
        objects = sorted(stage_config.rglob("*.o"))
        if not objects:
            raise BuildError(f"No compiled .o files were found in {config.name}.")
        subprocess.run(
            [str(tools.size), images[0].name], cwd=stage_config, env=env, check=True
        )
        result = publish_artifacts(stage, stage_config, project, images, objects)
        print(f"\nAXF      {result / images[0].name}")
        for link_map in sorted(result.glob("*.map")):
            print(f"Map      {link_map}")
        print(f"Objects  {result / 'objects'} ({len(objects)} files)")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--project", type=Path, default=Path.cwd(), help="full AI or AO project folder")
    parser.add_argument("--config", default="Debug", help="generated configuration folder")
    parser.add_argument(
        "--tools-dir", type=Path, default=Path(__file__).resolve().parent / "mcux-tools",
        help="directory containing tools and buildtools",
    )
    parser.add_argument(
        "--original-project-root", default="",
        help="absolute project root recorded by Make before an archive was moved or renamed",
    )
    parser.add_argument("--jobs", type=int, default=4, help="parallel compile jobs (default: 4)")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be at least 1")
    try:
        build(args)
    except subprocess.CalledProcessError as error:
        print(
            f"Build stopped: {Path(error.cmd[0]).name} exited with code "
            f"{error.returncode}. See the tool output above.", file=sys.stderr,
        )
        return error.returncode if error.returncode > 0 else 1
    except (BuildError, OSError, ET.ParseError) as error:
        print(f"Build stopped: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
