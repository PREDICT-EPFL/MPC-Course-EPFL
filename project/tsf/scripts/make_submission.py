"""Zip your code and report for submission.

    tsf_make_submission --group AC   # writes submission_groupAC.zip

Run it from the project folder, the one with pyproject.toml. The zip holds report/report.pdf,
the Python files under tsf/ and tests/, and README.md and pyproject.toml, so that the project
runs as it is. Recordings, plots and caches stay out.
"""

import argparse
import re
import zipfile
from pathlib import Path

INSTALLED = Path(__file__).resolve().parents[2]  # the project this environment's tsf commands run
REPORT = Path("report/report.pdf")
SOURCES = (".tex", ".typ", ".docx", ".doc", ".odt", ".pages")  # a report written but not exported
TODO = re.compile(r"raise NotImplementedError\(['\"]TODO: (.*)['\"]\)")
GROUP = r"[A-Za-z]+"  # the group letters, such as B or AC


def group_name(s: str) -> str:
    """The group letters in upper case, as written in file names."""
    if not re.fullmatch(GROUP, s):
        raise argparse.ArgumentTypeError(f"{s!r} is not a group name: use your group letters, e.g. AC")
    return s.upper()


def group_key(g: str) -> tuple[int, str]:
    """Sorts Z before AA."""
    return len(g), g


def main() -> None:
    ap = argparse.ArgumentParser(description="Zip your code and report for submission.")
    ap.add_argument("--group", type=group_name, required=True, help="your group letters")
    group = ap.parse_args().group

    cwd = Path.cwd().resolve()
    root = next((d for d in (cwd, *cwd.parents) if (d / "pyproject.toml").is_file() and (d / "tsf").is_dir()), None)
    if root is None:
        hint = " (try `cd project` first)" if (cwd / "project" / "tsf").is_dir() else ""
        raise SystemExit(f"{cwd} is not inside your project folder, the one with pyproject.toml and tsf/{hint}.")
    if root != INSTALLED:
        raise SystemExit(
            f"The tsf commands of this environment run the code in {INSTALLED}, not in {root}.\n"
            f"Run `pip install -e .` in {root} first, then rerun pytest and this command."
        )

    if not (root / REPORT).is_file():
        found = ""
        for p in sorted(p.relative_to(root) for d in (root, root / "report") for p in d.glob("*")):
            if p.suffix.lower() == ".pdf":
                found += f"\n  found {p}: is it your report? Rename or move it to {REPORT}."
            elif p.suffix.lower() in SOURCES:
                found += f"\n  found {p}: compile or export it to {REPORT}."
        raise SystemExit(f"{REPORT} is missing: export your report as a PDF to {root / REPORT}.{found}")
    with open(root / REPORT, "rb") as f:
        if f.read(5) != b"%PDF-":
            raise SystemExit(
                f"{REPORT} is not a PDF file: compile or export your report as a PDF, do not just rename it."
            )

    files = [REPORT, Path("README.md"), Path("pyproject.toml")]
    files += sorted(
        f.relative_to(root)
        for d in ("tsf", "tests")
        for f in (root / d).rglob("*.py")
        if not any(part.startswith(".") for part in f.relative_to(root).parts)  # e.g. .ipynb_checkpoints
    )
    if missing := [str(f) for f in files if not (root / f).is_file()]:
        raise SystemExit(f"missing from {root}: {', '.join(missing)}")

    todos = [
        f"  {f}:{i}: {m[1]}"
        for f in files
        if f.suffix == ".py"
        for i, line in enumerate((root / f).read_text().splitlines(), 1)
        if (m := TODO.search(line))
    ]
    if todos:
        print("warning: these TODOs are still not written:", *todos, sep="\n")

    out = root / f"submission_group{group}.zip"
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(root / f, Path(f"submission_group{group}") / f)
    print(f"wrote {out}: {len(files)} files, {out.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
