#!/usr/bin/env python3
"""Fails when the README no longer matches the code: files, tests, buttons' modules, version."""
import pathlib, re, sys

root = pathlib.Path(__file__).resolve().parent.parent
readme = (root / "README.md").read_text(encoding="utf-8")
problems = []

for folder, pattern in (("app/src/main/cpp", "*.cpp"), ("app/src/main/java/com/roomlidar/app", "*.java"), ("tests", "*.cpp")):
    for f in sorted((root / folder).glob(pattern)):
        if f"`{f.name}`" not in readme:
            problems.append(f"{folder}/{f.name} is not described")
for name in set(re.findall(r"`(\w+\.(?:cpp|java))`", readme)):
    if not any(root.glob(f"app/src/main/**/{name}")) and not (root / "tests" / name).exists():
        problems.append(f"{name} is described but does not exist")
for link in re.findall(r"\]\((?!https?:|#)([^)#]+)", readme):
    if not (root / link).exists():
        problems.append(f"broken link: {link}")
version = re.search(r'versionName "([^"]+)"', (root / "app/build.gradle").read_text()).group(1)
if f"**Version {version}**" not in readme:
    problems.append(f"the app is version {version}, but the README does not say **Version {version}**")

for p in problems:
    print("README:", p)
sys.exit(1 if problems else 0)
