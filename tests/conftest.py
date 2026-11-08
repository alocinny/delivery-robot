from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
for package in ROOT.joinpath('src').iterdir():
    if package.is_dir() and (package / package.name / '__init__.py').is_file():
        sys.path.insert(0, str(package))
