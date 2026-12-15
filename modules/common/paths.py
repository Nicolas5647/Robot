import os
from pathlib import Path

ROOT = str(Path(__file__).parent.joinpath("../..").resolve())
DATA = os.path.join(ROOT, 'data')
MESHES = os.path.join(DATA, 'meshes') + '/'
