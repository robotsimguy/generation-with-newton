"""Hash the frozen stage and its resolved dependencies."""

from pathlib import Path
from pxr import UsdUtils
import argparse
import hashlib
import json
import os

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("stage", type=Path)
parser.add_argument("mapping", type=Path)
parser.add_argument("manifest", type=Path)
args = parser.parse_args()
root = args.stage.resolve()
layers, assets, missing = UsdUtils.ComputeAllDependencies(str(root))
files = {
    root,
    args.mapping.resolve(),
    *(Path(l.realPath) for l in layers if l.realPath),
    *(Path(x) for x in assets if Path(x).is_file()),
}
doc = {"dependencies": {}, "unresolved": list(missing)}
for path in sorted(files):
    with path.open("rb") as file:
        doc["dependencies"][os.path.relpath(path, root.parent)] = hashlib.file_digest(
            file, "sha256"
        ).hexdigest()
result = json.dumps(doc, indent=2) + "\n"
if args.manifest.exists():
    assert args.manifest.read_text() == result, (
        "The frozen candidate or its composed dependencies changed"
    )
else:
    args.manifest.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.write_text(result)
print(len(files), "files hashed", len(missing), "unresolved")
