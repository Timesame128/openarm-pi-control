import os
import importlib.metadata as md

import openarm_driver


print("=" * 70)
print("OPENARM DRIVER CHECK")
print("=" * 70)

print("\n1. openarm-driver version")

try:
    print(md.version("openarm-driver"))
except Exception as e:
    print("ERROR:", e)


print("\n2. openarm_driver package path")

package_dir = os.path.dirname(
    openarm_driver.__file__
)

print(package_dir)


print("\n3. Search config YAML files")

config_files = []

for root, dirs, files in os.walk(package_dir):
    for filename in files:
        if filename.endswith((".yaml", ".yml")):
            full_path = os.path.join(
                root,
                filename,
            )

            config_files.append(
                full_path
            )


for path in sorted(config_files):
    print(path)


print("\n4. Matching OpenArm cell configs")

keywords = [
    "openarm_cell_higher_pd_zero_offset",
    "openarm_cell_higher_pd",
    "openarm_cell",
]

matched = []

for path in sorted(config_files):
    name = os.path.basename(path)

    if any(
        keyword in name
        for keyword in keywords
    ):
        matched.append(path)


if not matched:
    print("No matching config YAML found.")

else:
    for path in matched:
        print("\n" + "=" * 70)
        print("FILE:")
        print(path)
        print("=" * 70)

        try:
            with open(
                path,
                "r",
                encoding="utf-8",
            ) as f:
                print(f.read())

        except Exception as e:
            print(
                "READ ERROR:",
                repr(e),
            )
