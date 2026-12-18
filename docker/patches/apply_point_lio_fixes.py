#!/usr/bin/env python3
"""Apply the nav2_hf_1215 Point-LIO PCL 1.15 build fixes after the repo patch.

Usage: apply_point_lio_fixes.py <nav2-hf-root>
Expects <root>/plio/src/point_lio from point_lio_ros2@a8e2d0d + repo patch and
<root>/pcl from the extracted conda-forge pcl-1.15.1 package.
"""
import re
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
source = root / "plio/src/point_lio"
cmake = source / "CMakeLists.txt"
text = cmake.read_text()
marker = "add_executable(pointlio_mapping"
assert marker in text, "unexpected Point-LIO CMakeLists.txt"
if "pcl/include/pcl-1.15" not in text:
    include = f"target_include_directories(pointlio_mapping PRIVATE {root / 'pcl/include/pcl-1.15'})"
    libraries = " ".join(
        str(root / "pcl/lib" / f"libpcl_{name}.so")
        for name in ("filters", "kdtree", "search", "octree", "common")
    )
    lines = [include, f"target_link_libraries(pointlio_mapping {libraries})"]
    out, inserted = [], False
    for line in text.splitlines():
        out.append(line)
        if not inserted and line.startswith(marker):
            out.extend(lines)
            inserted = True
    assert inserted
    cmake.write_text("\n".join(out) + "\n")

laser = source / "src/laserMapping.cpp"
raw = laser.read_text()
raw = raw.replace(
    "pcl::PCDWriter pcd_writer;",
    'throw std::runtime_error("PCD export disabled on nav2_hf_1215");',
)
raw = re.sub(r"pcd_writer\.writeBinary\(.*\);", "// PCD export excluded", raw)
laser.write_text(raw)
