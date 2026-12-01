#!/usr/bin/env bash
set -euo pipefail

# Keep the upstream source and all build artifacts outside the Git source tree.
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=${ROVER_RTABMAP_WORKSPACE:-}
if [[ -z $workspace ]]; then
    candidate=$script_dir
    while [[ $candidate != / ]]; do
        if [[ -d $candidate/src/rover_navigation ]]; then workspace=$candidate; break; fi
        candidate=$(dirname -- "$candidate")
    done
fi
if [[ -z $workspace ]]; then
    printf 'Set ROVER_RTABMAP_WORKSPACE to the ROS workspace containing src/rover_navigation.\n' >&2
    exit 1
fi
cache_dir=${ROVER_RTABMAP_CACHE:-"$workspace/.cache/rtabmap_source"}
source_dir="$cache_dir/0.23.13-humble"
opencv_dir="$cache_dir/opencv-4.5.4"
build_dir=${ROVER_RTABMAP_BUILD:-"$workspace/build/rtabmap_native"}
install_dir=${ROVER_RTABMAP_PREFIX:-"$workspace/install/rtabmap_native"}
upstream_commit=25d2135b266761cfd2c0c1e772775a470802e4b0
patch_file="$script_dir/fixed-map-poses.patch"
patch_sha256=$(sha256sum "$patch_file")
patch_sha256=${patch_sha256%% *}

installed_version=$(dpkg-query -W -f='${Version}' ros-humble-rtabmap)
if [[ $installed_version != 0.23.13-* ]]; then
    printf 'Expected installed RTAB-Map 0.23.13, got %s. Revalidate ABI before building.\n' "$installed_version" >&2
    exit 1
fi

mkdir -p -- "$cache_dir" "$opencv_dir/debs"
if [[ ! -d $source_dir/.git ]]; then
    git clone --depth 1 --branch 0.23.13-humble https://github.com/introlab/rtabmap.git "$source_dir"
fi
if [[ $(git -C "$source_dir" rev-parse HEAD) != "$upstream_commit" ]]; then
    printf 'Unexpected RTAB-Map source commit in %s\n' "$source_dir" >&2
    exit 1
fi
if git -c core.whitespace=cr-at-eol -C "$source_dir" apply --reverse --check "$patch_file" 2>/dev/null; then
    : # Exact patch is already applied, including an interrupted earlier build.
else
    git -c core.whitespace=cr-at-eol -C "$source_dir" apply --check "$patch_file"
    git -c core.whitespace=cr-at-eol -C "$source_dir" apply "$patch_file"
fi
installed_headers_sha256=$(python3 - "$source_dir" "$patch_file" <<'PY'
from pathlib import Path
import hashlib, subprocess, sys
source, patch = map(Path, sys.argv[1:])
paths = ['corelib/include/rtabmap/core/Parameters.h', 'corelib/src/Rtabmap.cpp']
changed = subprocess.check_output(['git', '-C', str(source), 'diff', '--name-only'], text=True).splitlines()
if not set(changed).issubset(paths):
    raise SystemExit('Unexpected upstream source modifications; refusing to build an unverified overlay.')
actual = subprocess.check_output(['git', '-C', str(source), 'diff', '--binary', '--', *paths])
if actual != patch.read_bytes():
    raise SystemExit('Applied source differs from the checked-in native patch.')
for directory, installed in [('corelib/include/rtabmap/core', 'core'), ('utilite/include/rtabmap/utilite', 'utilite')]:
    for header in (source / directory).rglob('*.h'):
        target = Path('/opt/ros/humble/include/rtabmap-0.23/rtabmap') / installed / header.relative_to(source / directory)
        original = header.read_bytes()
        if header.relative_to(source).as_posix() == paths[0]:
            original = subprocess.check_output(['git', '-C', str(source), 'show', 'HEAD:' + paths[0]])
        if not target.exists() or target.read_bytes() != original:
            raise SystemExit(f'Installed RTAB-Map header ABI differs: {target}')
root = Path('/opt/ros/humble/include/rtabmap-0.23/rtabmap')
digest = hashlib.sha256()
for header in sorted(root.rglob('*.h'), key=lambda item: item.relative_to(root).as_posix()):
    digest.update(header.relative_to(root).as_posix().encode('utf-8') + b'\0')
    digest.update(header.read_bytes())
print(digest.hexdigest())
PY
)

# Jetson's system development package is OpenCV 4.8, but ROS RTAB-Map links
# Ubuntu OpenCV 4.5.4. Extract matching headers/CMake files into a private sysroot;
# never install or replace a system package to build this overlay.
if [[ ! -f $opencv_dir/sysroot/usr/lib/aarch64-linux-gnu/cmake/opencv4/OpenCVConfig.cmake ]]; then
    packages=(dev core-dev imgproc-dev imgcodecs-dev calib3d-dev features2d-dev
        flann-dev highgui-dev video-dev videoio-dev photo-dev stitching-dev
        objdetect-dev contrib-dev ml-dev dnn-dev shape-dev superres-dev
        videostab-dev viz-dev videostab4.5d superres4.5d)
    downloads=()
    for package in "${packages[@]}"; do
        if [[ $package == dev ]]; then name=libopencv-dev; else name="libopencv-$package"; fi
        downloads+=("$name=4.5.4+dfsg-9ubuntu4")
    done
    (cd -- "$opencv_dir/debs" && apt-get download "${downloads[@]}")
    for deb in "$opencv_dir/debs/"*.deb; do
        dpkg-deb -x "$deb" "$opencv_dir/sysroot"
    done
fi
python3 - "$opencv_dir" <<'PY'
from pathlib import Path
import sys
base = Path(sys.argv[1]) / 'sysroot/usr/lib/aarch64-linux-gnu'
for library in Path('/usr/lib/aarch64-linux-gnu').glob('libopencv*.so.4.5*d'):
    target = base / library.name
    if not target.exists():
        target.symlink_to(library)
PY
if [[ ! -f $opencv_dir/sysroot/usr/include/dc1394/dc1394.h ]]; then
    (cd -- "$opencv_dir/debs" && apt-get download libdc1394-dev=2.2.6-4)
    for deb in "$opencv_dir/debs/"libdc1394-dev_*.deb; do
        dpkg-deb -x "$deb" "$opencv_dir/sysroot"
    done
fi

cmake -S "$source_dir" -B "$build_dir" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$install_dir" \
    -DCMAKE_PREFIX_PATH=/opt/ros/humble \
    -DOpenCV_DIR="$opencv_dir/sysroot/usr/lib/aarch64-linux-gnu/cmake/opencv4" \
    -DDC1394_INCLUDE_DIRS="$opencv_dir/sysroot/usr/include" \
    -DDC1394_LIBRARIES=/usr/lib/aarch64-linux-gnu/libdc1394.so.25 \
    -DBUILD_TESTING=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_APP=OFF \
    -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DWITH_QT=OFF \
    -DWITH_REALSENSE2=OFF -DWITH_REALSENSE=OFF -DWITH_FREENECT=OFF \
    -DWITH_FREENECT2=OFF -DWITH_K4A=OFF -DWITH_FLYCAPTURE2=OFF \
    -DWITH_ZED=OFF -DWITH_ZEDOC=OFF -DWITH_MYNTEYE=OFF -DWITH_PDAL=OFF \
    -DWITH_OPENGV=OFF -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmp /opt/ros/humble/include/rtabmap-0.23/rtabmap/core/Version.h \
    "$build_dir/corelib/src/include/rtabmap/core/Version.h"
cmake --build "$build_dir" --target rtabmap_core --parallel 1
cmake --install "$build_dir"

python3 - "$source_dir" "$patch_file" "$install_dir" "$installed_version" "$installed_headers_sha256" "$patch_sha256" <<'PY'
import hashlib, json, subprocess, sys
from pathlib import Path
source, patch, prefix = map(Path, sys.argv[1:4])
library = prefix / 'lib/librtabmap_core.so.0.23.13'
headers = Path('/opt/ros/humble/include/rtabmap-0.23/rtabmap')
header_digest = hashlib.sha256()
for header in sorted(headers.rglob('*.h'), key=lambda item: item.relative_to(headers).as_posix()):
    header_digest.update(header.relative_to(headers).as_posix().encode('utf-8'))
    header_digest.update(b'\0')
    header_digest.update(header.read_bytes())
if header_digest.hexdigest() != sys.argv[5]:
    raise SystemExit('Installed RTAB-Map headers changed during the build; refusing to publish the overlay manifest.')
patch_digest = hashlib.sha256(patch.read_bytes()).hexdigest()
actual_patch = subprocess.check_output(['git', '-C', str(source), 'diff', '--binary', '--',
    'corelib/include/rtabmap/core/Parameters.h', 'corelib/src/Rtabmap.cpp'])
if patch_digest != sys.argv[6] or actual_patch != patch.read_bytes():
    raise SystemExit('The native patch changed during the build; rebuild before publishing its manifest.')
manifest = {
    'schema': 1,
    'version': '0.23.13',
    'library': 'lib/librtabmap_core.so.0.23.13',
    'source_commit': subprocess.check_output(['git', '-C', str(source), 'rev-parse', 'HEAD'], text=True).strip(),
    'installed_package': sys.argv[4],
    'patch_sha256': patch_digest,
    'library_sha256': hashlib.sha256(library.read_bytes()).hexdigest(),
    'public_headers_sha256': header_digest.hexdigest(),
    'opencv_version': '4.5.4',
    'parameter': 'RGBD/LocalizationKeepMapPoses',
}
temporary = prefix / '.nativefix.json.tmp'
temporary.write_text(json.dumps(manifest, indent=2) + '\n')
temporary.replace(prefix / 'nativefix.json')
print(f'Built localization overlay: {library}')
PY
