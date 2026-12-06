#!/bin/bash
# Export the 3D map of an RTAB-Map database (~/maps/<name>.db) for 3D viewers.
#
#   ros2 run agv_map3d export_map3d.sh <name>            # dense coloured cloud  -> ~/maps/<name>_cloud.ply
#   ros2 run agv_map3d export_map3d.sh <name> --mesh     # also a textured mesh  -> ~/maps/<name>_mesh.obj/.mtl/.jpg
#
# Options: --decimation N (1 = every depth pixel, default 1), --voxel M (one point per
# M-metre cube, default 0.01), --max-range M (default 3.5: Kinect v1 depth is poor
# farther), --maps DIR (default ~/maps). Open the files in CloudCompare or MeshLab.
# Run it after the mapping has been stopped (Ctrl+C on rtabmap.launch.py), so the
# database is closed. On the Pi: ~10 s for the cloud, ~30 s for the mesh.
set -e
usage() { sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

[ $# -ge 1 ] && [[ $1 != -* ]] || usage
name=$1; shift
mesh=false; decimation=1; voxel=0.01; max_range=3.5; maps=~/maps
while [ $# -gt 0 ]; do
  case $1 in
    --mesh) mesh=true ;;
    --decimation) decimation=$2; shift ;;
    --voxel) voxel=$2; shift ;;
    --max-range) max_range=$2; shift ;;
    --maps) maps=$2; shift ;;
    *) usage ;;
  esac
  shift
done

db=$maps/$name.db
[ -f "$db" ] || { echo "no database $db" >&2; exit 1; }
# Refuse while an rtabmap process still has this database open.
db_real=$(readlink -f "$db")
for pid in $(pgrep -x rtabmap); do
  if ls -l /proc/"$pid"/fd 2>/dev/null | grep -qF -- "$db_real"; then
    echo "RTAB-Map is still writing $db: stop rtabmap.launch.py first (Ctrl+C)" >&2; exit 1
  fi
done

# rtabmap-export names its files <output>_cloud.ply / <output>_mesh.obj
common=(--decimation "$decimation" --voxel "$voxel" --max_range "$max_range"
        --output "$name" --output_dir "$maps")
log=$(mktemp)
trap 'rm -f "$log"' EXIT

echo "cloud: decimation $decimation, voxel $voxel m, max range $max_range m ..."
rtabmap-export --cloud "${common[@]}" "$db" >"$log" 2>&1 || { tail -5 "$log"; exit 1; }
grep -oE '\(([0-9]+) points\)' "$log" | tail -1 | sed "s|^|  $maps/${name}_cloud.ply |"

if $mesh; then
  echo "textured mesh (texture 4096 px) ..."
  rtabmap-export --mesh --texture --texture_size 4096 "${common[@]}" "$db" >"$log" 2>&1 || { tail -5 "$log"; exit 1; }
  grep -oE '\(([0-9]+) vertices\)' "$log" | tail -1 | sed "s|^|  $maps/${name}_mesh.obj |"
fi
