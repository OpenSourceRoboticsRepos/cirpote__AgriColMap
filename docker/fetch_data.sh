#!/bin/bash
# Downloads the "Soybean Dataset" (Soybean-AgriColMap.tar.xz, 203 MB, Google Drive id from the README)
# into /agricolmap/maps unless it is already there (e.g. bind-mounted with -v <dir>:/agricolmap/maps).
set -e
M=/agricolmap/maps
if [ -f $M/20180524-mavic-uav-soybean-eschikon/point_cloud.ply ]; then exit 0; fi
ID=1Bc1u1LZ8fGGhN1UyBvyJS-OGJt4XzMUS
echo "[fetch] downloading Soybean dataset (203 MB) ..."
curl -fL -o /tmp/soy.tar.xz "https://drive.usercontent.google.com/download?id=${ID}&export=download&confirm=t"
tar xJf /tmp/soy.tar.xz -C $M --exclude='*.pcd'
rm -f /tmp/soy.tar.xz
