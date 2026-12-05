# AgriColMap (RA-L 2019) - aerial/ground 3D map registration, replication image.
#
# Ubuntu 18.04 with PCL 1.8.1 from apt and OpenCV 3.4.16 + contrib (xfeatures2d/DAISY, as the
# README asks for 'OpenCV > 3.2.0 with extra modules') built from source, yaml-cpp, Eigen 3.3. The srrg_core submodule (only srrg_kdtree is used) is
# cloned at the pinned commit. A headless copy of registration_node (no PCL viewer, no
# cv::imshow) is added to the build; upstream files are untouched in the repo.
#
# Build:  docker build --progress=plain -t osrr/cirpote__agricolmap:demo .
# Run:    docker run --rm --name osrr_agricolmap osrr/cirpote__agricolmap:demo
#         (downloads the 203 MB Soybean dataset at start; to reuse a local copy:
#          -v /path/to/extracted/maps:/agricolmap/maps)
#         env: ROWS="3 4 5" NOISE="10 100 50" (scale %, transl cm, yaw deg*10), EXP_ID=2
# Output: per-row angle/scale/translation errors vs ground truth and "[demo] RESULT: PASS|PARTIAL|FAIL".
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates curl xz-utils \
        libpcl-dev libyaml-cpp-dev libgtk2.0-dev libpng-dev libjpeg-dev pkg-config libeigen3-dev \
        libboost-all-dev python3 python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# OpenCV 3.4 + opencv_contrib (xfeatures2d / DAISY): Ubuntu 18.04's libopencv-contrib-dev
# ships without xfeatures2d, so build a minimal OpenCV from source.
ARG OPENCV_VERSION=3.4.16
RUN mkdir /tmp/ocv && cd /tmp/ocv \
    && curl -fsSL https://github.com/opencv/opencv/archive/${OPENCV_VERSION}.tar.gz | tar xz \
    && curl -fsSL https://github.com/opencv/opencv_contrib/archive/${OPENCV_VERSION}.tar.gz | tar xz \
    && mkdir build && cd build \
    && cmake ../opencv-${OPENCV_VERSION} -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DOPENCV_EXTRA_MODULES_PATH=/tmp/ocv/opencv_contrib-${OPENCV_VERSION}/modules \
         -DBUILD_LIST=core,imgproc,imgcodecs,highgui,features2d,flann,calib3d,xfeatures2d,video,videoio,ml,objdetect,photo,shape,stitching,superres,videostab \
         -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DWITH_CUDA=OFF -DWITH_IPP=OFF \
    && make -j"$(nproc)" > /tmp/ocv.log 2>&1 || (tail -50 /tmp/ocv.log; exit 1) \
    && make install > /dev/null && ldconfig && cd / && rm -rf /tmp/ocv

COPY . /agricolmap
WORKDIR /agricolmap

# srrg_core submodule at the commit pinned by the superproject
RUN rm -rf srrg_core && git clone https://gitlab.com/srrg-software/srrg_core.git srrg_core \
    && cd srrg_core && git checkout 5c6ae0b1cd9f33f40849604458568b56e48f1476

# headless registration node (copy of src/node/registration_node.cpp without the viewer)
RUN cp docker/registration_node_headless.cpp src/node/ \
    && printf '\nadd_executable(registration_node_headless registration_node_headless.cpp)\ntarget_link_libraries(registration_node_headless pointcloud_aligner_lib yaml-cpp visualizer_lib)\n' >> src/node/CMakeLists.txt

RUN mkdir -p build && cd build && cmake .. \
    && (make -j"$(nproc)" -k > /tmp/make.log 2>&1 || (grep -B3 -A8 'error' /tmp/make.log | head -150; exit 1)) \
    && ls -la /agricolmap/bin && test -x /agricolmap/bin/registration_node_headless

CMD ["/agricolmap/docker/run_demo.sh"]
