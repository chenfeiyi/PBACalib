# PBACalib (RAL 2023) - MATLAB calibration run headless in GNU Octave 9.4.
#
# Build:
#   docker build -t osrr/chenfeiyi__pbacalib:demo --progress=plain .
# Run (sample data from the authors' Google Drive, ~620 MB for real/scene2 +
# simu/noise-0.01/0.02; fetched into the mounted dir if missing):
#   docker run --rm --name osrr_pbacalib -v /path/to/pbacalib_data:/data \
#       osrr/chenfeiyi__pbacalib:demo            # real/scene2 + simu/noise-0.02
#   docker run --rm ... osrr/chenfeiyi__pbacalib:demo real   # only real scene2
#   docker run --rm ... osrr/chenfeiyi__pbacalib:demo simu noise-0.01
# Output: estimated LiDAR->camera extrinsic, plane-induced reprojection error
# before/after, error vs. ground truth (simu), projection PNGs in /data/out,
# and "[demo] RESULT: PASS|FAIL".
# The ROS 1 data-collection tools are built separately: docker/Dockerfile.ros
FROM gnuoctave/octave:9.4.0
SHELL ["/bin/bash", "-c"]
# statistics (knnsearch/rangesearch); 1.7.3 is the last release for Octave 9
RUN octave-cli --eval "pkg install https://github.com/gnu-octave/statistics/archive/refs/tags/release-1.7.3.tar.gz" && \
    octave-cli --eval "pkg load statistics; assert(exist('knnsearch')>0 && exist('rangesearch')>0)"
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip && \
    rm -rf /var/lib/apt/lists/* && pip3 install --no-cache-dir --break-system-packages gdown==5.2.0
COPY matlab /opt/PBACalib/matlab
COPY docker/octave_shims /opt/octave_shims
COPY docker/run_calib.m docker/run_demo.sh docker/fetch_data.sh docker/data_files.txt /opt/demo/
WORKDIR /opt/demo
ENTRYPOINT ["bash", "/opt/demo/run_demo.sh"]
