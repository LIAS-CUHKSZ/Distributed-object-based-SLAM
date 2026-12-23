# DInCIKF: distributed invariant Kalman filter for object-level multi-robot SLAM.
# Runs the authors' MATLAB live scripts (main1.mlx, main2.mlx) in GNU Octave,
# without display and without MATLAB.
#
# Build (needs BuildKit; about 4.6 GB with the base image):
#   docker build -t dincikf:demo .
# Run (CPU only; about 4 minutes and 4 GB of memory):
#   docker run --rm dincikf:demo
# All the methods of Table I (about 30 minutes, 6 GB of memory):
#   docker run --rm dincikf:demo full
# Table I with the CI weight that gives its values (about 6 minutes):
#   docker run --rm dincikf:demo table1
# YCB-Video sequence 39, with the FoundationPose estimates (about 1 minute):
#   docker run --rm dincikf:demo seq39
# Keep the error curves: add -v "$PWD/out:/out" -e DINCI_OUT=/out
# (the folder must be writable for user 1001).
FROM gnuoctave/octave:9.4.0

ENV OMP_NUM_THREADS=2
WORKDIR /opt/dincikf

COPY matlab_scripts/CI CI
COPY matlab_scripts/EKF EKF
COPY matlab_scripts/InEKF InEKF
COPY matlab_scripts/Evaluation Evaluation
COPY matlab_scripts/ObjectPoseFusion ObjectPoseFusion
COPY matlab_scripts/Tools Tools
COPY matlab_scripts/gendata_helper/IMU_gendata.m gendata_helper/
COPY matlab_scripts/main1.mlx matlab_scripts/main2.mlx ./
COPY matlab_scripts/dataset/data_6666.mat matlab_scripts/dataset/cooldata.mat dataset/
COPY matlab_scripts/dataset/ycbvnimu7.mat matlab_scripts/dataset/ycbvnimu22.mat matlab_scripts/dataset/ycbvnimu27f.mat matlab_scripts/dataset/ycbvnimu39.mat dataset/
COPY matlab_scripts/TestResults/data_6666/data_6666rmse.pdf reference/
COPY docker /opt/docker

RUN python3 /opt/docker/mlx2m.py . . \
 && useradd --uid 1001 --create-home demo \
 && mkdir -p realdataresults TestResults \
 && chown -R demo /opt/dincikf

USER demo
ENTRYPOINT ["bash", "/opt/docker/demo.sh"]
CMD ["quick"]
