# Build and run environment for the NTX gem5 model.
#
# The image contains only the toolchain and libraries; the repository is mounted
# into the container at run time (see scripts/docker_run.sh), so builds and
# simulation outputs stay on the host.
#
#   docker build . -t ntx-gem5
#
# Ubuntu 22.04 provides GCC 11.4 and Python 3.10, the versions used to build the
# simulator binary that produced the paper results.
FROM ubuntu:22.04@sha256:0e0a0fc6d18feda9db1590da249ac93e8d5abfea8f4c3c0c849ce512b5ef8982

ENV DEBIAN_FRONTEND=noninteractive

# gem5 build dependencies. The optional libraries (HDF5, libpng, protobuf,
# tcmalloc, libpcap) are the ones the reference binary links against; gem5
# detects them at configure time, so they must be present to get the same build.
# python3-pydot + graphviz let gem5 write config.dot.{pdf,svg} for each run.
# numpy + matplotlib are used by the result parsing and plotting scripts.
RUN apt-get update && apt-get install -y \
        build-essential m4 scons git pkg-config ca-certificates \
        python3 python3-dev \
        zlib1g-dev libprotobuf-dev protobuf-compiler libprotoc-dev \
        libgoogle-perftools-dev libhdf5-serial-dev libpng-dev libpcap-dev libelf-dev \
        python3-pydot graphviz \
        python3-numpy python3-matplotlib \
        time procps \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ntx-artifact
CMD ["bash"]
