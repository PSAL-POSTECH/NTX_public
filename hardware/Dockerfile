# Tools of the hardware part: logic synthesis, timing and power analysis, gate-level simulation.
#   Pins the tool versions used for the paper: OSS CAD Suite 2026-03-30 (Yosys 0.63+179,
#   Icarus Verilog 14.0-devel), OpenROAD 26Q1-951-g6975124cf2 and ASAP7 asap7sc7p5t_28
#   at a fixed commit. The base image is pinned by digest.
#   The image contains only the tools; the repository is mounted at run time.
#   Build (from the repository root):  docker build -t ntx-rtl hardware/
#   Run:                               NTX_IMAGE=ntx-rtl ./scripts/docker_run.sh hardware/run_table2.sh
FROM ubuntu:24.04@sha256:562111b88caa79c71391c0c4d3c2114a7d5c35915c20561fd893cb1e07929e6b

ARG OSS_CAD_TAG=2026-03-30
ARG OSS_CAD_FILE=20260330
ARG ASAP7_COMMIT=f970bd3c3292b79ae4d022a3ec80533534614066

RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ca-certificates curl git p7zip-full python3 g++ make \
 && rm -rf /var/lib/apt/lists/*

# OpenROAD (E2, E3), shipped as a Debian package of the exact build used for the paper.
COPY env/openroad_26Q1-951-g6975124cf2_amd64.deb /tmp/
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends /tmp/openroad_26Q1-951-g6975124cf2_amd64.deb \
 && rm -rf /var/lib/apt/lists/* /tmp/*.deb

# OSS CAD Suite: Yosys and Icarus Verilog. Other Yosys versions map the design differently.
RUN curl -fsSL https://github.com/YosysHQ/oss-cad-suite-build/releases/download/${OSS_CAD_TAG}/oss-cad-suite-linux-x64-${OSS_CAD_FILE}.tgz \
    | tar -xz -C /opt

# ASAP7 standard cells: only LIB/NLDM, LEF, techlef_misc and the Verilog cell models (gate-level simulation of E3) are needed
# (the full repository is ~3.5 GB).
COPY scripts/merge_asap7_libs.py /tmp/merge_asap7_libs.py
RUN git clone --filter=blob:none --no-checkout https://github.com/The-OpenROAD-Project/asap7sc7p5t_28.git /opt/asap7/asap7sc7p5t_28 \
 && cd /opt/asap7/asap7sc7p5t_28 \
 && git sparse-checkout set LIB/NLDM LEF techlef_misc Verilog \
 && git checkout -q ${ASAP7_COMMIT} \
 && cd LIB/NLDM \
 && for f in SIMPLE_RVT_TT_nldm_211120 AO_RVT_TT_nldm_211120 OA_RVT_TT_nldm_211120 \
             INVBUF_RVT_TT_nldm_220122 SEQ_RVT_TT_nldm_220123; do \
      7z x -y "asap7sc7p5t_${f}.lib.7z" >/dev/null; done \
 && python3 /tmp/merge_asap7_libs.py --lib-dir . >/dev/null \
 && echo "e83b393f0e1c5033a6ee3c14981a51e6  asap7sc7p5t_COMB_RVT_TT_merged.lib" > /tmp/lib.md5 \
 && echo "a64111a88741e63533e499f50629853f  asap7sc7p5t_FULL_RVT_TT_merged.lib" >> /tmp/lib.md5 \
 && md5sum -c /tmp/lib.md5 \
 && rm -rf /opt/asap7/asap7sc7p5t_28/.git *.7z

ENV YOSYS=/opt/oss-cad-suite/bin/yosys \
    OPENROAD=/usr/bin/openroad \
    IVERILOG_DIR=/opt/oss-cad-suite/bin \
    ASAP7=/opt/asap7

WORKDIR /ntx-artifact
CMD ["bash"]
