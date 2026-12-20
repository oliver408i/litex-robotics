# nextpnr-himbaechel (xilinx) rebuilt with its Python API, same pinned commit.
# Enables --pre-place/--pre-route scripts: region constraints (floorplanning)
# and placement dumps (tools/floorplan_dump.py-style). Everything else unchanged.
FROM localhost/openxc7-scala:latest
COPY src /src
WORKDIR /build
RUN sed -i 's/-DBUILD_PYTHON=OFF/-DBUILD_PYTHON=ON/' /src/toolchain-sources-builder.sh \
    && grep -q "BUILD_PYTHON=ON" /src/toolchain-sources-builder.sh \
    && INSTALL_PREFIX=/opt/openxc7 JOBS=20 /src/toolchain-sources-builder.sh nextpnr \
    && rm -rf /build
WORKDIR /work
