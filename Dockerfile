# SPDX-License-Identifier: GPL-3.0-or-later
# Tools only: mount the contributor's current checkout at /src.
FROM ubuntu:26.04@sha256:d66b366dac61b575bee2aef07e9c26e8070096fbe84a3d4d3eb0da069b5d76db
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates cmake ninja-build g++-14 clang-19 git \
    && rm -rf /var/lib/apt/lists/*
ENV CXX=g++-14
WORKDIR /src
ENTRYPOINT ["cmake"]
CMD ["-P", "tools/test.cmake"]
