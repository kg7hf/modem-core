# SPDX-License-Identifier: GPL-3.0-or-later
# Tools only: mount the contributor's current checkout at /src.
FROM ubuntu:26.04@sha256:a8417def3fc37c2d8cf513fe69ef871d415a45a27847779fae461c5047710edd
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates cmake ninja-build g++-14 clang-19 git \
    && rm -rf /var/lib/apt/lists/*
ENV CXX=g++-14
WORKDIR /src
ENTRYPOINT ["cmake"]
CMD ["-P", "tools/test.cmake"]
