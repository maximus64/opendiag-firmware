# Debian Bookworm supplies an MSVCRT MinGW runtime. Keep the compiler and SDK pinned, for both
# the i686 (32-bit) and x86_64 (64-bit) targets. The x86_64 pins are the versions the Bookworm
# archive offers for the same source packages as the i686 ones (read with apt-cache policy).
# tools/docker_build.sh runs the host tests with the native toolchain before it packages, so a
# failing test stops the package; coverage is reported by the CI coverage job, not here.
FROM debian:bookworm-slim@sha256:5ae3c39ebd15e229dcedd5cee596b2497182493d41ff162e824ba13fc1b2b867

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    python3 \
    python3-protobuf \
    protobuf-compiler \
    gcc-mingw-w64-i686-win32=12.2.0-14+deb12u1+25.2+b1 \
    g++-mingw-w64-i686-win32=12.2.0-14+deb12u1+25.2+b1 \
    gcc-mingw-w64-i686-win32-runtime=12.2.0-14+deb12u1+25.2+b1 \
    mingw-w64-i686-dev=10.0.0-3 \
    mingw-w64-common=10.0.0-3 \
    binutils-mingw-w64-i686=2.40-2+10.4     gcc-mingw-w64-x86-64-win32=12.2.0-14+deb12u1+25.2+b1     g++-mingw-w64-x86-64-win32=12.2.0-14+deb12u1+25.2+b1     gcc-mingw-w64-x86-64-win32-runtime=12.2.0-14+deb12u1+25.2+b1     mingw-w64-x86-64-dev=10.0.0-3     binutils-mingw-w64-x86-64=2.40-2+10.4 \
    && rm -rf /var/lib/apt/lists/*

# release (default) or debug. A debug build uses -Og -g and keeps symbols, so a crash in the DLL can be
# mapped to source lines. Set it with OPENDIAG_CONFIG=debug docker compose run --rm --build j2534-driver.
ARG OPENDIAG_CONFIG=release
ENV OPENDIAG_CONFIG=${OPENDIAG_CONFIG}

WORKDIR /project
COPY . .
