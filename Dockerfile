# MCU Tinkering Lab - ESP-IDF Development Container
#
# The first stage strips /opt/esp in the official image down to what the build
# arguments ask for (tools/docker/strip-idf.sh); the second copies it onto
# plain Ubuntu. Deleting files in a later layer would not make the image any
# smaller, so the copy is what makes it small. Measurements: issue #1397.

FROM espressif/idf:v5.5.6 AS idf

# Chips to keep tools for; a RISC-V chip keeps the RISC-V libraries and gdb.
ARG IDF_TARGETS=esp32,esp32s3
# 1 keeps the RISC-V libraries for the S2/S3 ULP-RISC-V coprocessor.
ARG WITH_ULP_RISCV=0
# 1 keeps picolibc (CONFIG_LIBC_PICOLIBC) in both toolchains.
ARG WITH_PICOLIBC=0
# 1 keeps the QEMU emulators.
ARG WITH_QEMU=0

COPY tools/docker/strip-idf.sh /tmp/strip-idf.sh
RUN IDF_TARGETS="${IDF_TARGETS}" WITH_ULP_RISCV="${WITH_ULP_RISCV}" \
    WITH_PICOLIBC="${WITH_PICOLIBC}" WITH_QEMU="${WITH_QEMU}" \
    bash /tmp/strip-idf.sh

# The release espressif/idf:v5.5.6 is built on. Its Python venv in
# /opt/esp/python_env needs the same Python (3.12).
FROM ubuntu:24.04

LABEL description="ESP-IDF build environment for mcu-tinkering-lab"

# What a build runs outside /opt/esp. The component manager downloads over
# HTTPS (ca-certificates), and openocd links libusb. The venv's python links
# to /usr/bin/python, which Espressif's image also creates.
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates \
        ccache \
        git \
        libusb-1.0-0 \
        make \
        ninja-build \
        python3 \
    && rm -rf /var/lib/apt/lists/* \
    && update-alternatives --install /usr/bin/python python /usr/bin/python3 10

COPY --from=idf /opt/esp /opt/esp

ENV IDF_PATH=/opt/esp/idf \
    IDF_TOOLS_PATH=/opt/esp \
    IDF_PYTHON_CHECK_CONSTRAINTS=no \
    IDF_CCACHE_ENABLE=1

# Create a non-root user matching the host UID/GID so build outputs in the
# bind-mounted workspace are owned by the developer, not root. See issue #318.
#
# Common collisions to handle:
#   * macOS `id -g` returns 20, which collides with Ubuntu's `dialout` group.
#   * UID/GID 1000 is claimed by Ubuntu's `ubuntu` user.
# When the requested GID/UID already exists we reuse that group/user instead
# of failing the build.
ARG USER_UID=1000
ARG USER_GID=1000
RUN set -eux; \
    if getent group "${USER_GID}" >/dev/null; then \
        groupmod --new-name dev "$(getent group "${USER_GID}" | cut -d: -f1)" || true; \
    else \
        groupadd --gid "${USER_GID}" dev; \
    fi; \
    if getent passwd "${USER_UID}" >/dev/null; then \
        existing_user="$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
        usermod --login dev --home /home/dev --move-home --shell /bin/bash --gid "${USER_GID}" "${existing_user}" 2>/dev/null \
            || usermod --home /home/dev --shell /bin/bash --gid "${USER_GID}" "${existing_user}"; \
    else \
        useradd --create-home --uid "${USER_UID}" --gid "${USER_GID}" --shell /bin/bash dev; \
    fi; \
    install -d -o "${USER_UID}" -g "${USER_GID}" /home/dev /home/dev/.cache; \
    # The component manager writes /opt/esp/root_managed_components during
    # every build; nothing else under /opt/esp needs to be writable.
    install -d -o "${USER_UID}" -g "${USER_GID}" /opt/esp/root_managed_components; \
    chown -R "${USER_UID}:${USER_GID}" /home/dev

WORKDIR /workspace

# Configure git to trust the workspace directory for both root (image build)
# and the dev user (runtime).
RUN git config --global --add safe.directory /workspace
USER dev
RUN git config --global --add safe.directory /workspace

ENV HOME=/home/dev
ENV PATH="${IDF_PATH}/tools:${PATH}"

ENTRYPOINT ["/opt/esp/entrypoint.sh"]
CMD ["/bin/bash"]
