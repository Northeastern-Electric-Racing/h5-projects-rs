# Renode runtime image shared by every h5-projects-rs board.
#
# The image holds Renode and defmt-print only. Firmware ELFs and the renode/
# scripts and models are mounted from the host at run time (see compose.yaml),
# so rebuilding firmware or editing a model never needs an image rebuild.

# ---- defmt-print (decodes the boards' defmt UART stream) ----
FROM rust:1-slim-bookworm AS defmt-print
ARG DEFMT_PRINT_VERSION=1.0.0
RUN cargo install defmt-print --locked --version "${DEFMT_PRINT_VERSION}"

# ---- runtime ----
FROM debian:bookworm-slim

# Pinned to the build used for developing the custom models in renode/.
# The custom .cs models are compiled against this Renode's API, so bump it deliberately.
ARG RENODE_BUILD=1.17.1+20261213git9635e0025
ARG RENODE_URL=https://builds.renode.io/renode-${RENODE_BUILD}.linux-portable.tar.gz

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl iproute2 kmod can-utils netcat-openbsd \
 && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /opt/renode \
 && curl -fsSL "${RENODE_URL}" | tar -xz -C /opt/renode --strip-components=1 \
 && ln -s /opt/renode/renode /usr/local/bin/renode

COPY --from=defmt-print /usr/local/cargo/bin/defmt-print /usr/local/bin/defmt-print
COPY entrypoint.sh /usr/local/bin/board-entrypoint
RUN chmod +x /usr/local/bin/board-entrypoint

ENTRYPOINT ["board-entrypoint"]
