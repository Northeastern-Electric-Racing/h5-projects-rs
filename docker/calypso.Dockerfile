# Calypso (CAN -> Zenoh decoder) built from a local checkout, so it decodes with your local
# Odyssey-Definitions. Build context is the Calypso repo (CALYPSO_DIR in compose.yaml, default ../../Calypso).
# Unlike Calypso's own Dockerfile this builds only the `calypso` binary (no calypso-sim) and caches cargo
# between builds, so a definitions change rebuilds in about a minute.

FROM rust:1-bookworm AS builder
RUN apt-get update && apt-get install -y --no-install-recommends libssl-dev build-essential cmake \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY . .
RUN --mount=type=cache,target=/usr/local/cargo/registry \
    --mount=type=cache,target=/src/target \
    cargo build --release --bin calypso && cp target/release/calypso /usr/local/bin/calypso

FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends openssl ca-certificates can-utils \
 && rm -rf /var/lib/apt/lists/*
COPY --from=builder /usr/local/bin/calypso /usr/local/bin/calypso
ENTRYPOINT ["calypso"]
