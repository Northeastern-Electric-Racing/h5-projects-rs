# zenohui (the Zenoh TUI in the NER mqttui repo) built from a local checkout.
# Build context is the mqttui repo (MQTTUI_DIR in compose.yaml, default ../../mqttui).
# zenohui.Dockerfile.dockerignore keeps that repo's target/ out of the build context.

FROM rust:1-bookworm AS builder
WORKDIR /src
COPY . .
RUN --mount=type=cache,target=/usr/local/cargo/registry \
    --mount=type=cache,target=/src/target \
    cargo build --release --bin zenohui && cp target/release/zenohui /usr/local/bin/zenohui

FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates \
 && rm -rf /var/lib/apt/lists/*
COPY --from=builder /usr/local/bin/zenohui /usr/local/bin/zenohui
ENV TERM=xterm-256color
ENTRYPOINT ["zenohui"]
