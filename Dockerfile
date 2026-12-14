FROM debian:bookworm-slim AS builder

RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake \
    g++ \
    gcc \
    make \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY . .

RUN cmake -S . -B /build -DCMAKE_BUILD_TYPE=Release -DPHON_BUILD_TESTS=ON \
    && cmake --build /build --parallel \
    && ctest --test-dir /build --output-on-failure \
    && cmake --install /build --prefix /out/usr/local

FROM debian:bookworm-slim

COPY --from=builder /out/usr/local /usr/local
