# syntax=docker/dockerfile:1
# ---- Stage 1: build the C++ solver library and CLI -------------------------
FROM gcc:12-bookworm AS builder
WORKDIR /src
COPY cpp/include ./cpp/include
COPY cpp/src ./cpp/src
RUN mkdir -p /out \
    && g++ -std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter -fPIC -shared \
         -I cpp/include \
         cpp/src/bearing_api.cpp cpp/src/bearing_core.cpp \
         -o /out/libbearing.so \
    && g++ -std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter \
         -I cpp/include \
         cpp/src/cli.cpp cpp/src/bearing_api.cpp cpp/src/bearing_core.cpp \
         -o /out/bearing_cli

# ---- Stage 2: stdlib-only Python web service ------------------------------
FROM python:3.11-slim-bookworm AS runtime
RUN apt-get update \
    && apt-get install -y --no-install-recommends libstdc++6 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY --from=builder /out/libbearing.so /app/lib/libbearing.so
COPY --from=builder /out/bearing_cli /app/bin/bearing_cli
COPY server ./server
RUN mkdir -p /app/data
ENV BEARING_LIB=/app/lib/libbearing.so \
    BEARING_CLI=/app/bin/bearing_cli \
    BEARING_DATA=/app/data/state.json \
    BEARING_PORT=8080 \
    PYTHONUNBUFFERED=1
EXPOSE 8080
HEALTHCHECK --interval=10s --timeout=4s --start-period=20s --retries=6 \
    CMD python -c "import urllib.request,sys; r=urllib.request.urlopen('http://127.0.0.1:8080/api/health',timeout=3); sys.exit(0 if r.status==200 else 1)"
CMD ["python", "/app/server/app.py"]
