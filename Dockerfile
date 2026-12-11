# The service of Loom (loom.service): commands over HTTP, frames over a WebSocket.
#
#   docker build -t loom-service .
#   docker run --rm -p 8100:8100 loom-service
#
# The image holds Loom with the service extra at the versions of uv.lock, and
# no development tool.
FROM python:3.12-slim AS build
# The physics engine (rust/loom_kernel, D-33) is built from source: a C linker
# and the Rust toolchain are needed in the build stage only.
RUN apt-get update \
    && apt-get install -y --no-install-recommends build-essential curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
RUN curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
ENV PATH="/root/.cargo/bin:$PATH"
RUN pip install --no-cache-dir uv
WORKDIR /app
COPY pyproject.toml uv.lock README.md LICENSE ./
COPY src ./src
COPY rust ./rust
RUN uv sync --locked --no-dev --extra service --no-editable

FROM python:3.12-slim
RUN useradd --create-home loom
COPY --from=build /app/.venv /app/.venv
ENV PATH="/app/.venv/bin:$PATH" PYTHONUNBUFFERED=1
USER loom
EXPOSE 8100
HEALTHCHECK --interval=10s --timeout=3s --start-period=5s --retries=3 \
    CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8100/health', timeout=2)"
CMD ["python", "-m", "loom.service", "--host", "0.0.0.0", "--port", "8100"]
