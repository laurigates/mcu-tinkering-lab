FROM ghcr.io/astral-sh/uv:0.13.5-python3.12-trixie-slim

WORKDIR /app
ENV UV_COMPILE_BYTECODE=1 UV_LINK_MODE=copy PYTHONUNBUFFERED=1
COPY pyproject.toml uv.lock README.md ./
RUN uv sync --frozen --no-dev --no-install-project
COPY src ./src
RUN uv sync --frozen --no-dev \
    && install -d -o 10001 -g 10001 -m 700 /data /shared
ENV PATH="/app/.venv/bin:$PATH" TEUVO_DATA_DIR=/data TEUVO_SHARED_DIR=/shared TEUVO_FEES_FILE=/fees.toml

USER 10001:10001
ENTRYPOINT ["teuvo-concierge"]
