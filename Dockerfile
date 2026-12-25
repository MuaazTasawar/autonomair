FROM ghcr.io/astral-sh/uv:0.14.0 AS uv

FROM python:3.13-slim-bookworm

# OpenCV's shared libraries
RUN apt-get update \
    && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

ENV PYTHONUNBUFFERED=1 \
    UV_COMPILE_BYTECODE=1 \
    UV_LINK_MODE=copy \
    UV_PYTHON_DOWNLOADS=never \
    PATH="/app/.venv/bin:$PATH"

WORKDIR /app
COPY --from=uv /uv /usr/local/bin/uv

# Dependencies change less often than code, so they get their own layer.
COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --no-dev --no-install-project

COPY README.md LICENSE ./
COPY config ./config
COPY autonomair ./autonomair
RUN uv sync --frozen --no-dev --no-editable

# The simulator is downloaded here on first use; creating it keeps a mounted volume writable.
RUN useradd --create-home --uid 10001 autonomair \
    && install -d -o autonomair -g autonomair /home/autonomair/.dronekit
USER autonomair

# SIGTERM returns the vehicle to launch first, so stop with a generous timeout.
STOPSIGNAL SIGTERM
EXPOSE 5000
ENTRYPOINT ["autonomair"]
CMD ["--help"]
