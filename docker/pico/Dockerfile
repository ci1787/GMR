FROM ubuntu:22.04 AS package
COPY pc-service.deb /tmp/pc-service.deb
RUN dpkg-deb -x /tmp/pc-service.deb /extracted

FROM ubuntu:22.04
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates libglib2.0-0 python3 python3-pip \
    && python3 -m pip install --no-cache-dir --only-binary=:all: xrobotoolkit-sdk==1.1.0 \
    && rm -rf /var/lib/apt/lists/*
COPY --from=package /extracted/opt/apps/roboticsservice /opt/apps/roboticsservice
COPY pico_live_streaming.py /app/pico_live_streaming.py
COPY start-pico.sh /app/start-pico.sh
ENTRYPOINT ["/bin/bash", "/app/start-pico.sh"]
CMD ["--forward", "127.0.0.1", "--port", "9764"]
