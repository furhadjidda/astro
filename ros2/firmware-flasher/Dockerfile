FROM python:3.12-slim
RUN pip install --no-cache-dir west==1.5.0 esptool==5.6.0 PyYAML packaging jsonschema pykwalify pyusb
WORKDIR /firmware
ENV ZEPHYR_BASE=/firmware/zephyr
COPY manifest.json flash.py ./
COPY .west/ ./.west/
COPY west/ ./west/
COPY zephyr/ ./zephyr/
COPY build/ ./build/
RUN python3 /firmware/flash.py --check
ENTRYPOINT ["python3", "/firmware/flash.py"]
