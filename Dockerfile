# ESP-IDF v6.1.1, pinned to the published linux/amd64 image.
FROM espressif/idf:v6.1.1@sha256:e5b767c64fdfdf427aa14cc7aaa15d24caf2f22c78241c5a3ed18150cfa7f05c

WORKDIR /project
COPY . .
