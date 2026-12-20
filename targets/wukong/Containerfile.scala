# Scala/SpinalHDL layer on top of the openXC7 image, for generating VexiiRiscv
# netlists (LiteX runs `sbt runMain vexiiriscv.soc.litex...`). SpinalHDL needs
# JDK 21; Fedora's Java 25 cannot build it. Caches live in a host mount.
FROM localhost/openxc7:latest
RUN apt-get update && apt-get install -y --no-install-recommends openjdk-21-jdk-headless device-tree-compiler \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL https://github.com/sbt/sbt/releases/download/v1.10.7/sbt-1.10.7.tgz \
    | tar -xz -C /opt && ln -s /opt/sbt/bin/sbt /usr/local/bin/sbt
ENV JAVA_HOME=/usr/lib/jvm/java-21-openjdk-amd64
