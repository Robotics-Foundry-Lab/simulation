# The web UI of the feature_manager repository for the simulation. On purpose without the docker command: the
# buttons that start features (in the real robot's domain 0), open a shell or switch off the computer need it.
FROM roberta-sim-ros
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip && rm -rf /var/lib/apt/lists/*
# The same list as feature_manager/requirements.txt
RUN pip install --no-cache-dir docker PyYAML fastapi uvicorn
ENTRYPOINT []
