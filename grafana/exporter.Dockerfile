# The run-log exporter for grafana/docker-compose.yml. Build context: the project folder.
FROM python:3.11-slim
WORKDIR /app
COPY requirements-grafana.txt ./
# pydantic and pyyaml: the exporter reuses BenchPilot's log reader, which imports the plan model
RUN pip install --no-cache-dir -r requirements-grafana.txt "pydantic>=2.6,<3" "pyyaml>=6"
COPY benchpilot ./benchpilot
ENV PYTHONUNBUFFERED=1
CMD ["python", "-m", "benchpilot.metrics", "/runs", "--watch", "10"]
