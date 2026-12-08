-- Runs once, when the database is first created.
-- Grafana connects as grafana_reader, which can only read the exported runs.
CREATE ROLE grafana_reader LOGIN PASSWORD 'grafana_reader';
CREATE SCHEMA IF NOT EXISTS benchpilot AUTHORIZATION benchpilot;
GRANT USAGE ON SCHEMA benchpilot TO grafana_reader;
GRANT SELECT ON ALL TABLES IN SCHEMA benchpilot TO grafana_reader;
ALTER DEFAULT PRIVILEGES FOR ROLE benchpilot IN SCHEMA benchpilot GRANT SELECT ON TABLES TO grafana_reader;
