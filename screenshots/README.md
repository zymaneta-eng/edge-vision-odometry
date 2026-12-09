# Screenshots

### Automated Test Suite Summary (`python -m pytest -q`)

![Automated pytest suite output: 45 passed tests in 6.70s](01_tests.png)

### REST API Execution: `POST /v1/odometry/simulate-step` (6-DoF Telemetry Response)

![Swagger UI POST /v1/odometry/simulate-step request on circular trajectory (step_scale 0.08) returning frame 25 TrackingTelemetry JSON](03_api_call1_post-v1-odometry-simulate-st.png)

### REST API Execution: `GET /v1/odometry/status` (Pipeline State Summary)

![Swagger UI GET /v1/odometry/status response after 25 circular trajectory frames showing TRACKING status, 42 tracked points, and 1.92 m total distance](03_api_call2_get-v1-odometry-status.png)

### Interactive OpenAPI 3.1 Documentation (`/docs`)

![FastAPI Swagger UI listing /v1/odometry/status, /trajectory, /reset, /simulate-step, /stream endpoints and Pydantic v2 schemas](03_api_docs.png)

### CLI Help & Available Commands (`python -m edge_vision_odometry.cli --help`)

![Typer CLI help output displaying benchmark, serve, and info commands](04_cli_1.png)
