
# Distributed Predictive Maintenance System

## Project Overview

An IoT and Machine Learning-based predictive maintenance system designed to monitor machine conditions, detect abnormalities, predict machine health and remaining useful life (RUL), and perform automated safety shutdowns.

## Key Features

- Real-time sensor monitoring
- Distributed embedded node architecture
- MQTT-based wireless communication
- Machine health classification
- Remaining Useful Life (RUL) prediction
- Automated fault detection and safety shutdown
- Real-time Grafana dashboard
- Docker-based backend deployment
- Remote dashboard access using Cloudflare Tunnel

## System Architecture

```mermaid
flowchart TD
    A[Node A - Machine Monitoring] --> G[ESP32 Gateway]
    B[Node B - Environmental Safety] --> G
    C[Node C - Actuator Control] --> G
    G --> M[MQTT Broker]
    M --> P[Python Ingestion Service]
    P <--> ML[Machine Learning API]
    P --> DB[InfluxDB]
    DB --> D[Grafana Dashboard]
    D --> CT[Cloudflare Tunnel]
    CT --> U[Remote User]
    G -->|Safety Shutdown Command| C
```

## Node Functionality

| Node | Function |
|------|----------|
| Node A | Vibration and motor load monitoring |
| Node B | Temperature, humidity, gas and flame monitoring |
| Node C | Stepper motor and relay control |
| Gateway | Communication, data forwarding and safety coordination |

## Technology Stack

| Category | Technologies |
|----------|--------------|
| Embedded Systems | ESP32, Raspberry Pi Pico W |
| Simulation | Wokwi |
| Communication | MQTT, EMQX |
| Backend | Python |
| Machine Learning | Scikit-learn, Random Forest |
| ML API | FastAPI |
| Database | InfluxDB |
| Visualization | Grafana |
| Containerization | Docker, Docker Compose |
| Remote Access | Cloudflare Tunnel |
| Version Control | Git, GitHub |

## Machine Learning

The system uses Random Forest models for:

- Machine health classification: Healthy, Warning and Critical
- Remaining Useful Life prediction
- Sensor-based condition analysis

The models are trained using synthetic machine degradation data for demonstration purposes.

## Safety Shutdown

When Node A detects a critical machine condition or Node B detects a safety fault, a shutdown command is sent to Node C.

Node C disables the stepper motor drive and switches OFF the relay.

## Installation and Execution

### Prerequisites

- Docker Desktop
- Git
- Wokwi
- Python

### Clone the Repository

```bash
git clone https://github.com/veereshveeru31/distributed-predictive-maintenance.git
cd distributed-predictive-maintenance
```

### Configure the Backend

Create a backend/.env file with the required environment variables.

### Start Backend Services

```bash
cd backend
docker compose up -d --build
```

### Access Grafana

http://localhost:3000

### Remote Access


### Access Grafana Locally

http://localhost:3000

Available when the backend services are running on your local machine.

### Live Dashboard (Remote Access)

[View Live Predictive Maintenance Dashboard](https://suggestions-necessary-drilling-governmental.trycloudflare.com)

Grafana login credentials are required to access the dashboard.

Note: The live dashboard is temporarily hosted using Cloudflare Tunnel and is accessible only while the host machine, Docker services, and tunnel are running.

## Project Status

- Distributed node communication implemented
- MQTT communication implemented
- Backend integration implemented
- Machine learning prediction implemented
- Grafana monitoring implemented
- Safety shutdown demonstrated in simulation
- Temporary remote dashboard access configured

## Limitations

This project is a simulation-based proof of concept. The machine learning models use synthetic training data and are not validated for industrial deployment. The public MQTT broker and temporary tunnel are intended for demonstration only.

## Author

K Veeresh
