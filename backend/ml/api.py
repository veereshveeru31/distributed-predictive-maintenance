import os
import joblib
import pandas as pd
from fastapi import FastAPI, Header, HTTPException
from pydantic import BaseModel, Field

app = FastAPI(title="Predictive Maintenance ML API", version="1.0.0")

API_KEY = os.getenv("ML_API_KEY", "")

features = joblib.load("models/features.pkl")
health_model = joblib.load("models/health_model.pkl")
rul_model = joblib.load("models/rul_model.pkl")


class SensorInput(BaseModel):
    vibration_rms: float = Field(..., ge=0.0)
    motor_load: float = Field(..., ge=0.0)
    temperature: float


@app.get("/health")
def health_check():
    return {"status": "ok", "features": list(features)}


@app.post("/predict")
def predict(payload: SensorInput, x_api_key: str = Header(default="")):
    if API_KEY and x_api_key != API_KEY:
        raise HTTPException(status_code=401, detail="Invalid API Key")

    row = pd.DataFrame([{
        "vibration_rms": payload.vibration_rms,
        "motor_load": payload.motor_load,
        "temperature": payload.temperature,
    }])[list(features)]

    health_pred = str(health_model.predict(row)[0])
    probs = health_model.predict_proba(row)[0]
    classes = [str(c) for c in health_model.classes_]
    prob_map = {cls: round(float(p), 4) for cls, p in zip(classes, probs)}
    rul_pred = round(float(rul_model.predict(row)[0]), 2)

    return {
        "machine_health": health_pred,
        "health_probabilities": prob_map,
        "remaining_useful_life_hours": rul_pred,
    }