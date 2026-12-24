
import pandas as pd
import joblib

from pathlib import Path
from sklearn.ensemble import (
    RandomForestClassifier,
    RandomForestRegressor
)
from sklearn.model_selection import GroupShuffleSplit
from sklearn.metrics import (
    accuracy_score,
    classification_report,
    mean_absolute_error,
    confusion_matrix,
    r2_score
)

# --------------------------------
# 1. PROJECT PATHS
# --------------------------------

ROOT = Path(__file__).resolve().parents[2]

DATA_PATH = ROOT / "training_data.csv"

MODEL_DIR = Path(__file__).resolve().parent / "models"
MODEL_DIR.mkdir(exist_ok=True)

# --------------------------------
# 2. LOAD DATASET
# --------------------------------

print("\nLoading synthetic dataset...")

df = pd.read_csv(DATA_PATH)

print("Dataset loaded successfully!")
print("Total records:", len(df))

# --------------------------------
# 3. SELECT INPUT FEATURES
# --------------------------------

features = [
    "vibration_rms",
    "motor_load",
    "temperature"
]

X = df[features]

# Target 1: Health condition
y_health = df["health_status"]

# Target 2: Remaining useful life
y_rul = df["rul_hours"]

# --------------------------------
# 4. SPLIT DATA
# --------------------------------
# Keep each machine entirely in either
# training or testing data.

splitter = GroupShuffleSplit(
    n_splits=1,
    test_size=0.20,
    random_state=42
)

train_idx, test_idx = next(
    splitter.split(X, y_health.to_numpy(), groups=df["machine_id"].to_numpy())
)

X_train = X.iloc[train_idx]
X_test = X.iloc[test_idx]

y_health_train = y_health.iloc[train_idx]
y_health_test = y_health.iloc[test_idx]

y_rul_train = y_rul.iloc[train_idx]
y_rul_test = y_rul.iloc[test_idx]

print("\nTraining records:", len(X_train))
print("Testing records:", len(X_test))

# --------------------------------
# 5. TRAIN HEALTH CLASSIFIER
# --------------------------------

print("\nTraining Health Classification Model...")

health_model = RandomForestClassifier(
    n_estimators=150,
    max_depth=10,
    random_state=42,
    class_weight="balanced"
)

health_model.fit(X_train, y_health_train)

health_predictions = health_model.predict(X_test)

accuracy = accuracy_score(
    y_health_test,
    health_predictions
)

print("\nHEALTH MODEL RESULTS")
print("--------------------")

print("Accuracy:", round(accuracy * 100, 2), "%")

print("\nClassification Report:")
print(
    classification_report(
        y_health_test,
        health_predictions,
        zero_division=0
    )
)

print("\nConfusion Matrix:")
print(confusion_matrix(
    y_health_test,
    health_predictions,
    labels=["Healthy", "Warning", "Critical"]
))

# --------------------------------
# 6. TRAIN RUL REGRESSOR
# --------------------------------

print("\nTraining RUL Prediction Model...")

rul_model = RandomForestRegressor(
    n_estimators=150,
    max_depth=12,
    random_state=42
)

rul_model.fit(X_train, y_rul_train)

rul_predictions = rul_model.predict(X_test)

mae = mean_absolute_error(
    y_rul_test,
    rul_predictions
)

r2 = r2_score(
    y_rul_test,
    rul_predictions
)

print("\nRUL MODEL RESULTS")
print("-----------------")

print("Mean Absolute Error:", round(mae, 2), "hours")
print("R2 Score:", round(r2, 3))

# --------------------------------
# 7. SAVE TRAINED MODELS
# --------------------------------

joblib.dump(
    health_model,
    MODEL_DIR / "health_model.pkl"
)

joblib.dump(
    rul_model,
    MODEL_DIR / "rul_model.pkl"
)

# Save feature order for prediction
joblib.dump(
    features,
    MODEL_DIR / "features.pkl"
)

print("\nModels saved successfully!")

print("Location:", MODEL_DIR)

print("\nTRAINING COMPLETED SUCCESSFULLY!")
