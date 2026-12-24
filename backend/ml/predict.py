
import joblib
import pandas as pd

from pathlib import Path

# ----------------------------------
# 1. LOAD TRAINED MODELS
# ----------------------------------

BASE_DIR = Path(__file__).resolve().parent
MODEL_DIR = BASE_DIR / "models"

health_model = joblib.load(
    MODEL_DIR / "health_model.pkl"
)

rul_model = joblib.load(
    MODEL_DIR / "rul_model.pkl"
)

features = joblib.load(
    MODEL_DIR / "features.pkl"
)

print("\nML MODELS LOADED SUCCESSFULLY!")

# ----------------------------------
# 2. FUNCTION TO PREDICT MACHINE HEALTH
# ----------------------------------

def predict_machine(vibration_rms, motor_load, temperature):

    # Prepare new sensor readings
    input_data = pd.DataFrame(
        [[vibration_rms, motor_load, temperature]],
        columns=features
    )

    # Health classification
    health_prediction = health_model.predict(input_data)[0]

    # Probability of each health condition
    probabilities = health_model.predict_proba(input_data)[0]

    probability_results = dict(
        zip(health_model.classes_, probabilities)
    )

    # Remaining Useful Life prediction
    rul_prediction = rul_model.predict(input_data)[0]

    rul_prediction = max(0, rul_prediction)

    # ----------------------------------
    # 3. DISPLAY RESULTS
    # ----------------------------------

    print("\n========== MACHINE HEALTH REPORT ==========")

    print("\nINPUT SENSOR READINGS")

    print("Vibration RMS:", vibration_rms)
    print("Motor Load:", motor_load, "%")
    print("Temperature:", temperature, "°C")

    print("\nMACHINE HEALTH PREDICTION")

    print("Predicted Status:", health_prediction)

    print("\nHEALTH PROBABILITIES")

    for status, probability in probability_results.items():

        print(
            f"{status}: {probability * 100:.2f}%"
        )

    print("\nREMAINING USEFUL LIFE")

    print(
        "Estimated RUL:",
        round(rul_prediction, 2),
        "hours"
    )

    print("\n============================================")

    return {
        "health_status": health_prediction,
        "health_probabilities": probability_results,
        "rul_hours": round(rul_prediction, 2)
    }


# ----------------------------------
# 4. TEST WITH NEW SENSOR READINGS
# ----------------------------------


# ----------------------------------
# 4. TEST DIFFERENT MACHINE CONDITIONS
# ----------------------------------

if __name__ == "__main__":

    print("\n================================")
    print("   MACHINE HEALTH TESTING")
    print("================================")

    # TEST 1: HEALTHY-LIKE CONDITION

    print("\n\nTEST 1: HEALTHY-LIKE MACHINE")

    predict_machine(
        vibration_rms=1.0,
        motor_load=45,
        temperature=40
    )

    # TEST 2: WARNING-LIKE CONDITION

    print("\n\nTEST 2: WARNING-LIKE MACHINE")

    predict_machine(
        vibration_rms=3.5,
        motor_load=70,
        temperature=65
    )

    # TEST 3: CRITICAL-LIKE CONDITION

    print("\n\nTEST 3: CRITICAL-LIKE MACHINE")

    predict_machine(
        vibration_rms=5.2,
        motor_load=90,
        temperature=78
    )

    print("\n\nALL THREE TESTS COMPLETED!")

